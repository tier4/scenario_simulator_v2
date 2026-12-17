// Copyright 2026 TIER IV, Inc. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// The runner's side of the connection to a policy server: one unix socket, one request in flight.
//
// A frame, in either direction:
//   "LPOL" | uint32 size of the JSON | uint32 size of the blobs | JSON | blobs        (little endian)
// The JSON carries "v" (PROTOCOL_VERSION), "kind" and the values; float64 survive it bit for bit (shortest
// round trip). ROS messages travel as their CDR in the blobs, in the order of the JSON's "messages"
// ([{"type", "topic", "time_ns", "size"}]).
//
//   hello  -> ready    once: the window; the server answers when its policy can take the first tick
//   tick   -> result   every tick something is due; "n" counts them and must come back unchanged
//   bye                the end; no answer
//   error              instead of ready or result: {"message"}
//
// Anything else (a timeout, a closed connection, another version, number or kind) is a PolicyError: the
// run ends there. It never continues with the last command.

#ifndef LOCKSTEP_RUNNER__POLICY_CLIENT_HPP_
#define LOCKSTEP_RUNNER__POLICY_CLIENT_HPP_

#include <nlohmann/json.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>

namespace lockstep_runner
{
struct PolicyError : std::runtime_error
{
  using std::runtime_error::runtime_error;
};

class PolicyClient
{
public:
  static constexpr int PROTOCOL_VERSION = 1;
  static constexpr std::uint32_t MAX_PART_BYTES = 256u << 20;

  explicit PolicyClient(const std::string & path)
  {
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    if (path.size() >= sizeof(address.sun_path)) {
      throw PolicyError("the socket path is longer than a unix socket allows: " + path);
    }
    std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
    fd_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd_ < 0 || ::connect(fd_, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) != 0) {
      const std::string reason = std::strerror(errno);
      if (fd_ >= 0) ::close(fd_);
      throw PolicyError("cannot connect to the policy server at " + path + ": " + reason);
    }
  }
  PolicyClient(const PolicyClient &) = delete;
  PolicyClient & operator=(const PolicyClient &) = delete;
  ~PolicyClient() { ::close(fd_); }

  // A message for the next request. time_ns: the ROS time it is handed over.
  template <typename Message>
  void add(const Message & message, const std::string & type, const std::string & topic, std::int64_t time_ns)
  {
    rclcpp::SerializedMessage serialized;
    rclcpp::Serialization<Message>().serialize_message(&message, &serialized);
    const auto & buffer = serialized.get_rcl_serialized_message();
    messages_.push_back({{"type", type}, {"topic", topic}, {"time_ns", time_ns}, {"size", buffer.buffer_length}});
    blobs_.append(reinterpret_cast<const char *>(buffer.buffer), buffer.buffer_length);
  }

  // Sends the request with the messages added since the last one and waits for the answer of that kind.
  nlohmann::json request(nlohmann::json body, const std::string & answer, double timeout_s)
  {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                            std::chrono::duration<double>(timeout_s));
    send(std::move(body), deadline);
    std::array<char, 12> head;
    read(head.data(), head.size(), deadline);
    std::uint32_t json_size = 0, blob_size = 0;
    std::memcpy(&json_size, head.data() + 4, 4);
    std::memcpy(&blob_size, head.data() + 8, 4);
    if (std::memcmp(head.data(), "LPOL", 4) != 0 || json_size > MAX_PART_BYTES || blob_size != 0) {
      throw PolicyError("the policy server sent a malformed frame");
    }
    std::string text(json_size, '\0');
    read(text.data(), text.size(), deadline);
    auto reply = nlohmann::json::parse(text, nullptr, false);
    if (!reply.is_object()) throw PolicyError("the policy server sent no JSON object");
    const auto kind = reply.value("kind", "");
    if (kind == "error") throw PolicyError("the policy failed: " + reply.value("message", "(no message)"));
    if (reply.value("v", 0) != PROTOCOL_VERSION) {
      throw PolicyError("the policy server speaks protocol " + std::to_string(reply.value("v", 0)) + ", not " +
                        std::to_string(PROTOCOL_VERSION));
    }
    if (kind != answer) throw PolicyError("the policy server answered \"" + kind + "\", not \"" + answer + "\"");
    return reply;
  }

  void bye() noexcept
  {
    try {
      send({{"kind", "bye"}}, std::chrono::steady_clock::now() + std::chrono::seconds(1));
    } catch (const std::exception &) {  // the server sees the closed connection instead
    }
  }

private:
  using Deadline = std::chrono::steady_clock::time_point;

  void send(nlohmann::json body, Deadline deadline)
  {
    body["v"] = PROTOCOL_VERSION;
    body["messages"] = std::exchange(messages_, nlohmann::json::array());
    const auto text = body.dump();
    const auto blobs = std::exchange(blobs_, {});
    if (text.size() > MAX_PART_BYTES || blobs.size() > MAX_PART_BYTES) throw PolicyError("the request is too large");
    const auto json_size = static_cast<std::uint32_t>(text.size()), blob_size = static_cast<std::uint32_t>(blobs.size());
    std::string frame("LPOL");
    frame.append(reinterpret_cast<const char *>(&json_size), 4);
    frame.append(reinterpret_cast<const char *>(&blob_size), 4);
    frame += text;
    frame += blobs;
    for (std::size_t done = 0; done < frame.size();) {
      wait(POLLOUT, deadline);
      const auto n = ::send(fd_, frame.data() + done, frame.size() - done, MSG_NOSIGNAL);
      if (n > 0) done += static_cast<std::size_t>(n);
      else if (errno != EAGAIN && errno != EINTR) {
        throw PolicyError(std::string("the connection to the policy server broke: ") + std::strerror(errno));
      }
    }
  }

  void read(char * data, std::size_t size, Deadline deadline)
  {
    for (std::size_t done = 0; done < size;) {
      wait(POLLIN, deadline);
      const auto n = ::recv(fd_, data + done, size - done, 0);
      if (n > 0) done += static_cast<std::size_t>(n);
      else if (n == 0) throw PolicyError("the policy server closed the connection");
      else if (errno != EAGAIN && errno != EINTR) {
        throw PolicyError(std::string("the connection to the policy server broke: ") + std::strerror(errno));
      }
    }
  }

  void wait(short events, Deadline deadline)
  {
    for (;;) {
      const auto left =
        std::chrono::ceil<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
      if (left <= 0) throw PolicyError("the policy server did not answer in time");
      pollfd item{fd_, events, 0};
      const int ready = ::poll(&item, 1, static_cast<int>(std::min<long long>(left, 1'000'000)));
      if (ready > 0) return;
      if (ready < 0 && errno != EINTR) throw PolicyError(std::string("poll: ") + std::strerror(errno));
    }
  }

  int fd_{-1};
  nlohmann::json messages_ = nlohmann::json::array();
  std::string blobs_;
};
}  // namespace lockstep_runner

#endif  // LOCKSTEP_RUNNER__POLICY_CLIENT_HPP_
