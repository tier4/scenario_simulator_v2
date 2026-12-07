// Copyright 2015 TIER IV, Inc. All rights reserved.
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

#include <openssl/evp.h>

#include <array>
#include <iomanip>
#include <lanelet_matching_analysis/binary_format.hpp>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace lanelet_matching_analysis
{
namespace binary_format
{
auto toString(const DType dtype) -> std::string
{
  switch (dtype) {
    case DType::u1:
      return "u1";
    case DType::u2:
      return "u2";
    case DType::u4:
      return "u4";
    case DType::u8:
      return "u8";
    case DType::i1:
      return "i1";
    case DType::i2:
      return "i2";
    case DType::i4:
      return "i4";
    case DType::i8:
      return "i8";
    case DType::f4:
      return "f4";
    case DType::f8:
      return "f8";
  }
  throw std::invalid_argument("unknown dtype");
}

auto sizeOf(const DType dtype) -> std::size_t
{
  switch (dtype) {
    case DType::u1:
    case DType::i1:
      return 1;
    case DType::u2:
    case DType::i2:
      return 2;
    case DType::u4:
    case DType::i4:
    case DType::f4:
      return 4;
    case DType::u8:
    case DType::i8:
    case DType::f8:
      return 8;
  }
  throw std::invalid_argument("unknown dtype");
}

auto RecordLayout::add(const std::string & name, const DType dtype) -> RecordLayout &
{
  if (finalized_) {
    throw std::logic_error("RecordLayout::add called after finalize");
  }
  const auto alignment = sizeOf(dtype);
  record_size_ = (record_size_ + alignment - 1) / alignment * alignment;
  columns_.push_back(Column{name, dtype, record_size_});
  record_size_ += alignment;
  max_alignment_ = std::max(max_alignment_, alignment);
  return *this;
}

auto RecordLayout::finalize() -> void
{
  record_size_ = (record_size_ + max_alignment_ - 1) / max_alignment_ * max_alignment_;
  finalized_ = true;
}

auto RecordLayout::column(const std::string & name) const -> const Column &
{
  const auto column = std::find_if(columns_.begin(), columns_.end(), [&](const auto & candidate) {
    return candidate.name == name;
  });
  if (column == columns_.end()) {
    throw std::out_of_range("no such column: " + name);
  }
  return *column;
}

auto RecordLayout::toJson() const -> nlohmann::json
{
  auto columns = nlohmann::json::array();
  for (const auto & column : columns_) {
    columns.push_back(
      {{"name", column.name}, {"dtype", toString(column.dtype)}, {"offset", column.offset}});
  }
  return columns;
}

Writer::Writer(
  const std::filesystem::path & path, const std::string & kind, RecordLayout layout,
  nlohmann::json meta)
: path_(path), kind_(kind), layout_(std::move(layout)), meta_(std::move(meta))
{
  if (layout_.recordSize() == 0) {
    throw std::logic_error("RecordLayout is empty or finalize() was not called");
  }
  if (path_.has_parent_path()) {
    std::filesystem::create_directories(path_.parent_path());
  }
  stream_.open(path_, std::ios::binary | std::ios::trunc);
  if (not stream_) {
    throw std::runtime_error("cannot open for writing: " + path_.string());
  }
  writeHeader();
}

Writer::~Writer()
{
  try {
    close();
  } catch (...) {
    /// @note A destructor must not propagate; a failure here is reported by close() when the
    ///       caller invokes it explicitly, which every tool in this package does.
  }
}

auto Writer::writeHeader() -> void
{
  nlohmann::json header{
    {"schema_version", kSchemaVersion},
    {"kind", kind_},
    {"record_count", record_count_},
    {"record_size", layout_.recordSize()},
    {"byte_order", "little"},
    {"columns", layout_.toJson()},
    {"meta", meta_},
  };

  const auto serialized = header.dump();
  if (serialized.size() > kHeaderRegionSize) {
    throw std::runtime_error("JSON header exceeds the fixed header region");
  }

  const auto restore_position = stream_.tellp();
  stream_.seekp(0, std::ios::beg);
  stream_.write(kMagic, sizeof(kMagic));
  const std::uint64_t header_len = kHeaderRegionSize;
  stream_.write(reinterpret_cast<const char *>(&header_len), sizeof(header_len));
  stream_.write(serialized.data(), static_cast<std::streamsize>(serialized.size()));

  /// @note Zero-fill the rest of the region so the padding is deterministic: two runs producing
  ///       the same data must produce byte-identical files.
  const std::vector<char> padding(kHeaderRegionSize - serialized.size(), '\0');
  stream_.write(padding.data(), static_cast<std::streamsize>(padding.size()));

  if (record_count_ == 0) {
    stream_.seekp(0, std::ios::end);
  } else {
    stream_.seekp(restore_position);
  }
}

auto Writer::append(const void * record) -> void
{
  stream_.write(
    reinterpret_cast<const char *>(record), static_cast<std::streamsize>(layout_.recordSize()));
  ++record_count_;
}

auto Writer::close() -> void
{
  if (closed_) {
    return;
  }
  closed_ = true;
  /// @note Patch the now-known record count into the reserved header region.
  writeHeader();
  stream_.flush();
  if (not stream_) {
    throw std::runtime_error("write failed: " + path_.string());
  }
  stream_.close();
}

namespace
{
/// @brief Feed `read(context)` into a SHA-256 digest and return it as lowercase hex.
template <typename Read>
auto sha256(Read && read) -> std::string
{
  std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
  unsigned int length = 0;
  auto * const context = EVP_MD_CTX_new();
  EVP_DigestInit_ex(context, EVP_sha256(), nullptr);
  read(context);
  EVP_DigestFinal_ex(context, digest.data(), &length);
  EVP_MD_CTX_free(context);

  std::ostringstream stream;
  for (unsigned int i = 0; i < length; ++i) {
    stream << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(digest[i]);
  }
  return stream.str();
}
}  // namespace

auto sha256OfString(const std::string & text) -> std::string
{
  return sha256([&](auto * context) { EVP_DigestUpdate(context, text.data(), text.size()); });
}

auto sha256OfFile(const std::filesystem::path & path) -> std::string
{
  std::ifstream stream(path, std::ios::binary);
  if (not stream) {
    return "";
  }
  return sha256([&](auto * context) {
    std::array<char, 1 << 16> chunk{};
    while (stream.read(chunk.data(), chunk.size()) or stream.gcount() > 0) {
      EVP_DigestUpdate(context, chunk.data(), static_cast<std::size_t>(stream.gcount()));
    }
  });
}
}  // namespace binary_format
}  // namespace lanelet_matching_analysis
