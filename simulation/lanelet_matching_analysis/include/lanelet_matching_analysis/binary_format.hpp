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

#ifndef LANELET_MATCHING_ANALYSIS__BINARY_FORMAT_HPP_
#define LANELET_MATCHING_ANALYSIS__BINARY_FORMAT_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace lanelet_matching_analysis
{
/**
 * @brief Self-describing fixed-width record container.
 *
 * The file is read by tooling built from a *different* revision of this repository than the one
 * that wrote it, so it carries its own layout instead of relying on a shared struct definition:
 *
 * @verbatim
 *   offset  0 : magic "LMMATCH\x01"                          (8 bytes)
 *   offset  8 : uint64 header_len - the *allocated* header region, not the JSON length
 *   offset 16 : JSON header, UTF-8, zero-padded to header_len bytes
 *   offset 16 + header_len : record_count * record_size bytes, little endian
 * @endverbatim
 *
 * The header region is a fixed size so that `record_count` - unknown until the last record has
 * been streamed out - can be patched in on close without moving the payload.
 *
 * Column `dtype` strings are numpy type codes, so a reader is a dozen lines:
 * build `np.dtype({'names': ..., 'formats': ..., 'offsets': ..., 'itemsize': record_size})`
 * from the header and `np.memmap` the payload. Adding or removing columns needs no reader change.
 */
namespace binary_format
{
inline constexpr char kMagic[8] = {'L', 'M', 'M', 'A', 'T', 'C', 'H', '\x01'};
inline constexpr std::uint64_t kHeaderRegionSize = 65536;
inline constexpr int kSchemaVersion = 1;

enum class DType { u1, u2, u4, u8, i1, i2, i4, i8, f4, f8 };

/// @brief numpy type code, e.g. `DType::f8` -> `"f8"`.
auto toString(DType dtype) -> std::string;

auto sizeOf(DType dtype) -> std::size_t;

struct Column
{
  std::string name;
  DType dtype;
  std::size_t offset;
};

/**
 * @brief Builds a record layout with natural alignment, the way a C struct would be laid out.
 *
 * Alignment is not cosmetic here: it lets the Python reader memory-map the payload and read
 * every column as a zero-copy numpy view.
 */
class RecordLayout
{
public:
  auto add(const std::string & name, DType dtype) -> RecordLayout &;

  /// @brief Pad the record size up to the widest member's alignment. Call once, after the last
  ///        `add()`; `recordSize()` and `columns()` are only meaningful afterwards.
  auto finalize() -> void;

  [[nodiscard]] auto recordSize() const -> std::size_t { return record_size_; }

  [[nodiscard]] auto columns() const -> const std::vector<Column> & { return columns_; }

  /// @brief The named column. Throws if the name is unknown.
  [[nodiscard]] auto column(const std::string & name) const -> const Column &;

  [[nodiscard]] auto toJson() const -> nlohmann::json;

private:
  std::vector<Column> columns_;
  std::size_t record_size_ = 0;
  std::size_t max_alignment_ = 1;
  bool finalized_ = false;
};

/**
 * @brief Streaming writer. Records are appended as opaque byte blobs matching the layout;
 *        `close()` (also called by the destructor) patches the record count into the header.
 */
class Writer
{
public:
  Writer(
    const std::filesystem::path & path, const std::string & kind, RecordLayout layout,
    nlohmann::json meta);

  ~Writer();

  Writer(const Writer &) = delete;
  auto operator=(const Writer &) -> Writer & = delete;

  /// @brief Append one record. `record` must point at `recordSize()` readable bytes.
  auto append(const void * record) -> void;

  auto close() -> void;

  [[nodiscard]] auto recordCount() const -> std::uint64_t { return record_count_; }

private:
  auto writeHeader() -> void;

  std::filesystem::path path_;
  std::string kind_;
  RecordLayout layout_;
  nlohmann::json meta_;
  std::ofstream stream_;
  std::uint64_t record_count_ = 0;
  bool closed_ = false;
};

/// @brief Cursor into a record buffer, so writing a record reads like a list of assignments
///        rather than a pile of `std::memcpy` calls with hand-computed offsets.
class RecordBuffer
{
public:
  explicit RecordBuffer(const RecordLayout & layout)
  : layout_(layout), bytes_(layout.recordSize(), std::byte{0})
  {
  }

  /// @brief Store `value` into the named column, converted to that column's declared type.
  template <typename T>
  auto set(const std::string & name, T value) -> void;

  auto clear() -> void { std::fill(bytes_.begin(), bytes_.end(), std::byte{0}); }

  [[nodiscard]] auto data() const -> const void * { return bytes_.data(); }

private:
  const RecordLayout & layout_;
  std::vector<std::byte> bytes_;
};

template <typename T>
auto RecordBuffer::set(const std::string & name, T value) -> void
{
  const auto & column = layout_.column(name);

  auto * const target = bytes_.data() + column.offset;
  const auto store = [target](auto typed_value) {
    std::memcpy(target, &typed_value, sizeof(typed_value));
  };

  switch (column.dtype) {
    case DType::u1:
      return store(static_cast<std::uint8_t>(value));
    case DType::u2:
      return store(static_cast<std::uint16_t>(value));
    case DType::u4:
      return store(static_cast<std::uint32_t>(value));
    case DType::u8:
      return store(static_cast<std::uint64_t>(value));
    case DType::i1:
      return store(static_cast<std::int8_t>(value));
    case DType::i2:
      return store(static_cast<std::int16_t>(value));
    case DType::i4:
      return store(static_cast<std::int32_t>(value));
    case DType::i8:
      return store(static_cast<std::int64_t>(value));
    case DType::f4:
      return store(static_cast<float>(value));
    case DType::f8:
      return store(static_cast<double>(value));
  }
}

/// @brief SHA-256 of a file's contents, lowercase hex. Empty string if the file cannot be read.
auto sha256OfFile(const std::filesystem::path & path) -> std::string;

/// @brief SHA-256 of a string, lowercase hex.
auto sha256OfString(const std::string & text) -> std::string;
}  // namespace binary_format
}  // namespace lanelet_matching_analysis

#endif  // LANELET_MATCHING_ANALYSIS__BINARY_FORMAT_HPP_
