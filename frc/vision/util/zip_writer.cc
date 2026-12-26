#include "frc/vision/util/zip_writer.h"

#include "absl/types/span.h"

#include "aos/util/crc32.h"

namespace frc::vision {
namespace {

void Put16(std::string &out, uint16_t value) {
  out += static_cast<char>(value & 0xff);
  out += static_cast<char>(value >> 8);
}

void Put32(std::string &out, uint32_t value) {
  for (int i = 0; i < 4; ++i) {
    out += static_cast<char>((value >> (8 * i)) & 0xff);
  }
}

// 1980-01-01 00:00, which is the earliest time a zip file can record.  Using a
// fixed time makes the output depend only on the files in it.
constexpr uint16_t kDosTime = 0;
constexpr uint16_t kDosDate = (1 << 5) | 1;

// Returns the CRC-32 that zip files use, which is the inverse of what
// ComputeCrc32() returns.
uint32_t ZipCrc32(std::string_view data) {
  return ~aos::ComputeCrc32(absl::MakeConstSpan(
      reinterpret_cast<const uint8_t *>(data.data()), data.size()));
}

}  // namespace

void ZipWriter::Add(std::string_view name, std::string_view contents) {
  const Entry entry{.name = std::string(name),
                    .crc = ZipCrc32(contents),
                    .size = static_cast<uint32_t>(contents.size()),
                    .offset = static_cast<uint32_t>(data_.size())};
  // The local file header.
  Put32(data_, 0x04034b50);
  Put16(data_, 20);  // Version needed: 2.0.
  Put16(data_, 0);   // Flags.
  Put16(data_, 0);   // Stored.
  Put16(data_, kDosTime);
  Put16(data_, kDosDate);
  Put32(data_, entry.crc);
  Put32(data_, entry.size);
  Put32(data_, entry.size);
  Put16(data_, entry.name.size());
  Put16(data_, 0);  // Extra field.
  data_ += entry.name;
  data_ += contents;
  entries_.push_back(entry);
}

std::string ZipWriter::Finish() const {
  std::string out = data_;
  const uint32_t directory_offset = out.size();
  // The central directory, which has an entry for each file.
  for (const Entry &entry : entries_) {
    Put32(out, 0x02014b50);
    Put16(out, 20);  // Made by 2.0.
    Put16(out, 20);  // Version needed.
    Put16(out, 0);   // Flags.
    Put16(out, 0);   // Stored.
    Put16(out, kDosTime);
    Put16(out, kDosDate);
    Put32(out, entry.crc);
    Put32(out, entry.size);
    Put32(out, entry.size);
    Put16(out, entry.name.size());
    Put16(out, 0);  // Extra field.
    Put16(out, 0);  // Comment.
    Put16(out, 0);  // Disk.
    Put16(out, 0);  // Internal attributes.
    Put32(out, 0);  // External attributes.
    Put32(out, entry.offset);
    out += entry.name;
  }
  const uint32_t directory_size = out.size() - directory_offset;
  // The end of central directory record, which says where the directory is.
  Put32(out, 0x06054b50);
  Put16(out, 0);
  Put16(out, 0);
  Put16(out, entries_.size());
  Put16(out, entries_.size());
  Put32(out, directory_size);
  Put32(out, directory_offset);
  Put16(out, 0);  // Comment.
  return out;
}

}  // namespace frc::vision
