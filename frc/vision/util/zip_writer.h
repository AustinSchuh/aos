#ifndef FRC_VISION_UTIL_ZIP_WRITER_H_
#define FRC_VISION_UTIL_ZIP_WRITER_H_

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace frc::vision {

// Builds a zip file in memory.  The files are stored without compression, so
// this is best for ones which are already compressed, like PNGs.  The zip file
// must be smaller than 4 GiB.
class ZipWriter {
 public:
  // Adds a file called `name`, which contains `contents`.
  void Add(std::string_view name, std::string_view contents);

  // Returns the contents of the zip file.
  std::string Finish() const;

 private:
  struct Entry {
    std::string name;
    uint32_t crc;
    uint32_t size;
    uint32_t offset;
  };

  std::string data_;
  std::vector<Entry> entries_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_UTIL_ZIP_WRITER_H_
