// Writes a PDF of each 36h11 AprilTag into a directory, for users to print from
// the vision page.  They're named apriltag_36h11_<id>.pdf.

#include <filesystem>
#include <fstream>

#include "absl/log/absl_check.h"
#include "absl/strings/str_cat.h"

#include "frc/vision/calibration/apriltag_sheet.h"

int main(int argc, char **argv) {
  ABSL_CHECK_EQ(argc, 2) << "Usage: apriltag_sheets <directory>";
  const std::filesystem::path directory(argv[1]);
  std::filesystem::create_directories(directory);
  for (int id = 0; id < frc::vision::apriltag_sheet::kTags; ++id) {
    std::ofstream file(directory / absl::StrCat("apriltag_36h11_", id, ".pdf"),
                       std::ios::binary);
    file << frc::vision::AprilTagSheetPdf(id);
    ABSL_CHECK(file.good()) << id;
  }
  return 0;
}
