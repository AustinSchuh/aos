#include "frc/vision/calibration/apriltag_sheet.h"

#include "absl/log/absl_check.h"
#include "absl/strings/str_format.h"
#include "third_party/apriltag/apriltag.h"
#include "third_party/apriltag/tag36h11.h"

#include "frc/vision/calibration/letter_pdf.h"

namespace frc::vision {

using namespace apriltag_sheet;

std::array<std::array<uint8_t, 10>, 10> Tag36h11Cells(int id) {
  ABSL_CHECK(id >= 0 && id < kTags) << id;
  apriltag_family_t *family = tag36h11_create();
  ABSL_CHECK_EQ(family->total_width, 10);
  image_u8_t *image = apriltag_to_image(family, id);
  std::array<std::array<uint8_t, 10>, 10> cells;
  for (int y = 0; y < 10; ++y) {
    for (int x = 0; x < 10; ++x) {
      cells[y][x] = image->buf[y * image->stride + x];
    }
  }
  image_u8_destroy(image);
  tag36h11_destroy(family);
  return cells;
}

std::string AprilTagSheetPdf(int id) {
  const std::array<std::array<uint8_t, 10>, 10> cells = Tag36h11Cells(id);
  LetterPdf page;
  // Draw the black square, and then the white cells on top of it.  Cell (0, 0)
  // is in the margin, so cell (1, 1) is in the square's top left corner.
  page.Gray(0);
  page.Rect(kBlackXMm, kBlackYMm, kBlackMm, kBlackMm);
  page.Gray(1);
  for (int y = 1; y < 9; ++y) {
    for (int x = 1; x < 9; ++x) {
      if (cells[y][x] == 0) continue;
      page.Rect(kBlackXMm + (x - 1) * kCellMm, kBlackYMm + (y - 1) * kCellMm,
                kCellMm + 0.01, kCellMm + 0.01);
    }
  }
  page.Gray(0);
  const double centre = LetterPdf::kWidthMm / 2;
  const std::string title = absl::StrFormat("AprilTag 36h11, ID %d", id);
  page.Text("F2", 9, centre - HelveticaEms(title) * 9 / 2, 226, title);
  page.Text("F1", 3.4, 14, 240,
            "1. Print on US Letter at Actual size (100%). Fit to page "
            "shrinks it.");
  page.Text("F1", 3.4, 14, 245.5,
            absl::StrFormat("2. Check it: the black square is %.1f mm (6.5 in) "
                            "across, outside edge to outside edge.",
                            kBlackMm));
  page.Text("F1", 3.4, 14, 251,
            absl::StrFormat("3. Keep the white margin around the black, at "
                            "least %.1f mm. Don't trim into it.",
                            kCellMm));
  page.Text("F1", 3.4, 14, 256.5,
            "4. Mount it flat on foam board or stiff card. Don't fold or bend "
            "it.");
  page.Text("F1", 3.4, 14, 262,
            "5. Light it evenly, with no glare on the black.");
  return page.Pdf();
}

}  // namespace frc::vision
