#include "frc/vision/calibration/apriltag_sheet.h"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <vector>

#include "gtest/gtest.h"
#include "third_party/apriltag/apriltag.h"
#include "third_party/apriltag/tag36h11.h"

namespace frc::vision {
namespace {

// Draws the cells of the tags `ids` side by side, with `pixels` pixels to a
// cell.  Returns the ids that the AprilTag library detects, in order.
std::vector<int> Detect(const std::vector<int> &ids, int pixels) {
  const int width = static_cast<int>(ids.size()) * 10 * pixels;
  const int height = 10 * pixels;
  image_u8_t *image = image_u8_create(width, height);
  for (size_t k = 0; k < ids.size(); ++k) {
    const auto cells = Tag36h11Cells(ids[k]);
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < 10 * pixels; ++x) {
        image->buf[y * image->stride + k * 10 * pixels + x] =
            cells[y / pixels][x / pixels];
      }
    }
  }
  apriltag_family_t *family = tag36h11_create();
  apriltag_detector_t *detector = apriltag_detector_create();
  apriltag_detector_add_family(detector, family);
  zarray_t *detections = apriltag_detector_detect(detector, image);
  std::vector<int> found;
  for (int i = 0; i < zarray_size(detections); ++i) {
    apriltag_detection_t *detection;
    zarray_get(detections, i, &detection);
    found.push_back(detection->id);
  }
  apriltag_detections_destroy(detections);
  apriltag_detector_destroy(detector);
  tag36h11_destroy(family);
  image_u8_destroy(image);
  std::sort(found.begin(), found.end());
  return found;
}

TEST(AprilTagSheetTest, CellsAreTheTag) {
  EXPECT_EQ(Detect({0, 3, 7, 32, 586}, 12),
            (std::vector<int>{0, 3, 7, 32, 586}));
  // The black border should be a complete ring, just inside of the white
  // margin.
  const auto cells = Tag36h11Cells(7);
  for (int i = 0; i < 10; ++i) {
    EXPECT_EQ(cells[0][i], 255);
    EXPECT_EQ(cells[9][i], 255);
  }
  for (int i = 1; i < 9; ++i) {
    EXPECT_EQ(cells[1][i], 0);
    EXPECT_EQ(cells[8][i], 0);
    EXPECT_EQ(cells[i][1], 0);
    EXPECT_EQ(cells[i][8], 0);
  }
}

TEST(AprilTagSheetTest, PdfIsALetterPage) {
  const std::string pdf = AprilTagSheetPdf(7);
  if (const char *outputs = std::getenv("TEST_UNDECLARED_OUTPUTS_DIR")) {
    std::ofstream(std::string(outputs) + "/apriltag_36h11_7.pdf") << pdf;
  }
  ASSERT_TRUE(pdf.starts_with("%PDF-1.4\n"));
  ASSERT_TRUE(pdf.ends_with("%%EOF\n"));
  EXPECT_NE(pdf.find("/MediaBox [0 0 612 792]"), std::string::npos);
  EXPECT_NE(pdf.find("AprilTag 36h11, ID 7"), std::string::npos);
  EXPECT_NE(pdf.find("165.1 mm"), std::string::npos);
  // The black square should be 165.1 mm wide, and 1 inch from the top and left
  // edges.
  EXPECT_NE(pdf.find("25.400 25.400 165.100 165.100 re f"), std::string::npos);
  const size_t xref = std::stoul(pdf.substr(pdf.rfind("startxref\n") + 10));
  ASSERT_EQ(pdf.substr(xref, 5), "xref\n");
}

}  // namespace
}  // namespace frc::vision
