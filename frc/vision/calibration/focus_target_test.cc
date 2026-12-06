#include "frc/vision/calibration/focus_target.h"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <random>

#include "gtest/gtest.h"
#include "opencv2/aruco.hpp"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"

namespace frc::vision::testing {
namespace {

using namespace focus_target;

const cv::Size kSize(1600, 1200);
constexpr double kFocalPx = 1100.0;

CameraLens Pinhole() {
  return CameraLens{.camera_matrix = (cv::Mat_<double>(3, 3) << kFocalPx, 0,
                                      kSize.width / 2.0, 0, kFocalPx,
                                      kSize.height / 2.0, 0, 0, 1),
                    .dist_coeffs = cv::Mat::zeros(5, 1, CV_64F),
                    .kannala_brandt = false};
}

// A disk `diameter` pixels across, as a kernel summing to 1, antialiased.
cv::Mat Disk(double diameter) {
  const int size = static_cast<int>(std::ceil(diameter)) / 2 * 2 + 3;
  constexpr int kOver = 16;
  cv::Mat big(size * kOver, size * kOver, CV_32F, cv::Scalar(0));
  cv::circle(big, cv::Point(size * kOver / 2, size * kOver / 2),
             static_cast<int>(diameter * kOver / 2), cv::Scalar(1), cv::FILLED);
  cv::Mat kernel;
  cv::resize(big, kernel, cv::Size(size, size), 0, 0, cv::INTER_AREA);
  return kernel / cv::sum(kernel)[0];
}

struct View {
  cv::Mat image;
  cv::Point2d centre;
  double distance_m;
};

// `sheets` printed at `printed` of their size, each's top left at its pose
// (rvec, tvec), seen by a pinhole camera, blurred by a disk `blur` pixels
// across: each of 4 x 4 subpixels shaded exactly by where its ray meets the
// sheet, and averaged, as a pixel averages light.
View See(std::vector<std::pair<int, std::pair<cv::Vec3d, cv::Vec3d>>> sheets,
         double blur, double printed = 1.0, double noise = 1.0) {
  constexpr int kOver = 4;
  cv::Mat big(kSize.height * kOver, kSize.width * kOver, CV_32F,
              cv::Scalar(90));
  // Subpixel i's centre is pixel (i - 1.5) / 4: pixel centres at whole numbers.
  const cv::Matx33d K(kFocalPx * kOver, 0,
                      kSize.width / 2.0 * kOver + (kOver - 1) / 2.0, 0,
                      kFocalPx * kOver,
                      kSize.height / 2.0 * kOver + (kOver - 1) / 2.0, 0, 0, 1);
  View view;
  for (const auto &[sheet, pose] : sheets) {
    cv::Matx33d R;
    cv::Rodrigues(pose.first, R);
    const cv::Matx33d Rt(R(0, 0), R(0, 1), pose.second[0], R(1, 0), R(1, 1),
                         pose.second[1], R(2, 0), R(2, 1), pose.second[2]);
    // Sheet millimeters as designed to subpixels, and back.
    const double m = printed / 1000.0;
    const cv::Matx33d H = K * Rt * cv::Matx33d(m, 0, 0, 0, m, 0, 0, 0, 1);
    const cv::Matx33d back = H.inv();
    double x0 = big.cols, y0 = big.rows, x1 = 0, y1 = 0;
    for (const cv::Point2d c :
         {cv::Point2d(0, 0), cv::Point2d(kSheetWidthMm, 0),
          cv::Point2d(0, kSheetHeightMm),
          cv::Point2d(kSheetWidthMm, kSheetHeightMm)}) {
      const cv::Vec3d p = H * cv::Vec3d(c.x, c.y, 1);
      x0 = std::min(x0, p[0] / p[2]);
      x1 = std::max(x1, p[0] / p[2]);
      y0 = std::min(y0, p[1] / p[2]);
      y1 = std::max(y1, p[1] / p[2]);
    }
    for (int y = std::max(0, static_cast<int>(y0));
         y <= std::min(big.rows - 1, static_cast<int>(y1) + 1); ++y) {
      for (int x = std::max(0, static_cast<int>(x0));
           x <= std::min(big.cols - 1, static_cast<int>(x1) + 1); ++x) {
        const cv::Vec3d q = back * cv::Vec3d(x, y, 1);
        const std::optional<uint8_t> shade =
            FocusTargetShade(sheet, q[0] / q[2], q[1] / q[2]);
        if (shade.has_value()) big.at<float>(y, x) = *shade;
      }
    }
    const cv::Vec3d star_m(kStarXMm * printed / 1000.0,
                           kStarYMm * printed / 1000.0, 0);
    const cv::Vec3d star = R * star_m + pose.second;
    view.centre =
        cv::Point2d(kFocalPx * star[0] / star[2] + kSize.width / 2.0,
                    kFocalPx * star[1] / star[2] + kSize.height / 2.0);
    view.distance_m = star[2];
  }
  if (blur > 0) {
    cv::filter2D(big, big, -1, Disk(blur * kOver), cv::Point(-1, -1), 0,
                 cv::BORDER_REPLICATE);
  }
  cv::Mat small;
  cv::resize(big, small, kSize, 0, 0, cv::INTER_AREA);
  if (noise > 0) {
    cv::Mat n(kSize, CV_32F);
    cv::randn(n, 0, noise);
    small += n;
  }
  small.convertTo(view.image, CV_8UC1);
  return view;
}

// The sheet facing the camera squarely with the star's centre at
// (x, y, z), turned about its own vertical by `turn` radians.
std::pair<cv::Vec3d, cv::Vec3d> Facing(double x, double y, double z,
                                       double turn = 0.0,
                                       double printed = 1.0) {
  cv::Matx33d R;
  cv::Rodrigues(cv::Vec3d(0, turn, 0), R);
  const cv::Vec3d star(kStarXMm * printed / 1000.0, kStarYMm * printed / 1000.0,
                       0);
  cv::Vec3d rvec;
  cv::Rodrigues(R, rvec);
  return {rvec, cv::Vec3d(x, y, z) - R * star};
}

TEST(FocusTargetTest, DiskTransferFallsToZeroAt122) {
  EXPECT_NEAR(DiskTransfer(0.0), 1.0, 1e-12);
  EXPECT_NEAR(DiskTransfer(1.2197), 0.0, 1e-3);
  EXPECT_GT(DiskTransfer(0.5), DiskTransfer(0.8));
}

TEST(FocusTargetTest, TheSheetToPrint) {
  const std::string svg = FocusTargetSvg(1);
  EXPECT_NE(svg.find("width=\"215.9mm\""), std::string::npos);
  EXPECT_NE(svg.find("Actual size (100%)"), std::string::npos);
  EXPECT_NE(svg.find("ids 2, 3"), std::string::npos);
  EXPECT_NE(svg.find("A: 150.0 mm"), std::string::npos);

  // Its markers are what the detector looks for.
  const cv::Mat paper = RenderFocusTarget(1, 4.0);
  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
#if CV_VERSION_MINOR >= 9
  const cv::Ptr<cv::aruco::Dictionary> dictionary =
      cv::makePtr<cv::aruco::Dictionary>(
          cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50));
#else
  const cv::Ptr<cv::aruco::Dictionary> dictionary =
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
#endif
  cv::aruco::detectMarkers(paper, dictionary, corners, ids);
  std::sort(ids.begin(), ids.end());
  EXPECT_EQ(ids, (std::vector<int>{2, 3}));
}

// The PDF is one letter page at exact size, and its cross-reference table
// points at its objects.
TEST(FocusTargetTest, PdfIsALetterPage) {
  const std::string pdf = FocusTargetPdf(2);
  // Kept with the test's outputs, to look at.
  if (const char *outputs = std::getenv("TEST_UNDECLARED_OUTPUTS_DIR")) {
    std::ofstream(std::string(outputs) + "/focus_target_3.pdf") << pdf;
  }
  ASSERT_TRUE(pdf.starts_with("%PDF-1.4\n"));
  ASSERT_TRUE(pdf.ends_with("%%EOF\n"));
  EXPECT_NE(pdf.find("/MediaBox [0 0 612 792]"), std::string::npos);
  EXPECT_NE(pdf.find("Focus target 3 of 5"), std::string::npos);
  EXPECT_NE(pdf.find("Markers 4x4_50 ids 4, 5"), std::string::npos);
  const size_t xref = std::stoul(pdf.substr(pdf.rfind("startxref\n") + 10));
  ASSERT_EQ(pdf.substr(xref, 5), "xref\n");
  // Each object's offset, after the free entry.
  size_t line = pdf.find('\n', pdf.find('\n', xref + 5) + 1) + 1;
  for (int object = 1; object <= 6; ++object) {
    const size_t offset = std::stoul(pdf.substr(line, 10));
    EXPECT_EQ(pdf.substr(offset, std::to_string(object).size() + 6),
              std::to_string(object) + " 0 obj")
        << object;
    line += 20;
  }
}

// The blur is the defocus disk's diameter, in pixels, near enough to tell
// 1 from 2 from 4; the star's centre to a fraction of a pixel; the distance
// to under a percent.
TEST(FocusTargetTest, MeasuresTheBlurCentreAndDistance) {
  for (const double blur : {1.0, 2.0, 4.0}) {
    const View view = See({{0, Facing(0.05, -0.03, 1.2)}}, blur);
    const std::vector<FocusTargetMeasurement> found =
        MeasureFocusTargets(view.image, Pinhole(), {});
    ASSERT_EQ(found.size(), 1u) << blur;
    const FocusTargetMeasurement &m = found[0];
    EXPECT_EQ(m.sheet, 0);
    EXPECT_EQ(m.markers, 2);
    ASSERT_TRUE(m.blur_px.has_value()) << blur;
    EXPECT_NEAR(*m.blur_px, blur, 0.15 * blur + 0.25) << blur;
    EXPECT_LT(cv::norm(m.centre - view.centre), 0.3) << blur;
    EXPECT_NEAR(m.distance_m, view.distance_m, 0.01 * view.distance_m);
    EXPECT_LT(m.tilt_deg, 2.5);
  }
}

// Sharper is smaller, all the way down: what turning the lens watches.
TEST(FocusTargetTest, BlurRisesWithDefocus) {
  double last = 0;
  for (const double blur : {0.5, 1.5, 3.0, 6.0}) {
    const View view = See({{0, Facing(0, 0, 1.0)}}, blur);
    const auto found = MeasureFocusTargets(view.image, Pinhole(), {});
    ASSERT_EQ(found.size(), 1u);
    ASSERT_TRUE(found[0].blur_px.has_value());
    EXPECT_GT(*found[0].blur_px, last) << blur;
    last = *found[0].blur_px;
  }
}

// Turned, the star's centre is still found, and the turn measured.
TEST(FocusTargetTest, ATurnedSheet) {
  const double turn = 25.0 * M_PI / 180.0;
  const View view = See({{0, Facing(0, 0, 1.2, turn)}}, 2.0);
  const auto found = MeasureFocusTargets(view.image, Pinhole(), {});
  ASSERT_EQ(found.size(), 1u);
  EXPECT_LT(cv::norm(found[0].centre - view.centre), 0.3);
  EXPECT_NEAR(found[0].tilt_deg, 25.0, 2.0);
  // Turned about its vertical, so its tip is small and its turn is the tilt.
  EXPECT_NEAR(std::abs(found[0].turn_deg), 25.0, 2.0);
  EXPECT_LT(std::abs(found[0].tip_deg), 2.0);
  ASSERT_TRUE(found[0].blur_px.has_value());
  EXPECT_NEAR(*found[0].blur_px, 2.0, 0.6);
}

// Printed small, it looks farther than it is, unless its measured size says
// so.
TEST(FocusTargetTest, ThePrintedSizeGivesTheDistance) {
  const View view = See({{0, Facing(0, 0, 1.0, 0, 0.97)}}, 1.0, 0.97);
  const auto trusted = MeasureFocusTargets(view.image, Pinhole(), {});
  const auto measured = MeasureFocusTargets(view.image, Pinhole(),
                                            {.across = 0.97, .down = 0.97});
  ASSERT_EQ(trusted.size(), 1u);
  ASSERT_EQ(measured.size(), 1u);
  EXPECT_NEAR(measured[0].distance_m, 1.0, 0.01);
  // Taken at its designed size, it's 3% farther.
  EXPECT_NEAR(trusted[0].distance_m / measured[0].distance_m, 1.0 / 0.97,
              0.002);
}

// Off to a corner of the picture, square to the camera's axis as on a wall,
// it reads square: corners are set flat, not turned to face the camera.
TEST(FocusTargetTest, ASheetOnAWallInACorner) {
  const View view = See({{0, Facing(0.45, -0.3, 1.2)}}, 1.5);
  const auto found = MeasureFocusTargets(view.image, Pinhole(), {});
  ASSERT_EQ(found.size(), 1u);
  EXPECT_LT(found[0].tilt_deg, 2.5);
  EXPECT_NEAR(found[0].distance_m, 1.2, 0.012);
}

// Several sheets at once, each told apart by its markers.
TEST(FocusTargetTest, SeveralSheets) {
  const View view =
      See({{1, Facing(-0.35, -0.2, 1.4)}, {2, Facing(0.35, 0.2, 1.4)}}, 1.5);
  const auto found = MeasureFocusTargets(view.image, Pinhole(), {});
  ASSERT_EQ(found.size(), 2u);
  EXPECT_EQ(found[0].sheet, 1);
  EXPECT_EQ(found[1].sheet, 2);
  EXPECT_LT(found[0].centre.x, kSize.width / 2.0);
  EXPECT_GT(found[1].centre.x, kSize.width / 2.0);
}

}  // namespace
}  // namespace frc::vision::testing
