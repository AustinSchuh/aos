#include "frc/vision/calibration/focus_target.h"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <random>

#include "gtest/gtest.h"
#include "opencv2/aruco.hpp"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"

#include "frc/vision/util/charuco_board.h"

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
                    .distortion_model = calibration::DistortionModel::OPENCV};
}

// The lens of the KAYETON camera on orin-1868-1.  It is 109 degrees wide, and
// bends lines near the edges of the image.
const cv::Size kFisheyeSize(1920, 1200);
CameraLens Fisheye() {
  return CameraLens{
      .camera_matrix = (cv::Mat_<double>(3, 3) << 1108.8522, 0, 967.03577, 0,
                        1107.5303, 560.2579, 0, 0, 1),
      .dist_coeffs = (cv::Mat_<double>(4, 1) << -0.12370468, 0.039823744,
                      -0.023200147, 0.005431326),
      .distortion_model = calibration::DistortionModel::KANNALA_BRANDT};
}

// Returns a blur kernel for a disk `diameter` pixels across.  It's antialiased
// and adds up to 1.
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

// An image of a sheet, and the true position of its star.
struct View {
  cv::Mat image;
  cv::Point2d center;
  double distance_m;
};

// How many subpixels each pixel is divided into, in x and in y.
constexpr int kOver = 4;

// Turns `big`, an image of subpixels, into the final image.  It's blurred with
// a disk that is `blur` pixels across, averaged down to pixels, and then
// `noise` is added.  `box` can say which pixels aren't background, so that only
// those are blurred.
void Finish(cv::Mat big, cv::Size size, double blur, double noise, View *view,
            cv::Rect box = cv::Rect()) {
  if (blur > 0) {
    // Only blur the part that isn't background, if we know where that is.
    cv::Mat part = big;
    if (!box.empty()) {
      const cv::Rect around(box.x - 12, box.y - 12, box.width + 24,
                            box.height + 24);
      const cv::Rect in = around & cv::Rect(0, 0, size.width, size.height);
      part = big(cv::Rect(in.x * kOver, in.y * kOver, in.width * kOver,
                          in.height * kOver));
    }
    cv::filter2D(part, part, -1, Disk(blur * kOver), cv::Point(-1, -1), 0,
                 cv::BORDER_REPLICATE);
  }
  cv::Mat small;
  cv::resize(big, small, size, 0, 0, cv::INTER_AREA);
  if (noise > 0) {
    cv::Mat n(size, CV_32F);
    cv::randn(n, 0, noise);
    small += n;
  }
  small.convertTo(view->image, CV_8UC1);
}

// Returns what a pinhole camera sees of `sheets`.  Each is a sheet number and
// the pose (rvec, tvec) of its top left corner.  They're printed at `printed`
// times their designed size, and blurred by a disk that is `blur` pixels
// across.
//
// Each pixel is divided into 4 x 4 subpixels.  Each subpixel gets the exact
// color of the sheet where its ray hits.  They're then averaged, like a real
// pixel averages light.
View See(std::vector<std::pair<int, std::pair<cv::Vec3d, cv::Vec3d>>> sheets,
         double blur, double printed = 1.0, double noise = 1.0) {
  cv::Mat big(kSize.height * kOver, kSize.width * kOver, CV_32F,
              cv::Scalar(90));
  // The middle of subpixel i is (i + 0.5) / 4 pixels from the edge of the
  // image.
  const cv::Matx33d K(kFocalPx * kOver, 0, kSize.width / 2.0 * kOver - 0.5, 0,
                      kFocalPx * kOver, kSize.height / 2.0 * kOver - 0.5, 0, 0,
                      1);
  View view;
  for (const auto &[sheet, pose] : sheets) {
    cv::Matx33d R;
    cv::Rodrigues(pose.first, R);
    const cv::Matx33d Rt(R(0, 0), R(0, 1), pose.second[0], R(1, 0), R(1, 1),
                         pose.second[1], R(2, 0), R(2, 1), pose.second[2]);
    // The homography from millimeters on the sheet as designed to subpixels,
    // and its inverse.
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
    view.center =
        cv::Point2d(kFocalPx * star[0] / star[2] + kSize.width / 2.0,
                    kFocalPx * star[1] / star[2] + kSize.height / 2.0);
    view.distance_m = star[2];
  }
  Finish(big, kSize, blur, noise, &view);
  return view;
}

// Like See(), but for one sheet and a lens with distortion.
View SeeThrough(const CameraLens &lens, cv::Size size, int sheet,
                std::pair<cv::Vec3d, cv::Vec3d> pose, double blur) {
  cv::Mat big(size.height * kOver, size.width * kOver, CV_32F, cv::Scalar(90));
  cv::Matx33d R;
  cv::Rodrigues(pose.first, R);
  const cv::Matx33d K(lens.camera_matrix.ptr<double>());
  const cv::Vec3d &t = pose.second;
  const cv::Matx33d H = K *
                        cv::Matx33d(R(0, 0), R(0, 1), t[0], R(1, 0), R(1, 1),
                                    t[1], R(2, 0), R(2, 1), t[2]) *
                        cv::Matx33d(1e-3, 0, 0, 0, 1e-3, 0, 0, 0, 1);
  const cv::Matx33d back = H.inv();
  // Find which part of the image the sheet covers, from points around its edge.
  std::vector<cv::Point3f> rim;
  for (double f = 0; f <= 1.0; f += 0.05) {
    for (const cv::Point2d p : {cv::Point2d(f, 0), cv::Point2d(f, 1),
                                cv::Point2d(0, f), cv::Point2d(1, f)}) {
      rim.emplace_back(p.x * kSheetWidthMm / 1000.0,
                       p.y * kSheetHeightMm / 1000.0, 0);
    }
  }
  const cv::Rect box =
      cv::boundingRect(lens.Project(rim, pose.first, pose.second)) &
      cv::Rect(0, 0, size.width, size.height);
  std::vector<cv::Point2f> row(box.width * kOver);
  for (int y = box.y * kOver; y < (box.y + box.height) * kOver; ++y) {
    for (int i = 0; i < box.width * kOver; ++i) {
      row[i] = cv::Point2f(box.x + (i + 0.5) / kOver, (y + 0.5) / kOver);
    }
    const std::vector<cv::Point2f> flat = lens.Undistort(row);
    for (int i = 0; i < box.width * kOver; ++i) {
      const cv::Vec3d q = back * cv::Vec3d(flat[i].x, flat[i].y, 1);
      const std::optional<uint8_t> shade =
          FocusTargetShade(sheet, q[0] / q[2], q[1] / q[2]);
      if (shade.has_value()) big.at<float>(y, box.x * kOver + i) = *shade;
    }
  }
  const cv::Vec3d star =
      R * cv::Vec3d(kStarXMm / 1000.0, kStarYMm / 1000.0, 0) + t;
  View view;
  view.center = lens.Project({cv::Point3f(star[0], star[1], star[2])},
                             cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0))[0];
  view.distance_m = star[2];
  Finish(big, size, blur, 1.0, &view, box);
  return view;
}

// Returns the pose of a sheet with its star's center at (x, y, z), in meters.
// It's parallel to the camera's sensor, and then turned about its vertical axis
// by `turn` radians.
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

TEST(FocusTargetTest, ContrastAfterDefocusFallsToZeroAt122) {
  EXPECT_NEAR(ContrastAfterDefocus(0.0), 1.0, 1e-12);
  EXPECT_NEAR(ContrastAfterDefocus(1.2197), 0.0, 1e-3);
  EXPECT_GT(ContrastAfterDefocus(0.5), ContrastAfterDefocus(0.8));
}

// The detector should find the markers that we draw.
TEST(FocusTargetTest, TheSheetToPrint) {
  const cv::Mat paper = RenderFocusTarget(1, 4.0);
  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  const cv::Ptr<cv::aruco::Dictionary> dictionary =
      PredefinedDictionary(cv::aruco::DICT_4X4_50);
  cv::aruco::detectMarkers(paper, dictionary, corners, ids);
  std::sort(ids.begin(), ids.end());
  EXPECT_EQ(ids, (std::vector<int>{2, 3}));
}

// The PDF should have five letter pages, and its cross-reference table should
// point to its objects.
TEST(FocusTargetTest, PdfIsALetterPageASheet) {
  const std::string pdf = FocusTargetsPdf();
  // Save the PDF with the test's outputs, so that it can be looked at.
  if (const char *outputs = std::getenv("TEST_UNDECLARED_OUTPUTS_DIR")) {
    std::ofstream(std::string(outputs) + "/focus_targets.pdf") << pdf;
  }
  ASSERT_TRUE(pdf.starts_with("%PDF-1.4\n"));
  ASSERT_TRUE(pdf.ends_with("%%EOF\n"));
  EXPECT_NE(pdf.find("/Count 5"), std::string::npos);
  size_t pages = 0;
  for (size_t at = pdf.find("/MediaBox [0 0 612 792]"); at != std::string::npos;
       at = pdf.find("/MediaBox [0 0 612 792]", at + 1)) {
    ++pages;
  }
  EXPECT_EQ(pages, 5u);
  for (int sheet = 1; sheet <= 5; ++sheet) {
    EXPECT_NE(pdf.find("Focus target " + std::to_string(sheet) + " of 5"),
              std::string::npos)
        << sheet;
  }
  EXPECT_NE(pdf.find("Markers 4x4_50 ids 4, 5"), std::string::npos);
  const size_t xref = std::stoul(pdf.substr(pdf.rfind("startxref\n") + 10));
  ASSERT_EQ(pdf.substr(xref, 5), "xref\n");
  // Check each object's offset.  The first entry in the table is the free one.
  // After it are the catalog, the page tree, two fonts, and then a page and its
  // contents for each sheet.
  size_t line = pdf.find('\n', pdf.find('\n', xref + 5) + 1) + 1;
  for (int object = 1; object <= 4 + 2 * 5; ++object) {
    const size_t offset = std::stoul(pdf.substr(line, 10));
    EXPECT_EQ(pdf.substr(offset, std::to_string(object).size() + 6),
              std::to_string(object) + " 0 obj")
        << object;
    line += 20;
  }
}

// The blur should be accurate enough to tell 1, 2 and 4 pixels apart.  The
// star's center should be within a fraction of a pixel, and the distance within
// 1%.
TEST(FocusTargetTest, MeasuresTheBlurCenterAndDistance) {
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
    EXPECT_LT(cv::norm(m.center - view.center), 0.3) << blur;
    EXPECT_NEAR(m.distance_m, view.distance_m, 0.01 * view.distance_m);
    // The error depends on where the sheet lands on the pixels.  It ranges from
    // 0.3 to 3.7 degrees.
    EXPECT_LT(m.tilt_deg, 4);
  }
}

// More blur should always read as more.  The user watches this number while
// turning the lens to focus it.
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

// A sheet that isn't square to the camera should still be measured, and so
// should its angles.
TEST(FocusTargetTest, YawAndPitch) {
  for (const auto &[yaw_deg, pitch_deg] :
       {std::pair(25.0, 0.0), std::pair(-25.0, 0.0), std::pair(0.0, 20.0),
        std::pair(-15.0, -20.0)}) {
    SCOPED_TRACE(::testing::Message()
                 << "yaw " << yaw_deg << " pitch " << pitch_deg);
    const double yaw = yaw_deg * M_PI / 180.0;
    const double pitch = pitch_deg * M_PI / 180.0;
    cv::Matx33d about_y, about_x;
    cv::Rodrigues(cv::Vec3d(0, yaw, 0), about_y);
    cv::Rodrigues(cv::Vec3d(pitch, 0, 0), about_x);
    const cv::Matx33d R = about_y * about_x;
    cv::Vec3d rvec;
    cv::Rodrigues(R, rvec);
    const cv::Vec3d star(kStarXMm / 1000.0, kStarYMm / 1000.0, 0);
    const View view =
        See({{0, std::pair(rvec, cv::Vec3d(0, 0, 1.2) - R * star)}}, 2.0);
    const auto found = MeasureFocusTargets(view.image, Pinhole(), {});
    ASSERT_EQ(found.size(), 1u);
    EXPECT_LT(cv::norm(found[0].center - view.center), 0.3);
    EXPECT_NEAR(found[0].yaw_deg, yaw_deg, 2.0);
    EXPECT_NEAR(found[0].pitch_deg, pitch_deg, 2.0);
    EXPECT_NEAR(found[0].tilt_deg,
                std::acos(std::cos(yaw) * std::cos(pitch)) * 180.0 / M_PI, 2.0);
    ASSERT_TRUE(found[0].blur_px.has_value());
    EXPECT_NEAR(*found[0].blur_px, 2.0, 0.6);
  }
}

// A sheet that printed too small looks farther away than it is, unless its
// measured size is given.
TEST(FocusTargetTest, ThePrintedSizeGivesTheDistance) {
  const View view = See({{0, Facing(0, 0, 1.0, 0, 0.97)}}, 1.0, 0.97);
  const auto trusted = MeasureFocusTargets(view.image, Pinhole(), {});
  const auto measured = MeasureFocusTargets(view.image, Pinhole(),
                                            {.across = 0.97, .down = 0.97});
  ASSERT_EQ(trusted.size(), 1u);
  ASSERT_EQ(measured.size(), 1u);
  EXPECT_NEAR(measured[0].distance_m, 1.0, 0.01);
  // Assuming that it's the designed size makes it look 3% farther away.
  EXPECT_NEAR(trusted[0].distance_m / measured[0].distance_m, 1.0 / 0.97,
              0.002);
}

// A sheet on a wall that the camera faces squarely should read as square, even
// in the corner of the image.  It isn't facing the camera there, but it's
// parallel to the sensor.
TEST(FocusTargetTest, ASheetOnAWallInACorner) {
  const View view = See({{0, Facing(0.45, -0.3, 1.2)}}, 1.5);
  const auto found = MeasureFocusTargets(view.image, Pinhole(), {});
  ASSERT_EQ(found.size(), 1u);
  EXPECT_LT(found[0].tilt_deg, 2.5);
  EXPECT_NEAR(found[0].distance_m, 1.2, 0.012);
}

// A wide lens squeezes the star near the edges of the image.  The blur should
// still be the diameter of the disk.
TEST(FocusTargetTest, TheBlurAtAWideLensesEdges) {
  for (const auto &[x, y] :
       {std::pair(0.0, 0.0), std::pair(-0.97, 0.0), std::pair(0.97, 0.0),
        std::pair(0.0, 0.45), std::pair(-0.8, 0.4)}) {
    for (const double blur : {1.5, 2.5, 4.0}) {
      for (const double turn : {0.0, 0.17}) {
        SCOPED_TRACE(::testing::Message()
                     << x << ", " << y << " blur " << blur << " turn " << turn);
        const View view = SeeThrough(Fisheye(), kFisheyeSize, 0,
                                     Facing(x, y, 1.31, turn), blur);
        const auto found = MeasureFocusTargets(view.image, Fisheye(), {});
        ASSERT_EQ(found.size(), 1u);
        ASSERT_TRUE(found[0].blur_px.has_value());
        EXPECT_NEAR(*found[0].blur_px, blur, 0.1 * blur + 0.15);
        EXPECT_LT(cv::norm(found[0].center - view.center), 0.3);
        EXPECT_NEAR(found[0].distance_m, 1.31, 0.02);
      }
    }
  }
}

// Users focus the lens before calibrating it, so the blur has to be right with
// only a guess at the lens.  The distance doesn't have to be.
TEST(FocusTargetTest, TheBlurNeedsNoCalibration) {
  const CameraLens guess{
      .camera_matrix =
          (cv::Mat_<double>(3, 3) << 1100, 0, 960, 0, 1100, 600, 0, 0, 1),
      .dist_coeffs = cv::Mat::zeros(5, 1, CV_64F),
      .distortion_model = calibration::DistortionModel::OPENCV};
  for (const double x : {-0.97, 0.97}) {
    for (const double blur : {1.5, 3.0}) {
      SCOPED_TRACE(::testing::Message() << x << " blur " << blur);
      const View view = SeeThrough(Fisheye(), kFisheyeSize, 0,
                                   Facing(x, 0.0, 1.31, 0.09), blur);
      const auto found = MeasureFocusTargets(view.image, guess, {});
      ASSERT_EQ(found.size(), 1u);
      ASSERT_TRUE(found[0].blur_px.has_value());
      EXPECT_NEAR(*found[0].blur_px, blur, 0.1 * blur + 0.05);
      EXPECT_LT(cv::norm(found[0].center - view.center), 0.3);
    }
  }
}

// Several sheets in one image should be told apart by their markers.
TEST(FocusTargetTest, SeveralSheets) {
  const View view =
      See({{1, Facing(-0.35, -0.2, 1.4)}, {2, Facing(0.35, 0.2, 1.4)}}, 1.5);
  const auto found = MeasureFocusTargets(view.image, Pinhole(), {});
  ASSERT_EQ(found.size(), 2u);
  EXPECT_EQ(found[0].sheet, 1);
  EXPECT_EQ(found[1].sheet, 2);
  EXPECT_LT(found[0].center.x, kSize.width / 2.0);
  EXPECT_GT(found[1].center.x, kSize.width / 2.0);
}

}  // namespace
}  // namespace frc::vision::testing
