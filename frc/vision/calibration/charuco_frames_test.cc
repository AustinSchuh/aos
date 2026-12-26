// Scores the ChArUco detector on real frames.  They are all from one KAYETON
// camera (an AR0234 behind a 3.3 mm lens), and one 14x9 board.
//
// This checks how many corners the detector finds, how accurate they are, and
// whether it keeps finding them from frame to frame.  It's easy to improve one
// of these by making another one worse, so a change to the detector has to keep
// all three.  For example:
//
// - Keeping corners where the markers say they roughly are finds 10% more of
//   them, but a fifth of those are more than a pixel off.
// - Treating the low contrast of small squares as bad light rejects the views
//   in the corners of the image.  Those tell us the most about a lens.
// - Treating a glare as darkness rejects a view with 60 good corners.
// - Matching only the corner itself, inside the white margin around the
//   markers, leaves 2 pixels to match when the squares are small.  That misses
//   a fifth of the corners near the corners of the image, and the rest are 3
//   times as far off.  Matching the markers around it too finds nearly all of
//   them.
// - Detecting the board from scratch in every frame loses it in some of them,
//   when its markers are barely big enough to read.
//
// Most of these frames were picked because they are hard.  The board is small,
// dim, in a shadow, or hanging off the edge of the image.  They are cropped to
// the board.  The test pastes them back where they were, on a gray image.  The
// _xX_yY in the name says where that is.
//
// If a frame goes wrong on a robot, add it to charuco_test_frames in
// repositories_internal.bzl.  calibration_server saves the frame of each
// capture in its session's folder.  When a change finds more corners, raise the
// numbers here.

#include <algorithm>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "gtest/gtest.h"
#include "opencv2/imgcodecs.hpp"

#include "frc/vision/calibration/charuco_detector.h"
#include "frc/vision/calibration/intrinsics_solver.h"
#include "frc/vision/util/charuco_board.h"
#include "tools/cpp/runfiles/runfiles.h"

namespace frc::vision::testing {
namespace {

const cv::Size kSize(1920, 1200);

// Roughly the camera's lens.  DetectCharuco uses it to find the board's pose,
// and the solve starts from it.
CameraLens Lens() {
  return CameraLens{
      .camera_matrix =
          (cv::Mat_<double>(3, 3) << 1110.5, 0, 966.5, 0, 1110.6, 560, 0, 0, 1),
      .dist_coeffs =
          (cv::Mat_<double>(4, 1) << -0.1212, 0.0317, -0.01205, 0.0012),
      .distortion_model = calibration::DistortionModel::KANNALA_BRANDT};
}

struct Frame {
  std::string name;
  // The fewest corners that have to be found.  This is 3 fewer than were found
  // when the frame was added.
  int least_corners;
};

const std::vector<Frame> kFrames = {
    {"glare_0003_x1008_y229.png", 55},
    {"glare_0010_x1002_y228.png", 70},
    {"session111_0047_x0_y0.png", 99},
    {"session111_0084_x0_y920.png", 75},
    {"session111_0099_x1654_y912.png", 98},
    {"session2_0001_x57_y104.png", 100},
    {"session2_0008_x55_y730.png", 101},
    {"session2_0030_x51_y21.png", 101},
    {"session2_0032_x1543_y899.png", 101},
    {"session2_0034_x639_y137.png", 99},
    {"session2_0041_x0_y925.png", 89},
    {"session2_0050_x1517_y90.png", 101},
    {"session2_0072_x1484_y34.png", 101},
    {"session2_0078_x1025_y42.png", 100},
    {"session2_0093_x960_y342.png", 101},
    {"session3_0010_x1483_y0.png", 91},
    {"session3_0015_x125_y124.png", 101},
    {"session3_0018_x161_y819.png", 75},
    {"session3_0022_x61_y54.png", 101},
    {"session3_0026_x111_y335.png", 101},
    {"session3_0029_x639_y657.png", 101},
    {"session3_0030_x50_y883.png", 101},
    {"session47_0004_x100_y793.png", 101},
    {"session47_0011_x619_y150.png", 101},
    {"session47_0014_x133_y99.png", 100},
    {"session47_0016_x54_y157.png", 101},
    {"session47_0017_x17_y119.png", 101},
    {"session47_0018_x1424_y713.png", 101},
    {"session47_0020_x1530_y826.png", 101},
    {"session47_0022_x62_y875.png", 101},
    {"session47_0023_x187_y46.png", 101},
    {"session47_0024_x1447_y0.png", 101},
    {"session47_0026_x117_y0.png", 97},
    {"session47_0029_x1527_y66.png", 101},
    {"session47_0030_x117_y76.png", 82},
    {"session47_0032_x127_y77.png", 101},
    {"session47_0034_x115_y173.png", 101},
    {"session47_0035_x1111_y119.png", 101},
    {"session47_0040_x1155_y936.png", 79},
    {"session47_0042_x303_y349.png", 101},
    {"session47_0044_x971_y610.png", 93},
    {"session47_0045_x898_y223.png", 99},
    {"session72_0018_x1204_y193.png", 99},
    {"session72_0026_x0_y38.png", 101},
    {"session72_0039_x748_y164.png", 78},
    {"session72_0049_x1475_y931.png", 101},
    {"session72_0051_x1509_y72.png", 101},
    {"session72_0060_x58_y785.png", 101},
    {"session72_0070_x1205_y564.png", 101},
};

// Loads a frame, and pastes it where it was in the camera's image.
cv::Mat Load(const std::string &name) {
  using bazel::tools::cpp::runfiles::Runfiles;
  std::string error;
  const std::unique_ptr<Runfiles> runfiles(
      Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY, &error));
  ABSL_CHECK(runfiles != nullptr) << error;
  const cv::Mat crop = cv::imread(
      runfiles->Rlocation("charuco_test_frames/" + name), cv::IMREAD_GRAYSCALE);
  int x = 0, y = 0;
  EXPECT_FALSE(crop.empty()) << name;
  EXPECT_EQ(std::sscanf(name.c_str() + name.rfind("_x"), "_x%d_y%d", &x, &y), 2)
      << name;
  cv::Mat image(kSize, CV_8U, cv::Scalar(128));
  crop.copyTo(image(cv::Rect(cv::Point(x, y), crop.size())));
  return image;
}

// The detector finds enough corners, and they agree with each other.  One lens
// and one board, solved from all of them, fit them with little error left over.
TEST(CharucoFramesTest, FindsManyCornersAndGoodOnes) {
  const calibration::BoardSpecT board = DefaultBoard();
  std::vector<CharucoCapture> captures;
  std::vector<std::string> names;
  int total = 0;
  for (const Frame &frame : kFrames) {
    const CharucoDetection detection =
        DetectCharuco(board, Load(frame.name), Lens());
    EXPECT_GE(static_cast<int>(detection.capture.ids.size()),
              frame.least_corners)
        << frame.name;
    total += detection.capture.ids.size();
    if (static_cast<int>(detection.capture.ids.size()) >= kMinCharucoCorners) {
      captures.push_back(detection.capture);
      names.push_back(frame.name);
    }
  }
  const aos::Result<IntrinsicsSolution> solution = SolveIntrinsics(
      board, captures, kSize, Lens(),
      SolveOptions{.model = calibration::DistortionModel::KANNALA_BRANDT});
  ASSERT_TRUE(solution.has_value()) << solution.error();
  double worst = 0;
  int off = 0;
  for (size_t i = 0; i < captures.size(); ++i) {
    EXPECT_LT(solution->per_view_errors[i], 0.4) << names[i];
    for (const cv::Point2f &residual : solution->residuals[i]) {
      worst = std::max(worst, cv::norm(residual));
      off += cv::norm(residual) > 1.0;
    }
  }
  ABSL_LOG(INFO) << total << " corners in " << captures.size()
                 << " frames, fit to " << solution->reprojection_error
                 << " px, the worst " << worst << " px, " << off
                 << " over a pixel";
  // When this was written, there were 4857 corners.  The RMS error was 0.065
  // px, and the worst was 0.32 px.
  EXPECT_GE(total, 4815);
  EXPECT_LT(solution->reprojection_error, 0.08);
  EXPECT_LT(worst, 0.6);
  EXPECT_EQ(off, 0);
}

// A small board that is held still doesn't come and go when the image has more
// noise.
TEST(CharucoFramesTest, KeepsHoldOfASmallBoard) {
  const calibration::BoardSpecT board = DefaultBoard();
  cv::RNG random(1);
  for (const Frame &frame : kFrames) {
    if (!frame.name.starts_with("session3_0030") &&
        !frame.name.starts_with("session3_0010") &&
        !frame.name.starts_with("session47_0022")) {
      continue;
    }
    const cv::Mat image = Load(frame.name);
    CharucoFollower follower(board);
    follower.Look(image, Lens());
    for (int i = 0; i < 12; ++i) {
      cv::Mat noise(kSize, CV_16S), noisy;
      random.fill(noise, cv::RNG::NORMAL, 0, 4);
      image.convertTo(noisy, CV_16S);
      noisy += noise;
      noisy.convertTo(noisy, CV_8U);
      EXPECT_GE(
          static_cast<int>(follower.Look(noisy, Lens()).capture.ids.size()),
          frame.least_corners * 0.9)
          << frame.name << " " << i;
    }
  }
}

// A board with small squares, 17 pixels each, isn't dim if it's well lit.
TEST(CharucoFramesTest, SmallSquaresArentBadLight) {
  const calibration::BoardSpecT board = DefaultBoard();
  for (const Frame &frame : kFrames) {
    if (!frame.name.starts_with("session3_0030")) continue;
    EXPECT_EQ(DetectCharuco(board, Load(frame.name), Lens()).dim.size(), 0u);
    return;
  }
  FAIL() << "The frame's gone";
}

// A ceiling light washes out part of the board.  The detector has to call that
// a glare, and not dim, because a capture is held back when its corners are
// dim.  The corners that are left are good.
TEST(CharucoFramesTest, GlareIsntTheDark) {
  const calibration::BoardSpecT board = DefaultBoard();
  int frames = 0;
  for (const Frame &frame : kFrames) {
    if (!frame.name.starts_with("glare")) continue;
    ++frames;
    const CharucoDetection detection =
        DetectCharuco(board, Load(frame.name), Lens());
    EXPECT_EQ(detection.dim.size(), 0u) << frame.name;
    EXPECT_GE(detection.glare, 30) << frame.name;
  }
  EXPECT_EQ(frames, 2);
}

}  // namespace
}  // namespace frc::vision::testing
