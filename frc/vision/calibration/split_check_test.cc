#include "frc/vision/calibration/split_check.h"

#include <cmath>
#include <random>

#include "absl/log/absl_log.h"
#include "gtest/gtest.h"
#include "opencv2/calib3d.hpp"

#include "frc/vision/util/charuco_board.h"

namespace frc::vision::testing {
namespace {

const cv::Size kSize(1920, 1200);

CameraLens Truth() {
  return CameraLens{
      .camera_matrix =
          (cv::Mat_<double>(3, 3) << 1110, 0, 966, 0, 1110, 560, 0, 0, 1),
      .dist_coeffs = (cv::Mat_<double>(4, 1) << -0.12, 0.03, -0.01, 0.0),
      .distortion_model = calibration::DistortionModel::KANNALA_BRANDT};
}

// Returns noisy captures of the board at `count` random poses, as Truth() sees
// it.
std::vector<CharucoCapture> Captures(const calibration::BoardSpecT &board,
                                     int count, int seed) {
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  std::mt19937 random(seed);
  std::uniform_real_distribution<double> unit(-1, 1);
  std::normal_distribution<float> noise(0, 0.15);
  std::vector<CharucoCapture> captures;
  while (static_cast<int>(captures.size()) < count) {
    const cv::Vec3d rvec(0.7 * unit(random), 0.7 * unit(random),
                         0.3 * unit(random));
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    const cv::Mat t = cv::Mat(cv::Vec3d(0.85 * unit(random), 0.5 * unit(random),
                                        1.2 + 0.3 * unit(random))) -
                      R * cv::Mat(cv::Vec3d(0.28, 0.18, 0));
    CharucoCapture capture;
    const std::vector<cv::Point2f> image =
        Truth().Project(corners, rvec, cv::Vec3d(t));
    for (size_t i = 0; i < image.size(); ++i) {
      if (!cv::Rect2f(5, 5, 1910, 1190).contains(image[i])) continue;
      capture.ids.push_back(i);
      capture.corners.push_back(image[i] +
                                cv::Point2f(noise(random), noise(random)));
    }
    if (capture.ids.size() >= 40) captures.push_back(std::move(capture));
  }
  return captures;
}

// The solve's true error should be less than what the check says 9 times in 10,
// but not a lot less.  This solves several sets of captures, and compares their
// true errors to what the check says about them.
TEST(SplitCheckTest, SaysHowFarOffTheSolveIs) {
  const calibration::BoardSpecT board = DefaultBoard();
  const std::atomic<bool> cancel(false);
  for (const int count : {40, 90}) {
    double said = 0, was = 0;
    int within = 0;
    for (int seed = 1; seed <= 12; ++seed) {
      const std::vector<CharucoCapture> captures = Captures(board, count, seed);
      const aos::Result<IntrinsicsSolution> solution = SolveIntrinsics(
          board, captures, kSize, Truth(), SolveOptions{.log = false});
      ASSERT_TRUE(solution.has_value()) << solution.error();
      const std::optional<SplitCheck> check =
          CheckBySplitting(board, captures, kSize, *solution, 20, cancel);
      ASSERT_TRUE(check.has_value());
      EXPECT_EQ(check->captures, count);
      EXPECT_EQ(check->splits, 20);
      EXPECT_EQ(check->map_px.size(),
                static_cast<size_t>(check->grid_x * check->grid_y));
      EXPECT_GT(check->worst_px, check->mean_px);
      EXPECT_GT(check->bend_sigma_mm, 0);
      // The board is never on its side, so its stretch can't be found.
      EXPECT_FALSE(check->stretch_sigma_mm.has_value());
      said += check->mean_px * check->mean_px;
      double squared = 0;
      const std::vector<double> off = LensDifference(
          solution->lens, Truth(), kSize, check->grid_x, check->grid_y);
      for (const double d : off) squared += d * d;
      was += squared / off.size();
      within += std::sqrt(squared / off.size()) <= check->mean_px;
    }
    ABSL_LOG(INFO) << count << " captures: said " << std::sqrt(said / 12)
                   << " px, was " << std::sqrt(was / 12) << ", within "
                   << within << " of 12";
    // Both should be tenths of a pixel.  This catches a ray that has gone wrong
    // in a corner of the image.
    EXPECT_LT(std::sqrt(said / 12), 2);
    EXPECT_LT(std::sqrt(was / 12), 2);
    // With few captures, the check says too much, because half of them don't
    // reach the corners of the image.
    EXPECT_LT(std::sqrt(said / was), count < 60 ? 3.5 : 2.2);
    EXPECT_GT(std::sqrt(said / was), 1.0);
  }
}

// The captures only cover the middle of the image, so the check says that it
// doesn't know what the lens does in the corners.
TEST(SplitCheckTest, DoesntKnowWhereTheBoardHasntBeen) {
  const calibration::BoardSpecT board = DefaultBoard();
  std::vector<CharucoCapture> captures = Captures(board, 40, 3);
  for (CharucoCapture &capture : captures) {
    CharucoCapture middle;
    for (size_t i = 0; i < capture.ids.size(); ++i) {
      if (cv::norm(capture.corners[i] - cv::Point2f(966, 560)) > 450) continue;
      middle.ids.push_back(capture.ids[i]);
      middle.corners.push_back(capture.corners[i]);
    }
    capture = middle;
  }
  std::erase_if(captures, [](const CharucoCapture &capture) {
    return capture.ids.size() < 30;
  });
  ASSERT_GE(captures.size(), static_cast<size_t>(kLeastToSplit));
  const aos::Result<IntrinsicsSolution> solution = SolveIntrinsics(
      board, captures, kSize, Truth(), SolveOptions{.log = false});
  ASSERT_TRUE(solution.has_value()) << solution.error();
  const std::optional<SplitCheck> check = CheckBySplitting(
      board, captures, kSize, *solution, 8, std::atomic<bool>(false));
  ASSERT_TRUE(check.has_value());
  EXPECT_LT(check->map_px[8 * 24 + 12], 3);
  EXPECT_GT(check->worst_px, 5);
  EXPECT_LE(check->worst_px, 10.001);
}

TEST(SplitCheckTest, GivesUp) {
  const calibration::BoardSpecT board = DefaultBoard();
  const std::vector<CharucoCapture> captures = Captures(board, 24, 1);
  const aos::Result<IntrinsicsSolution> solution = SolveIntrinsics(
      board, captures, kSize, Truth(), SolveOptions{.log = false});
  ASSERT_TRUE(solution.has_value()) << solution.error();
  EXPECT_FALSE(CheckBySplitting(board, captures, kSize, *solution, 8,
                                std::atomic<bool>(true))
                   .has_value());
  const std::vector<CharucoCapture> few(captures.begin(),
                                        captures.begin() + 12);
  EXPECT_FALSE(CheckBySplitting(board, few, kSize, *solution, 8,
                                std::atomic<bool>(false))
                   .has_value());
}

TEST(SplitCheckTest, TheSameLensIsNoDifferent) {
  for (const double d : LensDifference(Truth(), Truth(), kSize, 6, 4)) {
    EXPECT_LT(d, 0.01);
  }
}

}  // namespace
}  // namespace frc::vision::testing
