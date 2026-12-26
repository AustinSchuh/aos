#include "frc/vision/calibration/intrinsics_solver.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <random>

#include "absl/log/absl_log.h"
#include "gtest/gtest.h"
#include "opencv2/calib3d.hpp"

#include "frc/vision/util/charuco_board.h"

namespace frc::vision::testing {
namespace {

constexpr int kWidth = 1600, kHeight = 1304;

const cv::Mat &TrueCameraMatrix() {
  static const cv::Mat kMatrix =
      (cv::Mat_<double>(3, 3) << 1000, 0, 810, 0, 1001, 640, 0, 0, 1);
  return kMatrix;
}

const cv::Mat &TrueDistCoeffs() {
  static const cv::Mat kCoeffs = (cv::Mat_<double>(1, 8) << 0.12, -0.05, 0.001,
                                  -0.0005, 0.01, 0.1, -0.04, 0.008);
  return kCoeffs;
}

CameraLens TrueLens() {
  return CameraLens{.camera_matrix = TrueCameraMatrix(),
                    .dist_coeffs = TrueDistCoeffs(),
                    .distortion_model = calibration::DistortionModel::OPENCV};
}

// The same model that OpenCV's calibrateCameraCharuco solves for.
const SolveOptions kFlatRational{
    .model = calibration::DistortionModel::OPENCV_RATIONAL,
    .board_bend = false};

// Returns captures of the board at `count` random poses, as the true camera
// sees it.  They only have the corners that are in the image, and there isn't
// any noise.
std::vector<CharucoCapture> Captures(const calibration::BoardSpecT &board,
                                     int count) {
  std::mt19937 random(4646);
  std::uniform_real_distribution<double> tilt(-0.6, 0.6), shift(-0.35, 0.35),
      distance(0.8, 1.6);
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  std::vector<CharucoCapture> captures;
  while (static_cast<int>(captures.size()) < count) {
    const cv::Vec3d rvec(tilt(random), tilt(random), tilt(random) / 2);
    // Center the board on the optical axis, and then shift it.
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    const cv::Vec3d center(0.26, 0.16, 0.0);
    cv::Mat t = cv::Mat(cv::Vec3d(shift(random), shift(random) * 0.8,
                                  distance(random))) -
                R * cv::Mat(center);
    const cv::Vec3d tvec(t);
    std::vector<cv::Point2f> projected;
    cv::projectPoints(corners, rvec, tvec, TrueCameraMatrix(), TrueDistCoeffs(),
                      projected);
    CharucoCapture capture;
    for (size_t i = 0; i < projected.size(); ++i) {
      if (projected[i].x >= 0 && projected[i].x < kWidth &&
          projected[i].y >= 0 && projected[i].y < kHeight) {
        capture.ids.push_back(i);
        capture.corners.push_back(projected[i]);
      }
    }
    if (capture.ids.size() >= 40) {
      captures.push_back(std::move(capture));
    }
  }
  return captures;
}

TEST(IntrinsicsSolverTest, RecoversTheCamera) {
  const calibration::BoardSpecT board = DefaultBoard();
  const std::vector<CharucoCapture> captures = Captures(board, 70);

  const cv::Mat guess =
      (cv::Mat_<double>(3, 3) << 950, 0, 800, 0, 950, 652, 0, 0, 1);
  const auto start = std::chrono::steady_clock::now();
  aos::Result<IntrinsicsSolution> solution = SolveIntrinsics(
      board, captures, cv::Size(kWidth, kHeight),
      CameraLens{.camera_matrix = guess,
                 .dist_coeffs = cv::Mat::zeros(1, 8, CV_64F),
                 .distortion_model = calibration::DistortionModel::OPENCV},
      kFlatRational);
  ABSL_LOG(INFO) << "Solving 70 captures took "
                 << std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - start)
                        .count()
                 << " s";
  ASSERT_TRUE(solution.has_value()) << solution.error();

  EXPECT_LT(solution->reprojection_error, 1e-3);
  EXPECT_LT(cv::norm(solution->lens.camera_matrix - TrueCameraMatrix()), 1e-2);
  ASSERT_EQ(solution->per_view_errors.size(), captures.size());
  ASSERT_EQ(solution->residuals.size(), captures.size());
  for (size_t i = 0; i < captures.size(); ++i) {
    ASSERT_EQ(solution->residuals[i].size(), captures[i].ids.size());
    for (const cv::Point2f &residual : solution->residuals[i]) {
      EXPECT_LT(cv::norm(residual), 1e-2);
    }
  }
}

TEST(IntrinsicsSolverTest, ShowsTheBadCapture) {
  const calibration::BoardSpecT board = DefaultBoard();
  std::vector<CharucoCapture> captures = Captures(board, 20);
  // Shift one capture's corners, like a bad detection might.
  for (cv::Point2f &corner : captures[7].corners) {
    corner += cv::Point2f(corner.x * 0.004f, 0.0f);
  }
  aos::Result<IntrinsicsSolution> solution = SolveIntrinsics(
      board, captures, cv::Size(kWidth, kHeight), TrueLens(), kFlatRational);
  ASSERT_TRUE(solution.has_value()) << solution.error();
  const auto worst = std::max_element(solution->per_view_errors.begin(),
                                      solution->per_view_errors.end());
  EXPECT_EQ(worst - solution->per_view_errors.begin(), 7);
}

TEST(IntrinsicsSolverTest, NeedsCaptures) {
  const calibration::BoardSpecT board = DefaultBoard();
  EXPECT_FALSE(SolveIntrinsics(board, Captures(board, 3),
                               cv::Size(kWidth, kHeight), TrueLens(),
                               kFlatRational)
                   .has_value());
}

// Returns noisy captures from the lens `truth`.  `corners` is where the board's
// corners really are, which may not be where its spec says.  If `turned` is
// true, a third of the captures have the board on its side.
std::vector<CharucoCapture> CapturesOf(const std::vector<cv::Point3f> &corners,
                                       const CameraLens &truth, bool turned) {
  std::mt19937 random(11);
  std::uniform_real_distribution<double> tilt(-0.7, 0.7), shift(-0.4, 0.4),
      distance(0.8, 1.4);
  std::normal_distribution<float> noise(0, 0.09);
  std::vector<CharucoCapture> captures;
  while (captures.size() < 70) {
    cv::Vec3d rvec(tilt(random), tilt(random), tilt(random) / 2);
    cv::Mat R, turn;
    cv::Rodrigues(rvec, R);
    if (turned && captures.size() % 3 == 2) {
      cv::Rodrigues(cv::Vec3d(0, 0, CV_PI / 2), turn);
      R = R * turn;
      cv::Rodrigues(R, rvec);
    }
    const cv::Mat t = cv::Mat(cv::Vec3d(shift(random), shift(random) * 0.8,
                                        distance(random))) -
                      R * cv::Mat(cv::Vec3d(0.28, 0.18, 0));
    const std::vector<cv::Point2f> image =
        truth.Project(corners, rvec, cv::Vec3d(t));
    CharucoCapture capture;
    for (size_t i = 0; i < image.size(); ++i) {
      if (!cv::Rect2f(5, 5, kWidth - 10, kHeight - 10).contains(image[i])) {
        continue;
      }
      capture.ids.push_back(i);
      capture.corners.push_back(image[i] +
                                cv::Point2f(noise(random), noise(random)));
    }
    if (capture.ids.size() >= 40) captures.push_back(std::move(capture));
  }
  return captures;
}

// The board is bowed by a few tenths of a millimeter.  The solve finds the bend
// and the right lens.  When it assumes that the board is flat, the lens is off.
TEST(IntrinsicsSolverTest, SolvesForTheBoardsBend) {
  const calibration::BoardSpecT board = DefaultBoard();
  std::vector<cv::Point3f> corners = ChessboardCorners(board);
  const std::array<double, 3> bend = {1.2, -0.8, -0.4};
  for (cv::Point3f &p : corners) {
    const double x = p.x / 0.56 - 0.5, y = p.y / 0.36 - 0.5;
    p.z = (bend[0] * x * x + bend[1] * x * y + bend[2] * y * y) / 1000;
  }
  const cv::Mat K =
      (cv::Mat_<double>(3, 3) << 1000, 0, 810, 0, 1000, 640, 0, 0, 1);
  const cv::Mat k = (cv::Mat_<double>(4, 1) << -0.12, 0.03, -0.01, 0.001);
  const CameraLens truth{
      .camera_matrix = K,
      .dist_coeffs = k,
      .distortion_model = calibration::DistortionModel::KANNALA_BRANDT};
  const std::vector<CharucoCapture> captures =
      CapturesOf(corners, truth, /*turned=*/false);
  const aos::Result<IntrinsicsSolution> bent = SolveIntrinsics(
      board, captures, cv::Size(kWidth, kHeight), truth, SolveOptions{});
  const aos::Result<IntrinsicsSolution> flat =
      SolveIntrinsics(board, captures, cv::Size(kWidth, kHeight), truth,
                      SolveOptions{.board_bend = false});
  ASSERT_TRUE(bent.has_value()) << bent.error();
  ASSERT_TRUE(flat.has_value()) << flat.error();
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(bent->bend.mm[i], bend[i], 0.12) << i;
    EXPECT_EQ(flat->bend.mm[i], 0) << i;
  }
  // The board was only seen one way around, so its stretch can't be found.
  EXPECT_FALSE(bent->bend.stretch_mm.has_value());
  EXPECT_NEAR(
      BendDepthMm(board, bent->bend),
      BendDepthMm(board, BoardBend{.mm = bend, .stretch_mm = std::nullopt}),
      0.05);
  EXPECT_NEAR(bent->reprojection_error, 0.09 * std::sqrt(2), 0.005);
  EXPECT_GT(flat->reprojection_error, bent->reprojection_error);
  const auto off = [&](const IntrinsicsSolution &s) {
    return std::abs(s.lens.camera_matrix.at<double>(0, 0) - 1000);
  };
  EXPECT_LT(off(*bent), 0.5);
  EXPECT_GT(off(*flat), 2 * off(*bent));
  // ReprojectionError uses the solution's bend too, so its error is only the
  // noise.
  const std::vector<CharucoCapture> half(captures.begin(),
                                         captures.begin() + 35);
  const aos::Result<double> error = ReprojectionError(board, half, *bent);
  ASSERT_TRUE(error.has_value());
  EXPECT_NEAR(*error, 0.09 * std::sqrt(2), 0.006);
}

// The board is 0.4 mm too short, and is seen both ways around.  The solve finds
// that and the right lens.  If the board is the right size, the solve finds
// that too.
TEST(IntrinsicsSolverTest, SolvesForTheBoardsStretchSeenBothWays) {
  const calibration::BoardSpecT board = DefaultBoard();
  const CameraLens truth{
      .camera_matrix =
          (cv::Mat_<double>(3, 3) << 1000, 0, 810, 0, 1000, 640, 0, 0, 1),
      .dist_coeffs = (cv::Mat_<double>(4, 1) << -0.12, 0.03, -0.01, 0.001),
      .distortion_model = calibration::DistortionModel::KANNALA_BRANDT};
  for (const double stretch_mm : {-0.4, 0.0}) {
    std::vector<cv::Point3f> corners = ChessboardCorners(board);
    for (cv::Point3f &p : corners) {
      p.y += stretch_mm / 1000 * (p.y / 0.36 - 0.5);
    }
    const aos::Result<IntrinsicsSolution> solution =
        SolveIntrinsics(board, CapturesOf(corners, truth, /*turned=*/true),
                        cv::Size(kWidth, kHeight), truth, SolveOptions{});
    ASSERT_TRUE(solution.has_value()) << solution.error();
    ASSERT_TRUE(solution->bend.stretch_mm.has_value());
    EXPECT_NEAR(*solution->bend.stretch_mm, stretch_mm, 0.05);
    EXPECT_NEAR(solution->lens.camera_matrix.at<double>(0, 0), 1000, 0.5);
    EXPECT_NEAR(solution->lens.camera_matrix.at<double>(1, 1), 1000, 0.5);
  }
}

// With realistic noise, the solve fits as well as OpenCV's
// calibrateCameraCharuco does.
TEST(IntrinsicsSolverTest, MatchesOpenCv) {
  const calibration::BoardSpecT board = DefaultBoard();
  std::vector<CharucoCapture> captures = Captures(board, 30);
  std::mt19937 random(1);
  std::normal_distribution<float> noise(0.0, 0.2);
  std::vector<std::vector<int>> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  for (CharucoCapture &capture : captures) {
    for (cv::Point2f &corner : capture.corners) {
      corner += cv::Point2f(noise(random), noise(random));
    }
    ids.push_back(capture.ids);
    corners.push_back(capture.corners);
  }
  const cv::Mat guess =
      (cv::Mat_<double>(3, 3) << 950, 0, 800, 0, 950, 652, 0, 0, 1);

  cv::Mat opencv_matrix = guess.clone(),
          opencv_dist = cv::Mat::zeros(1, 8, CV_64F);
  std::vector<cv::Mat> rvecs, tvecs;
  const double opencv_error = cv::aruco::calibrateCameraCharuco(
      corners, ids, MakeCharucoBoard(board), cv::Size(kWidth, kHeight),
      opencv_matrix, opencv_dist, rvecs, tvecs,
      cv::CALIB_USE_INTRINSIC_GUESS | cv::CALIB_RATIONAL_MODEL,
      cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 10000,
                       1e-12));

  aos::Result<IntrinsicsSolution> solution = SolveIntrinsics(
      board, captures, cv::Size(kWidth, kHeight),
      CameraLens{.camera_matrix = guess,
                 .dist_coeffs = cv::Mat::zeros(1, 8, CV_64F),
                 .distortion_model = calibration::DistortionModel::OPENCV},
      kFlatRational);
  ASSERT_TRUE(solution.has_value()) << solution.error();
  EXPECT_LE(solution->reprojection_error, opencv_error + 1e-4);
  // Different coefficients of the rational model can give nearly the same
  // distortion, so they aren't compared.  The camera matrix doesn't have that
  // problem.
  EXPECT_LT(cv::norm(solution->lens.camera_matrix - opencv_matrix), 1.0);
  EXPECT_LT(cv::norm(solution->lens.camera_matrix - TrueCameraMatrix()), 2.0);
}

TEST(IntrinsicsSolverTest, FiveCoefficientModel) {
  const calibration::BoardSpecT board = DefaultBoard();
  aos::Result<IntrinsicsSolution> solution = SolveIntrinsics(
      board, Captures(board, 20), cv::Size(kWidth, kHeight),
      CameraLens{.camera_matrix = TrueCameraMatrix(),
                 .dist_coeffs = cv::Mat(),
                 .distortion_model = calibration::DistortionModel::OPENCV},
      SolveOptions{.model = calibration::DistortionModel::OPENCV,
                   .board_bend = false});
  ASSERT_TRUE(solution.has_value()) << solution.error();
  EXPECT_EQ(solution->lens.dist_coeffs.total(), 5u);
}

}  // namespace
}  // namespace frc::vision::testing
