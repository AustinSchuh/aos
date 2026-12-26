#include "frc/vision/calibration/lens_estimate.h"

#include <algorithm>
#include <cmath>
#include <random>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "frc/vision/calibration/simulated_views.h"
#include "frc/vision/calibration/split_check.h"

namespace frc::vision::testing {
namespace {

// Returns the root mean square of `values`.
double RootMeanSquare(const std::vector<double> &values) {
  double sum = 0;
  for (const double v : values) sum += v * v;
  return std::sqrt(sum / values.size());
}

// About how much our board bends, which is 0.3 mm.
BoardBend RealBend() {
  return BoardBend{.mm = {1.2, 0.3, -0.5}, .stretch_mm = 0.2};
}

TEST(LensEstimateTest, FromAGuessItFindsTheLens) {
  const calibration::BoardSpecT board = DefaultBoard();
  std::mt19937 random(7);
  std::uniform_real_distribution<double> u(0, 1);
  // calibration_server always starts from this guess.  It's 66 degrees across.
  LensEstimate estimate(DefaultBoard(), Fisheye(kSize.width * 0.87), kSize);
  const double guessed = estimate.MeanUncertainty();
  EXPECT_GT(guessed, 50);
  double last = guessed;
  for (int i = 0; i < 30; ++i) {
    const auto pose = PoseAt(Truth(), board,
                             {(0.15 + 0.7 * u(random)) * kSize.width,
                              (0.15 + 0.7 * u(random)) * kSize.height},
                             0.7 + u(random), (u(random) - 0.5) * 1.2,
                             (u(random) - 0.5) * 1.2);
    const Seen seen = See(Truth(), board, pose, &random);
    if (seen.object.size() < 15) continue;
    ASSERT_TRUE(estimate.Add(seen.object, seen.image));
    // Adding a view should never increase the uncertainty.
    EXPECT_LE(estimate.MeanUncertainty(), last * 1.0001) << i;
    last = estimate.MeanUncertainty();
  }
  EXPECT_GT(estimate.views(), 20);
  EXPECT_NEAR(estimate.parameters()[0], 957.5, 957.5 * 0.005);
  EXPECT_NEAR(estimate.parameters()[1], 957.4, 957.4 * 0.005);
  EXPECT_LT(
      RootMeanSquare(LensDifference(Truth(), estimate.lens(), kSize, 24, 18)),
      0.5);
}

// The uncertainty should be how far off the lens really is, with a board that
// bends like a real one.  One calibration can be lucky or unlucky, so compare
// them over a lot of calibrations.  Each one has new random poses, and new
// noise on the corners.
//
// This covers our addition to the paper too.  With an estimate that assumes a
// flat board, the real error after 20 views is about twice the uncertainty.
TEST(LensEstimateTest, TheUncertaintyIsTheRealError) {
  const calibration::BoardSpecT board = DefaultBoard();
  const CameraLens guess = Fisheye(kSize.width * 0.87);
  constexpr int kCalibrations = 200;
  std::mt19937 random(11);
  std::uniform_real_distribution<double> u(0, 1);
  for (const int count : {5, 20}) {
    // These are over every calibration, and every cell of the grid.
    std::vector<double> predicted, real;
    for (int i = 0; i < kCalibrations; ++i) {
      std::vector<std::pair<std::vector<cv::Point3f>, std::vector<cv::Point2f>>>
          views;
      while (static_cast<int>(views.size()) < count) {
        const cv::Point2d middle((0.1 + 0.8 * u(random)) * kSize.width,
                                 (0.1 + 0.8 * u(random)) * kSize.height);
        const double distance = 0.7 + u(random);
        const double ax = 1.4 * (u(random) - 0.5);
        const double ay = 1.4 * (u(random) - 0.5);
        const Seen seen = See(Truth(), board,
                              PoseAt(Truth(), board, middle, distance, ax, ay),
                              &random, RealBend());
        if (seen.object.size() < 15) continue;
        views.emplace_back(seen.object, seen.image);
      }
      LensEstimate estimate(DefaultBoard(), guess, kSize);
      estimate.Reset(views, guess);
      ASSERT_EQ(estimate.views(), count);
      const std::vector<double> map = estimate.UncertaintyMap();
      predicted.insert(predicted.end(), map.begin(), map.end());
      const std::vector<double> off =
          LensDifference(Truth(), estimate.lens(), kSize,
                         estimate.options().grid_x, estimate.options().grid_y);
      real.insert(real.end(), off.begin(), off.end());
    }
    EXPECT_NEAR(RootMeanSquare(real) / RootMeanSquare(predicted), 1, 0.15)
        << count << " views";
  }
}

// It should find how the board bends and stretches, and not only allow for it.
TEST(LensEstimateTest, FindsTheBoardsBend) {
  const calibration::BoardSpecT board = DefaultBoard();
  std::mt19937 random(4);
  std::uniform_real_distribution<double> u(0, 1);
  LensEstimate estimate(board, Fisheye(kSize.width * 0.87), kSize);
  EXPECT_EQ(BendDepthMm(board, estimate.bend()), 0);
  while (estimate.views() < 100) {
    const auto pose = PoseAt(Truth(), board,
                             {(0.2 + 0.6 * u(random)) * kSize.width,
                              (0.2 + 0.6 * u(random)) * kSize.height},
                             0.7 + 0.5 * u(random), 1.4 * (u(random) - 0.5),
                             1.4 * (u(random) - 0.5));
    const Seen seen = See(Truth(), board, pose, &random, RealBend());
    if (seen.object.size() < 15) continue;
    ASSERT_TRUE(estimate.Add(seen.object, seen.image));
  }
  // Compare where each corner of the board is, in millimeters.
  for (const cv::Point3f &corner : ChessboardCorners(board)) {
    const Eigen::Vector3d point = ToEigen(corner);
    const Eigen::Vector3d off =
        Bent(board, estimate.bend(), point) - Bent(board, RealBend(), point);
    EXPECT_LT(1000 * off.norm(), 0.1) << corner;
  }
}

// Projecting what the lens sees at a pixel should give the pixel back.
TEST(LensEstimateTest, RaysGoBackToTheirPixels) {
  const LensEstimate estimate(DefaultBoard(), Truth(), kSize);
  for (const Eigen::Vector2d &pixel :
       {Eigen::Vector2d(0, 0), Eigen::Vector2d(kSize.width, 0),
        Eigen::Vector2d(0, kSize.height),
        Eigen::Vector2d(kSize.width, kSize.height), Eigen::Vector2d(700, 520),
        Eigen::Vector2d(300, 900)}) {
    const std::optional<Eigen::Vector3d> ray = estimate.Ray(pixel);
    ASSERT_TRUE(ray.has_value()) << pixel.transpose();
    EXPECT_NEAR(ray->norm(), 1, 1e-12);
    const cv::Point2f back =
        Truth().Project({cv::Point3f(ray->x(), ray->y(), ray->z())}, {}, {})[0];
    EXPECT_NEAR(back.x, pixel.x(), 1e-2);
    EXPECT_NEAR(back.y, pixel.y(), 1e-2);
  }
}

// This lens folds over, so it doesn't see anything in the image's corners.
// That should make them very uncertain.
TEST(LensEstimateTest, IsUnsureWhereTheLensSeesNothing) {
  CameraLens folds = Truth();
  folds.dist_coeffs = (cv::Mat_<double>(4, 1) << -0.6, 0, 0, 0);
  const LensEstimate estimate(DefaultBoard(), folds, kSize);
  EXPECT_FALSE(estimate.Ray({0, 0}).has_value());
  EXPECT_TRUE(estimate.Ray({700, 520}).has_value());
  const std::vector<double> map = estimate.UncertaintyMap();
  const int gx = estimate.options().grid_x, gy = estimate.options().grid_y;
  EXPECT_TRUE(std::isfinite(map[0]));
  EXPECT_GT(map[0], 10 * map[(gy / 2) * gx + gx / 2]);
}

TEST(LensEstimateTest, AViewWhereNoneHaveBeenIsWorthMore) {
  const calibration::BoardSpecT board = DefaultBoard();
  std::mt19937 random(3);
  LensEstimate estimate(DefaultBoard(), Fisheye(kSize.width * 0.87), kSize);
  // Tilt the board every way, but always keep it in the middle of the image.
  for (double ax : {-0.5, 0.0, 0.5}) {
    for (double ay : {-0.5, 0.0, 0.5}) {
      const Seen seen =
          See(Truth(), board, PoseAt(Truth(), board, {728, 544}, 1.0, ax, ay),
              &random);
      ASSERT_TRUE(estimate.Add(seen.object, seen.image));
    }
  }
  const auto middle = PoseAt(Truth(), board, {728, 544}, 1.0, 0.3, 0.2);
  const auto corner = PoseAt(Truth(), board, {250, 200}, 1.0, 0.3, 0.2);
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  EXPECT_GT(estimate.Gain(corners, corner.first, corner.second),
            2 * estimate.Gain(corners, middle.first, middle.second));

  // The corners of the image should be the least certain.
  const std::vector<double> map = estimate.UncertaintyMap();
  const int gx = estimate.options().grid_x, gy = estimate.options().grid_y;
  EXPECT_GT(map[0], 3 * map[(gy / 2) * gx + gx / 2]);

  // The worst part should be well above the average.  A view in the corner
  // should shrink it more than a view in the middle does.
  EXPECT_GT(estimate.WorstUncertainty(), 1.5 * estimate.MeanUncertainty());
  EXPECT_GT(estimate.Gain(corners, corner.first, corner.second,
                          LensEstimate::Objective::kWorst),
            2 * estimate.Gain(corners, middle.first, middle.second,
                              LensEstimate::Objective::kWorst));
}

// Averaging over fewer of the worst cells should favor views in the image's
// corners more, compared to views in the middle of an edge.
TEST(LensEstimateTest, AimingAtTheWorstIsAimingAtTheCorners) {
  const calibration::BoardSpecT board = DefaultBoard();
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  const auto corner = PoseAt(Truth(), board, {250, 200}, 1.0, 0.3, 0.2);
  const auto edge = PoseAt(Truth(), board, {728, 200}, 1.0, 0.3, 0.2);
  const auto ratio = [&](double share) {
    LensEstimate estimate(DefaultBoard(), Fisheye(kSize.width * 0.87), kSize,
                          {.worst_share = share});
    std::mt19937 random(3);
    for (double ax : {-0.5, 0.0, 0.5}) {
      for (double ay : {-0.5, 0.0, 0.5}) {
        const Seen seen =
            See(Truth(), board, PoseAt(Truth(), board, {728, 544}, 1.0, ax, ay),
                &random);
        EXPECT_TRUE(estimate.Add(seen.object, seen.image));
      }
    }
    return estimate.Gain(corners, corner.first, corner.second,
                         LensEstimate::Objective::kWorst) /
           estimate.Gain(corners, edge.first, edge.second,
                         LensEstimate::Objective::kWorst);
  };
  EXPECT_GT(ratio(LensEstimate::Options{}.worst_share), ratio(0.1));
}

TEST(LensEstimateTest, AViewWhereTheBoardsBeenIsLessNew) {
  const calibration::BoardSpecT board = DefaultBoard();
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  LensEstimate one(DefaultBoard(), Acof10118(), cv::Size(1920, 1200));
  const auto left = PoseAt(Acof10118(), board, {400, 600}, 1.2, 0.3, 0.2);
  const auto right = PoseAt(Acof10118(), board, {1500, 600}, 1.2, 0.3, 0.2);
  const std::vector<cv::Point2f> at_left =
      Acof10118().Project(corners, left.first, left.second);
  EXPECT_DOUBLE_EQ(one.Newness(at_left), 1.0);
  ASSERT_TRUE(one.Add(corners, at_left));
  EXPECT_DOUBLE_EQ(one.Newness(at_left), 0.5);
  EXPECT_DOUBLE_EQ(
      one.Newness(Acof10118().Project(corners, right.first, right.second)),
      1.0);
}

TEST(LensEstimateTest, UndoingAViewUndoesItsPull) {
  const calibration::BoardSpecT board = DefaultBoard();
  std::mt19937 random(5);
  LensEstimate estimate(DefaultBoard(), Fisheye(kSize.width * 0.87), kSize);
  std::vector<std::pair<std::vector<cv::Point3f>, std::vector<cv::Point2f>>>
      views;
  for (const cv::Point2d pixel :
       {cv::Point2d(400, 300), cv::Point2d(1000, 300), cv::Point2d(400, 800),
        cv::Point2d(1000, 800), cv::Point2d(728, 544)}) {
    const Seen seen = See(
        Truth(), board, PoseAt(Truth(), board, pixel, 1.0, 0.4, -0.3), &random);
    ASSERT_TRUE(estimate.Add(seen.object, seen.image));
    views.emplace_back(seen.object, seen.image);
  }
  const LensEstimate::Parameters before = estimate.parameters();
  const double uncertainty = estimate.MeanUncertainty();
  const Seen extra =
      See(Truth(), board, PoseAt(Truth(), board, {300, 700}, 0.8, -0.5, 0.4),
          &random);
  ASSERT_TRUE(estimate.Add(extra.object, extra.image));
  EXPECT_LT(estimate.MeanUncertainty(), uncertainty);
  // Undo it like calibration_server does, starting from the current lens.
  estimate.Reset(views, estimate.lens());
  EXPECT_EQ(estimate.views(), 5);
  EXPECT_NEAR(estimate.MeanUncertainty(), uncertainty, uncertainty * 1e-3);
  for (int i = 0; i < 8; ++i) {
    EXPECT_NEAR(estimate.parameters()[i], before[i],
                1e-4 * (1 + std::abs(before[i])))
        << i;
  }
}

// Without any distortion coefficients, the field of view is the size of the
// image divided by the focal length, in radians.
TEST(LensEstimateTest, FieldOfView) {
  const cv::Size size(1920, 1200);
  const auto fisheye =
      LensEstimate(DefaultBoard(),
                   CameraLens{.camera_matrix = (cv::Mat_<double>(3, 3) << 1100,
                                                0, 960, 0, 1100, 600, 0, 0, 1),
                              .dist_coeffs = cv::Mat::zeros(4, 1, CV_64F),
                              .distortion_model =
                                  calibration::DistortionModel::KANNALA_BRANDT},
                   size)
          .FieldOfViewDeg();
  EXPECT_NEAR(fisheye.horizontal_deg, 2 * 960.0 / 1100 * 180 / M_PI, 0.05);
  EXPECT_NEAR(fisheye.diagonal_deg,
              2 * std::hypot(960.0, 600.0) / 1100 * 180 / M_PI, 0.05);
}

}  // namespace
}  // namespace frc::vision::testing
