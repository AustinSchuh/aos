#include "frc/vision/calibration/lens_estimate.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <random>

#include "Eigen/Geometry"
#include "gtest/gtest.h"
#include "opencv2/calib3d.hpp"

namespace frc::vision::testing {
namespace {

const cv::Size kSize(1456, 1088);

CameraLens Pinhole(double f) {
  return CameraLens{.camera_matrix = (cv::Mat_<double>(3, 3) << f, 0, 728, 0, f,
                                      544, 0, 0, 1),
                    .dist_coeffs = cv::Mat::zeros(5, 1, CV_64F),
                    .kannala_brandt = false};
}

// The test robot's camera, near enough: 74 degrees across, a little barrel.
CameraLens Truth() {
  return CameraLens{
      .camera_matrix =
          (cv::Mat_<double>(3, 3) << 957.5, 0, 706.7, 0, 957.4, 520.6, 0, 0, 1),
      .dist_coeffs = (cv::Mat_<double>(4, 1) << 0.508, 0.048, -0.168, 0.208),
      .kannala_brandt = true};
}

// The board at `pixel`, `distance` away, turned about the camera's x and y.
std::pair<cv::Vec3d, cv::Vec3d> PoseAt(const CameraLens &lens,
                                       const BoardSpec &board,
                                       cv::Point2d pixel, double distance,
                                       double ax, double ay) {
  const std::vector<cv::Point2f> undistorted =
      lens.Undistort({cv::Point2f(pixel)});
  const cv::Mat &k = lens.camera_matrix;
  const Eigen::Vector3d ray =
      Eigen::Vector3d(
          (undistorted[0].x - k.at<double>(0, 2)) / k.at<double>(0, 0),
          (undistorted[0].y - k.at<double>(1, 2)) / k.at<double>(1, 1), 1)
          .normalized();
  const Eigen::Matrix3d R = (Eigen::AngleAxisd(ax, Eigen::Vector3d::UnitX()) *
                             Eigen::AngleAxisd(ay, Eigen::Vector3d::UnitY()))
                                .toRotationMatrix();
  const Eigen::Vector3d centre(board.squares_x * board.square_length / 2,
                               board.squares_y * board.square_length / 2, 0);
  const Eigen::Vector3d t = distance * ray - R * centre;
  const Eigen::AngleAxisd aa(R);
  const Eigen::Vector3d r = aa.angle() * aa.axis();
  return {cv::Vec3d(r.x(), r.y(), r.z()), cv::Vec3d(t.x(), t.y(), t.z())};
}

// The corners `lens` sees at the pose, with noise; only those in the image.
struct Seen {
  std::vector<cv::Point3f> object;
  std::vector<cv::Point2f> image;
};
Seen See(const CameraLens &lens, const BoardSpec &board,
         const std::pair<cv::Vec3d, cv::Vec3d> &pose, std::mt19937 *random) {
  const std::vector<cv::Point3f> corners = BoardCorners(board);
  const std::vector<cv::Point2f> projected =
      lens.Project(corners, pose.first, pose.second);
  std::normal_distribution<float> noise(0, 0.25);
  Seen seen;
  for (size_t i = 0; i < corners.size(); ++i) {
    const cv::Point2f p = projected[i];
    if (p.x < 5 || p.y < 5 || p.x > kSize.width - 5 || p.y > kSize.height - 5)
      continue;
    seen.object.push_back(corners[i]);
    seen.image.push_back(p + cv::Point2f(noise(*random), noise(*random)));
  }
  return seen;
}

// How far the true rays through a grid land from where `lens` puts them.
double MeanError(const CameraLens &lens) {
  const CameraLens truth = Truth();
  double total = 0;
  int n = 0;
  for (int y = 0; y < 18; ++y) {
    for (int x = 0; x < 24; ++x) {
      const cv::Point2f pixel((x + 0.5f) * kSize.width / 24,
                              (y + 0.5f) * kSize.height / 18);
      const cv::Point2f u = truth.Undistort({pixel})[0];
      const cv::Mat &k = truth.camera_matrix;
      const cv::Point3f ray((u.x - k.at<double>(0, 2)) / k.at<double>(0, 0),
                            (u.y - k.at<double>(1, 2)) / k.at<double>(1, 1), 1);
      const cv::Point2f p = lens.Project({ray}, cv::Vec3d(), cv::Vec3d())[0];
      total += cv::norm(p - pixel);
      ++n;
    }
  }
  return total / n;
}

TEST(LensEstimateTest, APinholeIsTansSeriesNotZero) {
  const LensEstimate::Parameters p = KannalaBrandtFit(Pinhole(1000), kSize);
  EXPECT_NEAR(p[0], 1000, 1e-9);
  EXPECT_NEAR(p[2], 728, 1e-9);
  // As a fisheye, it lands where the pinhole does.
  const CameraLens fisheye{
      .camera_matrix = Pinhole(1000).camera_matrix,
      .dist_coeffs = (cv::Mat_<double>(4, 1) << p[4], p[5], p[6], p[7]),
      .kannala_brandt = true};
  const std::vector<cv::Point3f> points = {{0.7, 0.5, 1}, {-0.3, 0.2, 1}};
  const std::vector<cv::Point2f> a = Pinhole(1000).Project(points, {}, {});
  const std::vector<cv::Point2f> b = fisheye.Project(points, {}, {});
  for (size_t i = 0; i < a.size(); ++i) {
    EXPECT_LT(cv::norm(a[i] - b[i]), 0.05) << i;
  }
  EXPECT_NEAR(p[4], 1.0 / 3, 0.02);
}

TEST(LensEstimateTest, FromAGuessItFindsTheLensAndHowWellItKnowsIt) {
  const BoardSpec board;
  std::mt19937 random(7);
  std::uniform_real_distribution<double> u(0, 1);
  // 60 degrees across: what calibration_server guesses with no calibration.
  LensEstimate estimate(Pinhole(kSize.width * 0.87), kSize);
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
    // More views, never less known.
    EXPECT_LE(estimate.MeanUncertainty(), last * 1.0001) << i;
    last = estimate.MeanUncertainty();
  }
  EXPECT_GT(estimate.views(), 20);
  EXPECT_NEAR(estimate.parameters()[0], 957.5, 957.5 * 0.005);
  EXPECT_NEAR(estimate.parameters()[1], 957.4, 957.4 * 0.005);
  // The prediction is the error to expect: the same size, give or take.
  const double error = MeanError(estimate.lens());
  EXPECT_LT(error, 0.5);
  EXPECT_LT(error, 3 * estimate.MeanUncertainty());
  EXPECT_GT(error, estimate.MeanUncertainty() / 6);
}

TEST(LensEstimateTest, AViewWhereNoneHaveBeenIsWorthMore) {
  const BoardSpec board;
  std::mt19937 random(3);
  LensEstimate estimate(Pinhole(kSize.width * 0.87), kSize);
  // Tilted every way, but always in the middle.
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
  const std::vector<cv::Point3f> corners = BoardCorners(board);
  EXPECT_GT(estimate.Gain(corners, corner.first, corner.second),
            2 * estimate.Gain(corners, middle.first, middle.second));

  // And the corners of the image are where it's least sure.
  const std::vector<double> map = estimate.UncertaintyMap();
  const int gx = estimate.options().grid_x, gy = estimate.options().grid_y;
  EXPECT_GT(map[0], 3 * map[(gy / 2) * gx + gx / 2]);

  // So that's where it asks for the board.
  std::mt19937 targets(1);
  const std::optional<BoardTarget> target =
      NextTarget(estimate, board, {}, 200, &targets);
  ASSERT_TRUE(target.has_value());
  cv::Point2f centre(0, 0);
  for (const cv::Point2f &p : target->outline) centre += p * 0.25f;
  EXPECT_GT(cv::norm(centre - cv::Point2f(728, 544)), 0.15 * kSize.width);
  // Reaching into one of the image's corners.
  double to_corner = std::numeric_limits<double>::infinity();
  for (const cv::Point2f &p : target->outline) {
    for (const cv::Point2f corner :
         {cv::Point2f(0, 0), cv::Point2f(kSize.width, 0),
          cv::Point2f(0, kSize.height),
          cv::Point2f(kSize.width, kSize.height)}) {
      to_corner = std::min(to_corner, cv::norm(p - corner));
    }
  }
  EXPECT_LT(to_corner, 0.15 * kSize.width);
  for (const cv::Point2f &p : target->outline) {
    EXPECT_GT(p.x, 0);
    EXPECT_GT(p.y, 0);
    EXPECT_LT(p.x, kSize.width);
    EXPECT_LT(p.y, kSize.height);
  }

  // Not near a target skipped.
  std::mt19937 again(1);
  const std::optional<BoardTarget> other =
      NextTarget(estimate, board, {centre}, 200, &again);
  ASSERT_TRUE(other.has_value());
  cv::Point2f other_centre(0, 0);
  for (const cv::Point2f &p : other->outline) other_centre += p * 0.25f;
  EXPECT_GT(cv::norm(other_centre - centre), 0.15 * kSize.width);

  // Where it's worst is worse than across the image, and a view in the
  // corner does more there still.
  EXPECT_GT(estimate.WorstUncertainty(), 1.5 * estimate.MeanUncertainty());
  EXPECT_GT(estimate.Gain(corners, corner.first, corner.second,
                          LensEstimate::Objective::kWorst),
            2 * estimate.Gain(corners, middle.first, middle.second,
                              LensEstimate::Objective::kWorst));
  // Aiming at the worst picks, from the same poses, one which does the most
  // there.
  std::mt19937 mean_random(2), worst_random(2);
  const std::optional<BoardTarget> for_mean =
      NextTarget(estimate, board, {}, 200, &mean_random);
  const std::optional<BoardTarget> for_worst =
      NextTarget(estimate, board, {}, 200, &worst_random, 0.0,
                 std::numeric_limits<double>::infinity(),
                 LensEstimate::Objective::kWorst);
  ASSERT_TRUE(for_mean.has_value());
  ASSERT_TRUE(for_worst.has_value());
  EXPECT_GE(for_worst->gain,
            estimate.Gain(corners, for_mean->rvec, for_mean->tvec,
                          LensEstimate::Objective::kWorst));
}

TEST(LensEstimateTest, UndoingAViewUndoesItsPull) {
  const BoardSpec board;
  std::mt19937 random(5);
  LensEstimate estimate(Pinhole(kSize.width * 0.87), kSize);
  for (const cv::Point2d pixel :
       {cv::Point2d(400, 300), cv::Point2d(1000, 300), cv::Point2d(400, 800),
        cv::Point2d(1000, 800), cv::Point2d(728, 544)}) {
    const Seen seen = See(
        Truth(), board, PoseAt(Truth(), board, pixel, 1.0, 0.4, -0.3), &random);
    ASSERT_TRUE(estimate.Add(seen.object, seen.image));
  }
  const LensEstimate::Parameters before = estimate.parameters();
  const double uncertainty = estimate.MeanUncertainty();
  const Seen extra =
      See(Truth(), board, PoseAt(Truth(), board, {300, 700}, 0.8, -0.5, 0.4),
          &random);
  ASSERT_TRUE(estimate.Add(extra.object, extra.image));
  EXPECT_LT(estimate.MeanUncertainty(), uncertainty);
  estimate.RemoveLast();
  EXPECT_EQ(estimate.views(), 5);
  EXPECT_NEAR(estimate.MeanUncertainty(), uncertainty, uncertainty * 1e-3);
  for (int i = 0; i < 8; ++i) {
    EXPECT_NEAR(estimate.parameters()[i], before[i],
                1e-4 * (1 + std::abs(before[i])))
        << i;
  }
}

// An AR0234 behind a 3.3 mm f/1.1 lens, focused at infinity: in focus from
// f^2 / (N c) + f, c being the blur allowed.
TEST(LensEstimateTest, HyperfocalDistance) {
  EXPECT_NEAR(*HyperfocalDistance(3.3, 1.1, 3.0, 1.0), 3.3033, 1e-4);
  EXPECT_NEAR(*HyperfocalDistance(3.3, 1.1, 3.0, 2.0), 1.6533, 1e-4);
  EXPECT_FALSE(HyperfocalDistance(0.0, 1.1, 3.0, 2.0).has_value());
  EXPECT_FALSE(HyperfocalDistance(3.3, 1.1, 3.0, 0.0).has_value());
}

// Focused at infinity, sharp from H; focused at H, from H / 2; focused
// nearer, out to a far limit too.
TEST(LensEstimateTest, InFocusDependsOnWhereItsFocused) {
  const FocusRange infinity = *InFocus(3.3, 1.1, 3.0, 2.0, 0.0);
  EXPECT_NEAR(infinity.near_m, 1.6533, 1e-4);
  EXPECT_TRUE(std::isinf(infinity.far_m));
  const FocusRange hyperfocal = *InFocus(3.3, 1.1, 3.0, 2.0, 1.6533);
  EXPECT_NEAR(hyperfocal.near_m, 0.8267, 1e-3);
  EXPECT_TRUE(std::isinf(hyperfocal.far_m));
  const FocusRange near = *InFocus(3.3, 1.1, 3.0, 2.0, 1.0);
  EXPECT_NEAR(near.near_m, 1.6533 / 2.6533, 1e-3);
  EXPECT_NEAR(near.far_m, 1.6533 / 0.6533, 1e-3);
}

TEST(LensEstimateTest, TargetsStayInFocus) {
  const BoardSpec board;
  LensEstimate estimate(Pinhole(1100), kSize);
  std::mt19937 random(2);
  for (const double min_distance : {0.0, 1.65, 2.5}) {
    for (int i = 0; i < 10; ++i) {
      const std::optional<BoardTarget> target =
          NextTarget(estimate, board, {}, 50, &random, min_distance);
      ASSERT_TRUE(target.has_value()) << min_distance;
      EXPECT_GE(NearestDistance(board, target->rvec, target->tvec),
                min_distance);
    }
  }
  // And no farther than the far limit, focused near.
  for (int i = 0; i < 10; ++i) {
    const std::optional<BoardTarget> target =
        NextTarget(estimate, board, {}, 50, &random, 0.6, 1.2);
    ASSERT_TRUE(target.has_value());
    EXPECT_GE(NearestDistance(board, target->rvec, target->tvec), 0.6);
    EXPECT_LE(FarthestDistance(board, target->rvec, target->tvec), 1.2);
  }
}

// With only some of the board seen, how near and far those points are, not
// the whole board: tilted away at the top, its bottom row is nearest.
TEST(LensEstimateTest, DistancesOfThePointsSeen) {
  const BoardSpec board;
  const auto [rvec, tvec] =
      PoseAt(Pinhole(1000), board, {728, 544}, 1.0, 0.5, 0.0);
  const std::vector<cv::Point3f> corners = BoardCorners(board);
  // The half of the board's corners whose y is smallest.
  std::vector<cv::Point3f> top;
  for (const cv::Point3f &c : corners) {
    if (c.y < board.squares_y * board.square_length / 2) top.push_back(c);
  }
  const double board_near = NearestDistance(board, rvec, tvec);
  const double board_far = FarthestDistance(board, rvec, tvec);
  const double near = NearestDistance(top, rvec, tvec);
  const double far = FarthestDistance(top, rvec, tvec);
  EXPECT_LT(board_near, board_far);
  // One half is the near half or the far one: either way, it spans less.
  EXPECT_GE(near, board_near);
  EXPECT_LE(far, board_far);
  EXPECT_TRUE(near > board_near + 0.05 || far < board_far - 0.05);
  EXPECT_TRUE(std::isinf(NearestDistance(std::vector<cv::Point3f>{}, rvec, tvec)));
}

// A pinhole's field of view is 2 atan(w / 2f); an equidistant fisheye's, with
// the same focal length, is w / f radians: wider.
TEST(LensEstimateTest, FieldOfViewCountsTheDistortion) {
  const cv::Size size(1920, 1200);
  const auto pinhole =
      LensEstimate(CameraLens{.camera_matrix = (cv::Mat_<double>(3, 3) << 1100,
                                                0, 960, 0, 1100, 600, 0, 0, 1),
                              .dist_coeffs = cv::Mat::zeros(5, 1, CV_64F),
                              .kannala_brandt = false},
                   size)
          .FieldOfViewDeg();
  EXPECT_NEAR(pinhole.horizontal_deg, 82.22, 0.05);
  const auto fisheye =
      LensEstimate(CameraLens{.camera_matrix = (cv::Mat_<double>(3, 3) << 1100,
                                                0, 960, 0, 1100, 600, 0, 0, 1),
                              .dist_coeffs = cv::Mat::zeros(4, 1, CV_64F),
                              .kannala_brandt = true},
                   size)
          .FieldOfViewDeg();
  EXPECT_NEAR(fisheye.horizontal_deg, 2 * 960.0 / 1100 * 180 / M_PI, 0.05);
  EXPECT_NEAR(fisheye.diagonal_deg,
              2 * std::hypot(960.0, 600.0) / 1100 * 180 / M_PI, 0.05);
}

TEST(LensEstimateTest, OverlapOfOutlines) {
  const std::array<cv::Point2f, 4> a = {cv::Point2f(0, 0), cv::Point2f(10, 0),
                                        cv::Point2f(10, 10),
                                        cv::Point2f(0, 10)};
  const std::array<cv::Point2f, 4> b = {cv::Point2f(5, 0), cv::Point2f(15, 0),
                                        cv::Point2f(15, 10),
                                        cv::Point2f(5, 10)};
  const std::array<cv::Point2f, 4> far = {
      cv::Point2f(50, 50), cv::Point2f(60, 50), cv::Point2f(60, 60),
      cv::Point2f(50, 60)};
  EXPECT_NEAR(IntersectionOverUnion(a, a), 1.0, 1e-6);
  EXPECT_NEAR(IntersectionOverUnion(a, b), 50.0 / 150.0, 1e-6);
  EXPECT_NEAR(IntersectionOverUnion(a, far), 0.0, 1e-6);
}

// The kayeton's camera: an AR0234 at 1920x1200 behind the 3.3 mm ACOF10118,
// whose published angles fit Kannala-Brandt k1 -0.1038, k2 0.0050.
CameraLens Acof10118() {
  return CameraLens{
      .camera_matrix =
          (cv::Mat_<double>(3, 3) << 1104, 0, 960, 0, 1104, 600, 0, 0, 1),
      .dist_coeffs = (cv::Mat_<double>(4, 1) << -0.1038, 0.0050, 0, 0),
      .kannala_brandt = true};
}

// The pixels across one of the board's squares in `outline`, at its
// narrowest.
double SquarePx(const BoardSpec &board, const BoardTarget &target) {
  const auto &o = target.outline;
  return std::min({cv::norm(o[1] - o[0]) / board.squares_x,
                   cv::norm(o[2] - o[3]) / board.squares_x,
                   cv::norm(o[3] - o[0]) / board.squares_y,
                   cv::norm(o[2] - o[1]) / board.squares_y});
}

TEST(LensEstimateTest, CornerTargetsAreAsNearAsFocusAllows) {
  const BoardSpec board;
  const cv::Size size(1920, 1200);
  LensEstimate estimate(Acof10118(), size);
  const double min_distance = 0.83;
  std::mt19937 random(4);
  std::vector<double> depth, square;
  // Nothing to aim at but the corners: candidates near these are skipped.
  std::vector<cv::Point2f> middle;
  for (float x = 480; x <= 1440; x += 240) middle.emplace_back(x, 600);
  for (float y = 360; y <= 840; y += 240) middle.emplace_back(960, y);
  for (int i = 0; i < 200 && depth.size() < 30; ++i) {
    const std::optional<BoardTarget> target =
        NextTarget(estimate, board, middle, 20, &random, min_distance);
    if (!target.has_value()) continue;
    cv::Point2f centre(0, 0);
    for (const cv::Point2f &p : target->outline) centre += p * 0.25f;
    // Only those in the image's corners.
    if (std::abs(centre.x - 960) < 500 || std::abs(centre.y - 600) < 250) {
      continue;
    }
    depth.push_back(NearestDistance(board, target->rvec, target->tvec));
    square.push_back(SquarePx(board, *target));
  }
  ASSERT_GE(depth.size(), 10u);
  std::sort(depth.begin(), depth.end());
  std::sort(square.begin(), square.end());
  const double median_depth = depth[depth.size() / 2];
  const double median_square = square[square.size() / 2];
  std::cout << depth.size() << " corner targets: nearest corner "
            << median_depth << " m deep, squares " << median_square
            << " px (medians)\n";
  EXPECT_LT(median_depth, 1.3 * min_distance);
  EXPECT_GT(median_square, 18);
}

}  // namespace
}  // namespace frc::vision::testing
