#include "frc/vision/calibration/next_target.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <random>
#include <tuple>
#include <utility>
#include <vector>

#include "absl/log/absl_log.h"
#include "gtest/gtest.h"
#include "opencv2/calib3d.hpp"

#include "frc/vision/calibration/board_pose.h"
#include "frc/vision/calibration/intrinsics_solver.h"
#include "frc/vision/calibration/simulated_views.h"
#include "frc/vision/calibration/split_check.h"
#include "frc/vision/util/to_eigen.h"

namespace frc::vision::testing {
namespace {

// Returns how big a square of the board looks in `target`, in pixels, along its
// shorter side.
double SquarePx(const calibration::BoardSpecT &board,
                const BoardTarget &target) {
  const auto &o = target.outline;
  return std::min({cv::norm(o[1] - o[0]) / board.squares_x,
                   cv::norm(o[2] - o[3]) / board.squares_x,
                   cv::norm(o[3] - o[0]) / board.squares_y,
                   cv::norm(o[2] - o[1]) / board.squares_y});
}

// If the board has only been in the middle of the image, the target should
// reach into one of the image's corners.
TEST(NextTargetTest, AsksForTheBoardWhereItsLeastSure) {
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
  // The poses tried are random, so look at a lot of targets.
  cv::Point2f center;
  std::vector<double> to_corners;
  for (int seed = 0; seed < 25; ++seed) {
    std::mt19937 targets(seed);
    const std::optional<BoardTarget> target =
        NextTarget(estimate, board, {}, &targets);
    ASSERT_TRUE(target.has_value());
    // How far the outline is from the image's nearest corner.
    double to_corner = std::numeric_limits<double>::infinity();
    center = cv::Point2f(0, 0);
    for (const cv::Point2f &p : target->outline) {
      center += p * 0.25f;
      EXPECT_GT(p.x, 0);
      EXPECT_GT(p.y, 0);
      EXPECT_LT(p.x, kSize.width);
      EXPECT_LT(p.y, kSize.height);
      for (const cv::Point2f corner :
           {cv::Point2f(0, 0), cv::Point2f(kSize.width, 0),
            cv::Point2f(0, kSize.height),
            cv::Point2f(kSize.width, kSize.height)}) {
        to_corner = std::min(to_corner, cv::norm(p - corner));
      }
    }
    to_corners.push_back(to_corner);
  }
  std::sort(to_corners.begin(), to_corners.end());
  EXPECT_LT(to_corners[to_corners.size() / 2], 0.15 * kSize.width);

  // The target should stay away from a pixel in `avoid`.
  std::mt19937 again(24);
  const std::optional<BoardTarget> other =
      NextTarget(estimate, board, {.avoid = {center}}, &again);
  ASSERT_TRUE(other.has_value());
  cv::Point2f other_center(0, 0);
  for (const cv::Point2f &p : other->outline) other_center += p * 0.25f;
  EXPECT_GT(cv::norm(other_center - center), 0.15 * kSize.width);

  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  // From the same random poses, kWorst should pick one that shrinks the worst
  // uncertainty at least as much as kMean's pick does.
  std::mt19937 mean_random(2), worst_random(2);
  const std::optional<BoardTarget> for_mean =
      NextTarget(estimate, board, {}, &mean_random);
  const std::optional<BoardTarget> for_worst =
      NextTarget(estimate, board,
                 {.objective = LensEstimate::Objective::kWorst}, &worst_random);
  ASSERT_TRUE(for_mean.has_value());
  ASSERT_TRUE(for_worst.has_value());
  EXPECT_GE(for_worst->gain,
            estimate.Gain(corners, for_mean->rvec, for_mean->tvec,
                          LensEstimate::Objective::kWorst));
}

TEST(NextTargetTest, TargetsStayInFocus) {
  const calibration::BoardSpecT board = DefaultBoard();
  LensEstimate estimate(DefaultBoard(), Fisheye(1100), kSize);
  std::mt19937 random(2);
  for (const double min_distance : {0.0, 1.65, 2.0}) {
    for (int i = 0; i < 10; ++i) {
      const std::optional<BoardTarget> target =
          NextTarget(estimate, board, {.min_distance = min_distance}, &random);
      ASSERT_TRUE(target.has_value()) << min_distance;
      EXPECT_GE(NearestDistance(board, target->rvec, target->tvec),
                min_distance);
    }
  }
  // Targets should also stay within the far limit.
  for (int i = 0; i < 10; ++i) {
    const std::optional<BoardTarget> target = NextTarget(
        estimate, board,
        {.candidates = 50, .min_distance = 0.6, .max_distance = 1.2}, &random);
    ASSERT_TRUE(target.has_value());
    EXPECT_GE(NearestDistance(board, target->rvec, target->tvec), 0.6);
    EXPECT_LE(FarthestDistance(board, target->rvec, target->tvec), 1.2);
  }
}

// How far away a board can be depends on how big its markers' cells are.  These
// boards only differ in how many cells there are across each marker.  If the
// board has to be too far away to read, there isn't a target.
TEST(NextTargetTest, TargetsCanBeRead) {
  const cv::Size size(1920, 1200);
  for (const double least_seen : {0.6, 1.0}) {
    // `cells` is how many there are across a marker, with its border.  They
    // look 2 pixels wide at `farthest` meters.
    for (const auto &[dictionary, cells, farthest] :
         {std::tuple(calibration::ArucoDictionary::DICT_4X4_100, 6, 2.76),
          std::tuple(calibration::ArucoDictionary::DICT_5X5_100, 7, 2.37),
          std::tuple(calibration::ArucoDictionary::DICT_7X7_100, 9, 1.84)}) {
      SCOPED_TRACE(::testing::Message()
                   << calibration::EnumNameArucoDictionary(dictionary)
                   << ", least_seen " << least_seen);
      calibration::BoardSpecT board = DefaultBoard();
      board.dictionary = dictionary;
      // The board has only faced the camera, so steep poses are worth the most.
      // Those have small markers at the far side of the board.
      LensEstimate estimate(board, Acof10118(), size);
      const std::vector<cv::Point3f> corners = ChessboardCorners(board);
      for (int i = 0; i < 9; ++i) {
        const auto [rvec, tvec] =
            PoseAt(Acof10118(), board,
                   {500.0 + 460 * (i % 3), 400.0 + 200 * (i / 3)}, 1.5, 0, 0);
        ASSERT_TRUE(
            estimate.Add(corners, Acof10118().Project(corners, rvec, tvec)));
      }
      std::mt19937 random(5);
      for (int i = 0; i < 5; ++i) {
        const std::optional<BoardTarget> target =
            NextTarget(estimate, board,
                       {.candidates = 100,
                        .refinements = 500,
                        .min_distance = 0.65 * farthest,
                        .least_seen = least_seen},
                       &random);
        ASSERT_TRUE(target.has_value());
        double smallest = std::numeric_limits<double>::infinity();
        for (const BoardMarker &marker : BoardMarkers(board)) {
          const std::vector<cv::Point2f> seen = Acof10118().Project(
              {marker.corners.begin(), marker.corners.end()}, target->rvec,
              target->tvec);
          bool inside = true;
          double longest = 0;
          for (int k = 0; k < 4; ++k) {
            inside &= cv::Rect2f(12, 12, 1896, 1176).contains(seen[k]);
            longest = std::max(longest, cv::norm(seen[(k + 1) % 4] - seen[k]));
          }
          if (!inside) continue;
          smallest =
              std::min(smallest, cv::contourArea(seen) / longest / cells);
        }
        EXPECT_GE(smallest, 1.5);
      }
      EXPECT_FALSE(NextTarget(estimate, board,
                              {.candidates = 3000,
                               .min_distance = farthest,
                               .least_seen = least_seen},
                              &random)
                       .has_value());
    }
  }
}

TEST(NextTargetTest, CornerTargetsAreAsNearAsFocusAllows) {
  const calibration::BoardSpecT board = DefaultBoard();
  const cv::Size size(1920, 1200);
  LensEstimate estimate(DefaultBoard(), Acof10118(), size);
  const double min_distance = 0.83;
  std::mt19937 random(4);
  std::vector<double> depth, square;
  // Avoid the middle of the image, so that the targets are in its corners.
  std::vector<cv::Point2f> middle;
  for (float x = 480; x <= 1440; x += 240) middle.emplace_back(x, 600);
  for (float y = 360; y <= 840; y += 240) middle.emplace_back(960, y);
  for (int i = 0; i < 200 && depth.size() < 30; ++i) {
    const std::optional<BoardTarget> target = NextTarget(
        estimate, board,
        {.candidates = 20, .min_distance = min_distance, .avoid = middle},
        &random);
    if (!target.has_value()) continue;
    cv::Point2f center(0, 0);
    for (const cv::Point2f &p : target->outline) center += p * 0.25f;
    // Only look at the targets in the image's corners.
    if (std::abs(center.x - 960) < 500 || std::abs(center.y - 600) < 250) {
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
  ABSL_LOG(INFO) << depth.size() << " corner targets: nearest corner "
                 << median_depth << " m deep, squares " << median_square
                 << " px (medians)";
  EXPECT_LT(median_depth, 1.3 * min_distance);
  EXPECT_GT(median_square, 18);
}

// With newness_weight set, the targets should cover the whole image.  No part
// of it should be asked for too often.
TEST(NextTargetTest, TargetsSpreadOverTheImage) {
  const calibration::BoardSpecT board = DefaultBoard();
  const cv::Size size(1920, 1200);
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  LensEstimate estimate(DefaultBoard(), Acof10118(), size);
  std::mt19937 random(1);
  // How many views were in each of the image's 6 by 4 cells.
  std::array<int, 24> views{};
  for (int i = 0; i < 40; ++i) {
    const std::optional<BoardTarget> target = NextTarget(
        estimate, board,
        {.candidates = 100, .min_distance = 0.83, .newness_weight = 3.0},
        &random);
    ASSERT_TRUE(target.has_value());
    const std::vector<cv::Point2f> image =
        Acof10118().Project(corners, target->rvec, target->tvec);
    ASSERT_TRUE(estimate.Add(corners, image));
    std::array<bool, 24> in{};
    for (const cv::Point2f &p : image) {
      in[std::clamp<int>(p.y / 300, 0, 3) * 6 +
         std::clamp<int>(p.x / 320, 0, 5)] = true;
    }
    for (int k = 0; k < 24; ++k) views[k] += in[k];
  }
  for (int k = 0; k < 24; ++k) {
    EXPECT_GE(views[k], 2) << k;
    EXPECT_LE(views[k], 20) << k;
  }
}

// A flat board that's all in view can't fill the image's corners.  When it may
// hang off the edge, it reaches them.  The corners' uncertainty should then end
// up lower, without most of the targets being centered in the corners.
TEST(NextTargetTest, HangingOffTheEdgeReachesTheCorners) {
  const calibration::BoardSpecT board = DefaultBoard();
  const cv::Size size(1920, 1200);
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  std::array<double, 2> uncertainty;
  std::array<int, 2> centered{};
  for (const bool hanging : {false, true}) {
    LensEstimate estimate(DefaultBoard(), Acof10118(), size);
    std::mt19937 random(1);
    for (int i = 0; i < 50; ++i) {
      const std::optional<BoardTarget> target =
          NextTarget(estimate, board,
                     {.candidates = 100,
                      .min_distance = 0.83,
                      .least_seen = hanging ? 0.6 : 1.0,
                      .newness_weight = 3.0},
                     &random);
      ASSERT_TRUE(target.has_value());
      std::vector<cv::Point3f> seen;
      std::vector<cv::Point2f> image;
      const std::vector<cv::Point2f> all =
          Acof10118().Project(corners, target->rvec, target->tvec);
      for (size_t c = 0; c < all.size(); ++c) {
        if (!cv::Rect2f(12, 12, 1896, 1176).contains(all[c])) continue;
        seen.push_back(corners[c]);
        image.push_back(all[c]);
      }
      EXPECT_GE(seen.size(), 0.6 * corners.size());
      // The squares should be big enough to read.
      if (hanging) {
        std::vector<double> squares;
        for (size_t a = 0; a < seen.size(); ++a) {
          double least = std::numeric_limits<double>::infinity();
          for (size_t b = 0; b < seen.size(); ++b) {
            if (a != b) least = std::min(least, cv::norm(image[a] - image[b]));
          }
          squares.push_back(least);
        }
        std::sort(squares.begin(), squares.end());
        EXPECT_GT(squares[squares.size() / 2], 15);
      }
      EXPECT_GE(NearestDistance(seen, target->rvec, target->tvec), 0.83);
      cv::Point2f center(0, 0);
      for (const cv::Point2f &p : target->outline) center += p * 0.25f;
      centered[hanging] +=
          std::abs(center.x - 960) > 500 && std::abs(center.y - 600) > 250;
      ASSERT_TRUE(estimate.Add(seen, image));
    }
    const std::vector<double> map = estimate.UncertaintyMap();
    uncertainty[hanging] =
        (map[0] + map[23] + map[17 * 24] + map[17 * 24 + 23]) / 4;
  }
  EXPECT_LT(uncertainty[true], 0.75 * uncertainty[false]);
  // Only about a quarter of the image counts as its corners here.
  EXPECT_LT(centered[true], 25);
}

// With on_its_side, the board's long side should be up and down in the image,
// and all of the board should be in view.
TEST(NextTargetTest, TargetsOnTheirSide) {
  const calibration::BoardSpecT board = DefaultBoard();
  const cv::Size size(1920, 1200);
  const LensEstimate estimate(DefaultBoard(), Acof10118(), size);
  std::mt19937 random(1);
  for (int i = 0; i < 20; ++i) {
    for (const bool on_its_side : {false, true}) {
      const std::optional<BoardTarget> target =
          NextTarget(estimate, board,
                     {.candidates = 100,
                      .min_distance = 0.83,
                      .on_its_side = on_its_side,
                      .newness_weight = 3.0},
                     &random);
      ASSERT_TRUE(target.has_value()) << on_its_side;
      const std::array<cv::Point2f, 4> &o = target->outline;
      // This goes from the middle of the board's left edge to the middle of its
      // right edge.
      const cv::Point2f along = (o[1] + o[2] - o[0] - o[3]) / 2;
      EXPECT_EQ(std::abs(along.y) > std::abs(along.x), on_its_side);
      for (const cv::Point2f &q : o) {
        EXPECT_TRUE(cv::Rect2f(0, 0, 1920, 1200).contains(q));
      }
    }
  }
}

// Once the lens is nearly known, few poses still help, and random ones rarely
// are among them.  Refined poses should have a higher gain, and still be
// possible to capture.
TEST(NextTargetTest, RefinedTargetsAreWorthMore) {
  const calibration::BoardSpecT board{
      .squares_x = 14,
      .squares_y = 9,
      .square_length = 0.04,
      .marker_length = 0.03,
      .dictionary = calibration::ArucoDictionary::DICT_5X5_100};
  const cv::Size size(1920, 1200);
  LensEstimate estimate(DefaultBoard(), Acof10118(), size);
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  constexpr double kNear = 0.83;
  std::mt19937 random(3);
  const auto next = [&](int refinements, bool on_its_side) {
    return NextTarget(estimate, board,
                      {.candidates = 100,
                       .refinements = refinements,
                       .objective = LensEstimate::Objective::kWorst,
                       .min_distance = kNear,
                       .least_seen = 0.6,
                       .on_its_side = on_its_side},
                      &random);
  };
  const cv::Rect2f image(cv::Point2f(0, 0), cv::Size2f(size));
  for (int i = 0; i < 40; ++i) {
    const std::optional<BoardTarget> target = next(0, i % 3 == 2);
    ASSERT_TRUE(target.has_value());
    const std::vector<cv::Point2f> at =
        estimate.lens().Project(corners, target->rvec, target->tvec);
    std::vector<cv::Point3f> object;
    std::vector<cv::Point2f> seen;
    for (size_t c = 0; c < corners.size(); ++c) {
      if (!image.contains(at[c])) continue;
      object.push_back(corners[c]);
      seen.push_back(at[c]);
    }
    ASSERT_TRUE(estimate.Add(object, seen));
  }
  double plain = 0, refined = 0;
  for (int i = 0; i < 6; ++i) {
    const bool on_its_side = i % 2;
    plain += next(0, on_its_side)->gain;
    const std::optional<BoardTarget> target = next(400, on_its_side);
    ASSERT_TRUE(target.has_value());
    refined += target->gain;
    cv::Matx33d R;
    cv::Rodrigues(target->rvec, R);
    EXPECT_EQ(std::abs(R(1, 0)) > std::abs(R(0, 0)), on_its_side);
    // Enough of the board should be in the image, and in focus.
    const std::vector<cv::Point2f> at =
        estimate.lens().Project(corners, target->rvec, target->tvec);
    std::vector<cv::Point3f> seen;
    for (size_t c = 0; c < corners.size(); ++c) {
      if (image.contains(at[c])) seen.push_back(corners[c]);
    }
    EXPECT_GE(seen.size(), 0.6 * corners.size());
    EXPECT_GE(NearestDistance(seen, target->rvec, target->tvec), kNear);
  }
  EXPECT_GT(refined, 1.2 * plain);
}

// With walk_weight set, targets should be closer to where the board is.  They
// should still have most of the gain.
TEST(NextTargetTest, TargetsMindTheWalk) {
  const calibration::BoardSpecT board{
      .squares_x = 14,
      .squares_y = 9,
      .square_length = 0.04,
      .marker_length = 0.03,
      .dictionary = calibration::ArucoDictionary::DICT_5X5_100};
  LensEstimate estimate(DefaultBoard(), Acof10118(), cv::Size(1920, 1200));
  const cv::Vec3d left(-1.0, 0.0, 1.1), right(1.0, 0.0, 1.1);
  const auto [rvec, tvec] =
      PoseAt(Acof10118(), board, {500, 900}, 0.9, 0.3, 0.2);
  const cv::Vec3d middle = BoardMiddle(board, rvec, tvec);
  EXPECT_NEAR(cv::norm(middle), 0.9, 1e-6);
  std::mt19937 random(4);
  double walked = 0, minding = 0, gain = 0, gain_minding = 0;
  for (int i = 0; i < 20; ++i) {
    const cv::Vec3d from = i % 2 ? left : right;
    for (const bool mind : {false, true}) {
      const std::optional<BoardTarget> target =
          NextTarget(estimate, board,
                     {.min_distance = 0.83,
                      .least_seen = 0.6,
                      .from = from,
                      .walk_weight = mind ? 1.0 : 0.0},
                     &random);
      ASSERT_TRUE(target.has_value());
      (mind ? minding : walked) +=
          cv::norm(BoardMiddle(board, target->rvec, target->tvec) - from);
      (mind ? gain_minding : gain) += target->gain;
    }
  }
  EXPECT_LT(minding, 0.8 * walked);
  EXPECT_GT(gain_minding, 0.8 * gain);
}

// A large walk_weight keeps targets close to the last capture.  They still
// shouldn't overlap it by more than most_overlap.
TEST(NextTargetTest, TheNextTargetIsNotTheLastCapture) {
  const calibration::BoardSpecT board{
      .squares_x = 14,
      .squares_y = 9,
      .square_length = 0.04,
      .marker_length = 0.03,
      .dictionary = calibration::ArucoDictionary::DICT_5X5_100};
  LensEstimate estimate(DefaultBoard(), Acof10118(), cv::Size(1920, 1200));
  std::mt19937 random(5);
  std::optional<cv::Vec3d> from;
  std::optional<std::array<cv::Point2f, 4>> last;
  for (int i = 0; i < 20; ++i) {
    const std::optional<BoardTarget> target =
        NextTarget(estimate, board,
                   {.refinements = 200,
                    .min_distance = 0.83,
                    .least_seen = 0.6,
                    .on_its_side = i % 3 == 0,
                    .from = from,
                    .walk_weight = 4.0,
                    .last = last,
                    .most_overlap = 0.5},
                   &random);
    ASSERT_TRUE(target.has_value());
    if (last.has_value()) {
      EXPECT_LE(IntersectionOverUnion(*last, target->outline), 0.5) << i;
    }
    from = BoardMiddle(board, target->rvec, target->tvec);
    last = target->outline;
  }
}

// Calibrates a simulated camera with 24 captures, the last 8 with the board on
// its side.  That's the order calibration_server asks for them in.  Returns how
// far off the solved lens is from the true one, in pixels RMS over the image.
//
// If `follow` is set, each capture is of the next target, like in
// calibration_server.  Otherwise it's of a random pose that's in focus.
double CalibrationError(bool follow, int seed) {
  const calibration::BoardSpecT board = DefaultBoard();
  const cv::Size size(1920, 1200);
  const CameraLens truth = Acof10118();
  // About how much our board bends.
  const BoardBend bend{.mm = {1.2, 0.3, -0.5}, .stretch_mm = 0.2};
  constexpr double kNear = 0.83;
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  std::mt19937 random(seed);
  std::normal_distribution<double> normal(0, 1);
  std::uniform_real_distribution<double> unit(0, 1);
  LensEstimate estimate(board, Fisheye(size.width * 0.87), size);
  std::vector<CharucoCapture> captures;
  std::optional<cv::Vec3d> from;
  std::optional<std::array<cv::Point2f, 4>> last;
  for (int tries = 0; captures.size() < 24 && tries < 1000; ++tries) {
    cv::Vec3d rvec, tvec;
    if (follow) {
      const std::optional<BoardTarget> target =
          NextTarget(estimate, board,
                     {.candidates = 300,
                      .refinements = 800,
                      .min_distance = 1.08 * kNear,
                      .least_seen = 0.6,
                      .on_its_side = captures.size() >= 16,
                      .newness_weight = 3.0,
                      .from = from,
                      .walk_weight = 1.0,
                      .last = last,
                      .most_overlap = 0.5},
                     &random);
      if (!target.has_value()) {
        last.reset();
        continue;
      }
      rvec = target->rvec;
      tvec = target->tvec;
    } else {
      std::tie(rvec, tvec) = PoseAt(
          truth, board, {unit(random) * size.width, unit(random) * size.height},
          kNear + unit(random), 1.4 * (unit(random) - 0.5),
          1.4 * (unit(random) - 0.5));
      if (captures.size() >= 16) {
        rvec = RotationVector(
            RotationMatrix(rvec) *
            RotationMatrix(cv::Vec3d(0, 0, std::numbers::pi / 2)));
      }
    }
    // Nobody holds the board exactly on the target.  They're off by a few
    // centimeters and a few degrees.
    rvec = RotationVector(
        RotationMatrix(
            0.05 * cv::Vec3d(normal(random), normal(random), normal(random))) *
        RotationMatrix(rvec));
    tvec += 0.02 * cv::Vec3d(normal(random), normal(random), normal(random));

    std::vector<cv::Point3f> bent;
    for (const cv::Point3f &corner : corners) {
      const Eigen::Vector3d p = Bent(board, bend, ToEigen(corner));
      bent.emplace_back(p.x(), p.y(), p.z());
    }
    const std::vector<cv::Point2f> at = truth.Project(bent, rvec, tvec);
    CharucoCapture capture;
    std::vector<cv::Point3f> object;
    for (size_t i = 0; i < at.size(); ++i) {
      if (!cv::Rect2f(12, 12, 1896, 1176).contains(at[i])) continue;
      capture.ids.push_back(i);
      // CornerMatcher finds corners about this well.
      capture.corners.push_back(
          at[i] + cv::Point2f(0.06 * normal(random), 0.06 * normal(random)));
      object.push_back(corners[i]);
    }
    if (object.size() < 15 || NearestDistance(object, rvec, tvec) < kNear ||
        !estimate.Add(object, capture.corners)) {
      continue;
    }
    from = BoardMiddle(board, rvec, tvec);
    const std::array<cv::Point3f, 4> outline = BoardOutline(board);
    const std::vector<cv::Point2f> drawn = truth.Project(
        std::vector<cv::Point3f>(outline.begin(), outline.end()), rvec, tvec);
    last = {drawn[0], drawn[1], drawn[2], drawn[3]};
    captures.push_back(std::move(capture));
  }
  EXPECT_EQ(captures.size(), 24u);
  const aos::Result<IntrinsicsSolution> solution = SolveIntrinsics(
      board, captures, size, estimate.lens(), SolveOptions{.log = false});
  EXPECT_TRUE(solution.has_value());
  if (!solution.has_value()) return std::numeric_limits<double>::infinity();
  double sum = 0;
  const std::vector<double> off =
      LensDifference(truth, solution->lens, size, 24, 16);
  for (const double d : off) sum += d * d;
  return std::sqrt(sum / off.size());
}

// Doing what the targets say should give a good calibration, starting from only
// a rough guess at the lens.
TEST(NextTargetTest, FollowingTheTargetsGivesAGoodCalibration) {
  std::vector<double> followed, random;
  for (int seed = 0; seed < 5; ++seed) {
    followed.push_back(CalibrationError(/*follow=*/true, seed));
    random.push_back(CalibrationError(/*follow=*/false, seed));
  }
  std::sort(followed.begin(), followed.end());
  std::sort(random.begin(), random.end());
  EXPECT_LT(followed.back(), 0.35);
  // Random poses should be worse, or the targets aren't doing anything.
  EXPECT_LT(followed[2], 0.6 * random[2]);
}

}  // namespace
}  // namespace frc::vision::testing
