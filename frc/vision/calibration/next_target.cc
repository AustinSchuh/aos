#include "frc/vision/calibration/next_target.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

#include "Eigen/Geometry"
#include "opencv2/imgproc.hpp"

#include "frc/orin/distortion.h"
#include "frc/vision/calibration/board_pose.h"

namespace frc::vision {

namespace {

// How big the board's markers have to look, by the width of their cells in
// pixels.  A cell is one of the black or white squares that make up a marker.
// At least kReadableMarkers of the markers in the image have to have cells of
// kReadableCellPx, and none can be smaller than kSmallestCellPx.  NextTarget's
// comment has these numbers too.
//
// The first limit is so that the board is found at all.  Once a few markers are
// read, CornerMatcher finds the rest of the corners from the ones next to them.
// In rendered images of steep boards, with four kinds of markers, this found
// the board 97% of the time in good light and 96% in dim light.  With cells
// of 1.4 to 1.6 pixels, that was 82% and 41%.
//
// The second is so that we don't count on CornerMatcher for most of the board.
// At 1.5 pixels, most of them can still be read in good light.  A higher limit
// keeps the board from tilting as much, and steep poses tell us the most about
// the lens.  In simulated calibrations, 1.5 pixels hardly changed how accurate
// the lens was.  2 pixels made it 1.6 times worse if only things past 1.4 m are
// in focus.
constexpr size_t kReadableMarkers = 6;
constexpr double kReadableCellPx = 2.0;
constexpr double kSmallestCellPx = 1.5;

// How much farther than the nearest distance in focus the board has to be.  The
// best poses are as steep and as near as they are allowed to be, and nobody can
// hold a board exactly there.  So refined poses, which get the closest to the
// limit, need more room.
constexpr double kFocusRoom = 1.02;
constexpr double kRefinedFocusRoom = 1.05;

// Returns whether the board's markers look big enough.  See kReadableMarkers.
//
// `cells` is how many cells the markers are across, with the border.  Only
// markers that are all inside `findable` count.
bool Readable(const CameraLens &lens, const std::vector<BoardMarker> &markers,
              int cells, const cv::Rect2f &findable, const cv::Vec3d &rvec,
              const cv::Vec3d &tvec) {
  size_t readable = 0;
  for (const BoardMarker &marker : markers) {
    const std::vector<cv::Point2f> seen = lens.Project(
        {marker.corners.begin(), marker.corners.end()}, rvec, tvec);
    if (!std::all_of(seen.begin(), seen.end(), [&](const cv::Point2f &p) {
          return findable.contains(p);
        })) {
      continue;
    }
    // Tilting a marker squashes it.  Dividing its area by its longest side
    // gives how wide it is the narrow way.
    double longest = 0;
    for (int i = 0; i < 4; ++i) {
      longest = std::max(longest, cv::norm(seen[(i + 1) % 4] - seen[i]));
    }
    const double cell = cv::contourArea(seen) / longest / cells;
    if (cell < kSmallestCellPx) return false;
    if (cell >= kReadableCellPx) ++readable;
  }
  return readable >= std::min(kReadableMarkers, markers.size());
}

// Returns whether `lens` can be trusted to project all of `points`.
//
// Kannala-Brandt's polynomial is only fit to angles inside the image.  Farther
// out it can turn around, and then a point outside of the camera's view
// projects back into the image.  That happens where its slope isn't positive.
bool Unfolded(const CameraLens &lens, const std::array<cv::Point3f, 4> &points,
              const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  const Eigen::Matrix3d R = RotationMatrix(rvec);
  const apriltag::DistCoeffs distortion = apriltag::GetDistCoeffs(
      lens.distortion_model, lens.dist_coeffs.ptr<double>(),
      lens.dist_coeffs.total());
  for (const cv::Point3f &p : points) {
    const Eigen::Vector3d at =
        R * Eigen::Vector3d(p.x, p.y, p.z) + ToEigen(tvec);
    if (at.z() <= 0) return false;
    const double theta = std::atan2(at.head<2>().norm(), at.z());
    // Check all of the angles from the axis out to the point.
    for (int i = 1; i <= 20; ++i) {
      if (apriltag::KannalaBrandtSlope(distortion, theta * i / 20) <= 0) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace

std::optional<BoardTarget> NextTarget(const LensEstimate &estimate,
                                      const calibration::BoardSpecT &board,
                                      const TargetOptions &options,
                                      std::mt19937 *random) {
  // This is a random search, with no gradients:
  //
  // 1. Pick random poses that are likely to work.  Each has a random pixel for
  //    the middle of the board, a random tilt, and a depth that makes the board
  //    a random size.
  // 2. Discard the ones that can't be captured, and score the rest.  See
  //    `consider` below.
  // 3. Make small random changes to the best pose, and keep each one that
  //    scores higher.
  //
  // Step 3 matters once there are many views.  Then the few poses that still
  // help are steep and as near as the focus allows, and random poses rarely
  // are.
  const cv::Size size = estimate.image_size();
  const CameraLens lens = estimate.lens();
  const LensEstimate::Parameters &p = estimate.parameters();
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  const std::array<cv::Point3f, 4> outline = BoardOutline(board);
  const std::vector<BoardMarker> markers = BoardMarkers(board);
  // The border is one more cell on each side.
  const int cells = BoardDictionary(board)->markerSize + 2;
  const double board_width = board.squares_x * board.square_length;
  const Eigen::Vector3d center(board_width / 2,
                               board.squares_y * board.square_length / 2, 0);
  // Keep the whole board at least this far from the edges of the image, in
  // pixels.
  const double margin = 0.02 * size.width;
  std::uniform_real_distribution<double> unit(0, 1);
  const auto in = [&](double lo, double hi) {
    return lo + (hi - lo) * unit(*random);
  };
  const auto inside = [&](const cv::Point2f &q) {
    return q.x > margin && q.y > margin && q.x < size.width - margin &&
           q.y < size.height - margin;
  };

  // Whether the board's whole outline has to be in the image.  A flat board
  // can't reach the image's corners that way, so callers may allow part of it
  // to be outside.
  const bool whole = options.least_seen >= 1.0;
  // Corners closer to the edge than this aren't detected, because there isn't
  // enough room to refine them.
  constexpr float kEdgePx = 12;
  const cv::Rect2f findable(kEdgePx, kEdgePx, size.width - 2 * kEdgePx,
                            size.height - 2 * kEdgePx);
  // How far outside of the image the outline may go, in pixels.  Beyond this,
  // drawing the outline wouldn't help the user.
  const double past = 0.35 * size.width;
  const cv::Rect2d drawable(-past, -past, size.width + 2 * past,
                            size.height + 2 * past);

  std::optional<BoardTarget> best;
  double best_score = 0;
  // Scores the pose (rvec, tvec), and saves it in `best` if it's the best so
  // far.  Poses that can't be captured are ignored.  `nearest` is the closest
  // that the visible part of the board may be.
  const auto consider = [&](const cv::Vec3d &rvec, const cv::Vec3d &tvec,
                            double nearest) {
    const std::vector<cv::Point2f> drawn = lens.Project(
        std::vector<cv::Point3f>(outline.begin(), outline.end()), rvec, tvec);
    // If the target overlaps the last capture this much, it looks like the
    // board is already there.
    if (options.last.has_value() &&
        IntersectionOverUnion({drawn[0], drawn[1], drawn[2], drawn[3]},
                              *options.last) > options.most_overlap) {
      return;
    }
    // Find the board corners that would be detected.
    std::vector<cv::Point3f> seen = corners;
    std::vector<cv::Point2f> seen_at = lens.Project(corners, rvec, tvec);
    if (whole) {
      if (!std::all_of(drawn.begin(), drawn.end(), inside) ||
          NearestDistance(board, rvec, tvec) < nearest ||
          FarthestDistance(board, rvec, tvec) > options.max_distance) {
        return;
      }
    } else {
      if (!std::all_of(drawn.begin(), drawn.end(),
                       [&](const cv::Point2f &q) {
                         return drawable.contains(cv::Point2d(q));
                       }) ||
          !Unfolded(lens, outline, rvec, tvec)) {
        return;
      }
      // Only keep the corners that are visible.
      size_t kept = 0;
      for (size_t c = 0; c < corners.size(); ++c) {
        if (!findable.contains(seen_at[c])) continue;
        seen[kept] = corners[c];
        seen_at[kept++] = seen_at[c];
      }
      seen.resize(kept);
      seen_at.resize(kept);
      if (kept < options.least_seen * corners.size() ||
          NearestDistance(seen, rvec, tvec) < nearest ||
          FarthestDistance(seen, rvec, tvec) > options.max_distance) {
        return;
      }
    }
    if (!Readable(lens, markers, cells, findable, rvec, tvec)) return;
    const BoardTarget target{
        .rvec = rvec,
        .tvec = tvec,
        .gain = estimate.Gain(seen, rvec, tvec, options.objective),
        .outline = {drawn[0], drawn[1], drawn[2], drawn[3]}};
    // The score is how much the view helps, adjusted by two preferences:
    //
    //   gain * (1 + newness_weight * newness) / (1 + walk_weight * distance)
    //
    // The first spreads the views over the image.  The second avoids sending
    // whoever holds the board back and forth for a small improvement.
    const double score =
        target.gain *
        (1 + (options.newness_weight > 0
                  ? options.newness_weight * estimate.Newness(seen_at)
                  : 0)) /
        (1 + (options.from.has_value()
                  ? options.walk_weight *
                        cv::norm(BoardMiddle(board, rvec, tvec) - *options.from)
                  : 0));
    if (!best.has_value() || score > best_score) {
      best = target;
      best_score = score;
    }
  };
  // Whether the middle of the board would be too close to a pixel to avoid.
  const auto skipped = [&](const cv::Point2d &pixel) {
    return std::any_of(
        options.avoid.begin(), options.avoid.end(), [&](const cv::Point2f &a) {
          return cv::norm(cv::Point2d(a) - pixel) < 0.15 * size.width;
        });
  };
  // The most that the board may be turned away from facing the camera is 60
  // degrees.
  const double facing = std::cos(60.0 * std::numbers::pi / 180);
  for (int i = 0; i < options.candidates; ++i) {
    const double edge = whole ? 0.1 : 0.02;
    // Pick a pixel for the middle of the board, and find the ray through it.
    const cv::Point2d pixel(in(edge, 1 - edge) * size.width,
                            in(edge, 1 - edge) * size.height);
    if (skipped(pixel)) continue;
    const std::optional<Eigen::Vector3d> seen =
        estimate.Ray({pixel.x, pixel.y});
    if (!seen.has_value()) continue;
    const Eigen::Vector3d ray = *seen;
    // Pick the board's rotation.  Turn it toward the camera by a random amount,
    // then tilt it, and then turn it in its own plane.
    //
    // Off to the side, a board that is parallel to the image is seen nearly
    // edge on and looks small.  Turning it toward the camera fixes that.
    const Eigen::Quaterniond toward = Eigen::Quaterniond::Identity().slerp(
        in(0, 1),
        Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), ray));
    const Eigen::Matrix3d R =
        (toward *
         Eigen::AngleAxisd(in(-45, 45) * std::numbers::pi / 180,
                           Eigen::Vector3d::UnitX()) *
         Eigen::AngleAxisd(in(-45, 45) * std::numbers::pi / 180,
                           Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(((options.on_its_side ? 90 : 0) + in(-20, 20)) *
                               std::numbers::pi / 180,
                           Eigen::Vector3d::UnitZ()))
            .toRotationMatrix();
    if ((R * Eigen::Vector3d::UnitZ()).dot(ray) < facing) continue;
    // Returns the board's position when its center is on the ray, at `depth`.
    // Depth is along the camera's axis, because that's what focus depends on.
    // Off the axis, that's less than the distance along the ray.
    const auto at_depth = [&](double depth) -> Eigen::Vector3d {
      return (depth / ray.z()) * ray - R * center;
    };
    const auto pose = [&](const Eigen::Vector3d &t) {
      return std::pair<cv::Vec3d, cv::Vec3d>(RotationVector(R),
                                             cv::Vec3d(t.x(), t.y(), t.z()));
    };
    // Find the range of depths for the center of the board that keeps all of
    // its outline in focus.  `nearer` and `farther` are the outline's depths
    // relative to the center.
    double nearer = 0, farther = 0;
    for (const cv::Point3f &o : outline) {
      const double dz = (R * (Eigen::Vector3d(o.x, o.y, o.z) - center)).z();
      nearer = std::min(nearer, dz);
      farther = std::max(farther, dz);
    }
    const double nearest_depth = kFocusRoom * options.min_distance - nearer;
    const double farthest_depth = options.max_distance / kFocusRoom - farther;
    if (nearest_depth > farthest_depth) {
      continue;
    }
    // Find the depth that makes the board fill a random fraction of the image.
    // That is of the image's width, or of its height if the board is on its
    // side.
    //
    // The lens and the tilt both shrink the board, so start with the depth for
    // a board facing the camera in the middle of the image.  Then measure how
    // big it looks, and correct the depth twice.
    const double fill =
        in(0.3, 0.7) * (options.on_its_side ? size.height : size.width);
    double depth = p[0] * board_width / fill;
    for (int pass = 0; pass < 2; ++pass) {
      const auto [r, t] = pose(at_depth(depth));
      const std::vector<cv::Point2f> drawn = lens.Project(
          std::vector<cv::Point3f>(outline.begin(), outline.end()), r, t);
      // The width of a rectangle with the board's proportions, and the same
      // area as the outline.
      const double width =
          std::sqrt(cv::contourArea(drawn) * board_width / (center.y() * 2));
      if (!(width > 0)) break;
      // The size is inversely proportional to the depth.
      depth *= width / fill;
    }
    // Move the board into focus.
    if (depth < nearest_depth) {
      depth = nearest_depth * in(1.0, 1.25);
    }
    if (depth > farthest_depth) {
      depth = std::max(nearest_depth, farthest_depth * in(0.6, 0.95));
    }
    const auto [rvec, tvec] = pose(at_depth(depth));
    consider(rvec, tvec, options.min_distance);
  }
  if (!best.has_value()) return best;

  // Improve the best pose with small random changes.  Each one turns the board
  // about its middle and shifts it.  The second half of the changes are
  // smaller.
  //
  // The limits here are tighter than for the random poses.  See kFocusRoom.
  const double steepest = std::cos(55.0 * std::numbers::pi / 180);
  std::normal_distribution<double> normal(0, 1);
  for (int i = 0; i < options.refinements; ++i) {
    const double scale = i < options.refinements / 2 ? 1.0 : 0.3;
    // A random vector with this standard deviation in each axis.
    const auto jitter = [&](double sigma) {
      const double x = normal(*random), y = normal(*random),
                   z = normal(*random);
      return scale * sigma * cv::Vec3d(x, y, z);
    };
    // `center` is the middle of the board, and `at` is where that goes.
    Eigen::Matrix3d R = RotationMatrix(best->rvec);
    const Eigen::Matrix3d turn = RotationMatrix(jitter(0.15));
    const Eigen::Vector3d at =
        R * center + ToEigen(best->tvec) + ToEigen(jitter(0.08));
    R = turn * R;
    if (at.z() <= 0 || R.col(2).dot(at.normalized()) < steepest ||
        // The board must stay turned the way that was asked for.
        (std::abs(R(1, 0)) > std::abs(R(0, 0))) != options.on_its_side) {
      continue;
    }
    const cv::Vec3d rvec = RotationVector(R);
    const Eigen::Vector3d t = at - R * center;
    const cv::Vec3d tvec(t.x(), t.y(), t.z());
    if (!Unfolded(lens, outline, rvec, tvec)) continue;
    const cv::Point2f pixel =
        lens.Project({cv::Point3f(center.x(), center.y(), 0)}, rvec, tvec)[0];
    if (!cv::Rect2f(cv::Point2f(0, 0), cv::Size2f(size)).contains(pixel) ||
        skipped(pixel)) {
      continue;
    }
    consider(rvec, tvec, kRefinedFocusRoom * options.min_distance);
  }
  return best;
}

double TargetGain(const LensEstimate &estimate,
                  const calibration::BoardSpecT &board,
                  const BoardTarget &target,
                  LensEstimate::Objective objective) {
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  const std::vector<cv::Point2f> at =
      estimate.lens().Project(corners, target.rvec, target.tvec);
  const cv::Rect2f image(cv::Point2f(0, 0), cv::Size2f(estimate.image_size()));
  std::vector<cv::Point3f> seen;
  for (size_t i = 0; i < corners.size(); ++i) {
    if (image.contains(at[i])) seen.push_back(corners[i]);
  }
  return seen.size() < 4
             ? 0.0
             : estimate.Gain(seen, target.rvec, target.tvec, objective);
}

}  // namespace frc::vision
