#ifndef FRC_VISION_CALIBRATION_NEXT_TARGET_H_
#define FRC_VISION_CALIBRATION_NEXT_TARGET_H_

#include <array>
#include <limits>
#include <optional>
#include <random>
#include <vector>

#include "opencv2/core.hpp"

#include "frc/vision/calibration/lens_estimate.h"
#include "frc/vision/util/charuco_board.h"

namespace frc::vision {

// A pose of the board to ask the user for.
struct BoardTarget {
  // The pose, board to camera.
  cv::Vec3d rvec, tvec;
  // How much a view here would shrink the lens's uncertainty, from
  // LensEstimate::Gain.
  double gain;
  // The board's outline in the image, in pixels.  It starts at the corner at
  // the board's origin and goes around.
  std::array<cv::Point2f, 4> outline;
};

struct TargetOptions {
  // How many random poses to try.
  int candidates = 200;
  // How many small changes to then try on the best pose.  Each is kept if it
  // scores better.
  int refinements = 0;
  // Which uncertainty the view should shrink.
  LensEstimate::Objective objective = LensEstimate::Objective::kMean;
  // The nearest and farthest distances that are in focus, in meters, from
  // InFocus().  All of the inner corners that are in the image have to be
  // between these, so a tilted board has to be farther away.  By default, there
  // is no limit.
  //
  // This is the distance along the camera's axis, because that is what decides
  // if something is in focus.  Off to the side, it's less than the distance to
  // the camera.
  //
  // Targets stay a few percent farther than min_distance.
  double min_distance = 0.0;
  double max_distance = std::numeric_limits<double>::infinity();
  // The fraction of the board's inner corners that must be visible in the
  // image.  At 1, the board's whole outline must be in the image.
  double least_seen = 1.0;
  // Ask for the board turned by 90 degrees in its own plane.
  bool on_its_side = false;
  // How much to favor parts of the image that no view has been in.  A pose's
  // score is multiplied by 1 + newness_weight * LensEstimate::Newness().
  double newness_weight = 0.0;
  // Pixels to stay away from.  The middle of the board has to be at least 15%
  // of the image's width from all of these.
  std::vector<cv::Point2f> avoid = {};
  // The current position of the middle of the board in the camera's frame, in
  // meters, if it's known.  A pose's score is divided by 1 + walk_weight * the
  // distance to it, in meters.
  std::optional<cv::Vec3d> from = std::nullopt;
  double walk_weight = 0.0;
  // The outline of the last capture, in pixels.  Poses that overlap it by more
  // than `most_overlap`, from IntersectionOverUnion(), are skipped.
  std::optional<std::array<cv::Point2f, 4>> last = std::nullopt;
  double most_overlap = 1.0;
};

// Returns the best pose of `board` to capture next, out of the ones tried.
// Returns nullopt if none of them are within these limits:
//
// - Focus: the board is between min_distance and max_distance.
// - Tilt: the board is turned at most 60 degrees away from facing the camera.
// - Size: the cells of every marker in the image look at least 1.5 pixels wide,
//   and at least 6 markers have cells of 2 pixels.  A cell is one of the black
//   or white squares that make up a marker.  With DefaultBoard(), that means
//   that the board's squares look at least 14 pixels wide, and 19 pixels around
//   those 6 markers.
// - In the image: if least_seen is 1, the whole board is, and it's at least 2%
//   of the image's width from the edges.  Otherwise, at least that fraction of
//   the inner corners are, at least 12 pixels from the edges.  The rest of the
//   board can be outside of the image, by no more than 35% of its width.
// - Turn: the board's long side is closer to across the image than to up and
//   down it, or the other way around with on_its_side.
// - Somewhere else: the board isn't near any of `avoid`, and doesn't overlap
//   `last` by more than most_overlap.
//
// Within those, it aims for the board's long side to fill 30% to 70% of the
// image.
std::optional<BoardTarget> NextTarget(const LensEstimate &estimate,
                                      const calibration::BoardSpecT &board,
                                      const TargetOptions &options,
                                      std::mt19937 *random);

// Returns the gain of `target` with the current `estimate`, from the board
// corners that are inside the image.  Returns 0 if fewer than 4 are.
double TargetGain(const LensEstimate &estimate,
                  const calibration::BoardSpecT &board,
                  const BoardTarget &target, LensEstimate::Objective objective);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_NEXT_TARGET_H_
