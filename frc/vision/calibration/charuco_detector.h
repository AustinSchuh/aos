#ifndef FRC_VISION_CALIBRATION_CHARUCO_DETECTOR_H_
#define FRC_VISION_CALIBRATION_CHARUCO_DETECTOR_H_

#include <optional>
#include <vector>

#include "opencv2/core.hpp"

#include "frc/vision/calibration_generated.h"
#include "frc/vision/util/charuco_board.h"
#include "frc/vision/util/corner_matching.h"
#include "frc/vision/util/vision_util_lib.h"

namespace frc::vision {

// The fewest corners to use a capture with.  By the rule of thumb in
// https://arxiv.org/pdf/1907.04096, a calibration needs 5 constraints for each
// unknown.  Each capture adds 6 unknowns, the board's pose, so it needs 30
// constraints.  Each corner gives 2.
inline constexpr int kMinCharucoCorners = 15;

// The board is too dark where its white is less than this much brighter than
// its black, in gray levels.  Corners found there are about twice as far off.
inline constexpr int kDimRange = 50;

// How a small part of the board is lit.
//   kFair: White is at least kDimRange brighter than black.
//   kDim: There is less contrast than that, because it's dark.
//   kGlare: There is less contrast than that, because a reflection has washed
//           out the black.
enum class LightAround { kFair, kDim, kGlare };

// Returns how the board is lit around `at`, a place in `gray`, which has one
// channel.  This looks up to `square` away from `at` in x and y, which is the
// size of one of the board's squares in the image, in pixels.
LightAround LightAt(const cv::Mat &gray, cv::Point2f at, double square);

struct CharucoDetection {
  struct Pose {
    cv::Vec3d rvec;
    cv::Vec3d tvec;
  };

  // The inner corners that were found.
  CharucoCapture capture;
  // The board's pose, board to camera.  This is empty if there weren't enough
  // corners, or if none fits them.
  std::optional<Pose> pose;
  // Where the dim corners are in the image, in pixels, and how many corners
  // have a glare on them.  See LightAround.  These are only filled in if
  // there is a pose.
  //
  // They cover all of the corners that the pose puts in the image, even ones
  // that weren't found.  Corners within about a square of the image's edge are
  // left out.
  //
  // They are separate because the fixes are different.  More light helps a dim
  // corner.  With a glare, the board has to move.
  std::vector<cv::Point2f> dim;
  int glare = 0;
};

// Finds `board` in `gray`, which has one channel.
//
// Returns the inner corners that it found, or none if it didn't find the board.
// The board's pose is calculated with `lens` if there are at least
// `min_corners` corners.
//
// `matcher` is optional, and has to be made from the same board.  Passing one
// saves making a new one on each call.
CharucoDetection DetectCharuco(const calibration::BoardSpecT &board,
                               const cv::Mat &gray, const CameraLens &lens,
                               int min_corners = kMinCharucoCorners,
                               const CornerMatcher *matcher = nullptr);

// Finds a board in one frame after another.
//
// Once the board is found, this tracks its corners from each frame to the next,
// which is much faster than DetectCharuco.  If it loses the board, it uses
// DetectCharuco to find it again.
class CharucoFollower {
 public:
  explicit CharucoFollower(const calibration::BoardSpecT &board);

  // Finds the board in the next frame.  The arguments and the result are the
  // same as DetectCharuco's.
  CharucoDetection Look(const cv::Mat &gray, const CameraLens &lens,
                        int min_corners = kMinCharucoCorners);
  // Forgets the last frame, so that the next Look() uses DetectCharuco.
  void Forget();
  // Returns true if the last Look() tracked the board from the frame before it,
  // and false if it used DetectCharuco.
  bool followed() const { return followed_; }

 private:
  // Tracks the board from the last frame to `gray`.  Returns nullopt if it's
  // lost.
  std::optional<CharucoDetection> Follow(const cv::Mat &gray,
                                         const CameraLens &lens,
                                         int min_corners) const;
  // Tracks the board like Follow(), starting from a guess that it moved by
  // `moved` in the image, in pixels.  `region` is the part of the image to
  // track the corners in.
  std::optional<CharucoDetection> FollowMoved(const cv::Mat &gray,
                                              const CameraLens &lens,
                                              int min_corners,
                                              const cv::Rect &region,
                                              cv::Point2f moved) const;

  const calibration::BoardSpecT board_;
  const CornerMatcher matcher_;
  // The last frame, and what was found in it.
  cv::Mat before_;
  CharucoDetection last_;
  bool followed_ = false;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_CHARUCO_DETECTOR_H_
