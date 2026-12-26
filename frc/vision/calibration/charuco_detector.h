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

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_CHARUCO_DETECTOR_H_
