#ifndef FRC_VISION_CALIBRATION_BOARD_POSE_H_
#define FRC_VISION_CALIBRATION_BOARD_POSE_H_

#include <array>
#include <vector>

#include "Eigen/Core"
#include "opencv2/core.hpp"

#include "frc/vision/util/charuco_board.h"
#include "frc/vision/util/to_eigen.h"
#include "frc/vision/util/vision_util_lib.h"

namespace frc::vision {

// Returns the rotation matrix for `rvec`, which is the axis to rotate about
// times the angle in radians.
Eigen::Matrix3d RotationMatrix(const cv::Vec3d &rvec);
// The inverse of RotationMatrix.
cv::Vec3d RotationVector(const Eigen::Matrix3d &rotation);

// These describe where a board is from its pose.  (rvec, tvec) is always the
// board's pose, board to camera.

// Returns the four outer corners of the board, in meters on the board.  They
// start at (0, 0), and go across the board first and then down.
std::array<cv::Point3f, 4> BoardOutline(const calibration::BoardSpecT &board);

// Returns where the middle of the board is relative to the camera, in meters.
cv::Vec3d BoardMiddle(const calibration::BoardSpecT &board,
                      const cv::Vec3d &rvec, const cv::Vec3d &tvec);

// Return the distance to the nearest and the farthest corner of the board's
// outline, in meters.  They are measured along the camera's optical axis.
double NearestDistance(const calibration::BoardSpecT &board,
                       const cv::Vec3d &rvec, const cv::Vec3d &tvec);
double FarthestDistance(const calibration::BoardSpecT &board,
                        const cv::Vec3d &rvec, const cv::Vec3d &tvec);
// The same for `points` on the board, in meters.  This is for when only part of
// the board is in the image.  Without any points, the nearest is infinity and
// the farthest is -infinity.
double NearestDistance(const std::vector<cv::Point3f> &points,
                       const cv::Vec3d &rvec, const cv::Vec3d &tvec);
double FarthestDistance(const std::vector<cv::Point3f> &points,
                        const cv::Vec3d &rvec, const cv::Vec3d &tvec);

// Returns how far to tilt a board from the orientation `from` to match `to`, in
// degrees.  The first angle is how far to push back the side of the board
// that's on the right of the image.  The second is for the side at the bottom.
// Negative angles bring that side closer.
cv::Vec2d TiltBetween(const cv::Vec3d &from, const cv::Vec3d &to);

// Returns how far a board with the orientation `from` is turned in its own
// plane from one with `to`, in degrees.  Any difference in their tilt is taken
// out first.  Positive is clockwise in the image.  This is from -90 to 90,
// because a board that is turned by half a turn counts as the same.
double TurnBetween(const cv::Vec3d &from, const cv::Vec3d &to);

// Returns lines to draw over an image from `lens` to show where the board is,
// as points in pixels.  They curve like the lens's distortion makes them.
//
// The first line is the board's outline.  Its last point has to be joined back
// to its first one.  The other four are the lines a third and two thirds of the
// way across the board and down it, which show how it's tilted.
std::vector<std::vector<cv::Point2f>> ProjectBoardLines(
    const CameraLens &lens, const calibration::BoardSpecT &board,
    const cv::Vec3d &rvec, const cv::Vec3d &tvec);

// Returns the area that two convex quadrilaterals share, divided by the area
// that they cover together.  This is 1 if they are the same, and 0 if they
// don't overlap.
double IntersectionOverUnion(const std::array<cv::Point2f, 4> &a,
                             const std::array<cv::Point2f, 4> &b);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_BOARD_POSE_H_
