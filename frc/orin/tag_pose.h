#ifndef FRC_ORIN_TAG_POSE_H_
#define FRC_ORIN_TAG_POSE_H_

#include <array>
#include <optional>

#include "Eigen/Dense"

#include "frc/vision/util/vision_util_lib.h"

namespace frc::apriltag {

// The pose of a tag relative to the camera.  A point p on the tag is at R * p +
// t from the camera, in meters.
//
// The camera's x axis points right, y points down, and z points forward.  The
// tag's x axis points right and y points down, as seen by someone looking at
// the tag.  Its z axis points into the surface it is mounted on.  The AprilTag
// library uses the same axes.
struct TagPose {
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  // The reprojection error, in pixels.  This is the root mean square distance
  // in the image between the detected corners and where this pose puts them.
  double error_px;
  // The object-space error, in meters^2, which is what the AprilTag library
  // reports.  Each detected corner is on a ray from the camera.  This is the
  // sum of the squared distances between each of the tag's corners and its ray.
  double object_error;
};

struct TagPoseEstimate {
  // The pose with the lowest reprojection error.
  TagPose best;
  // The second pose which fits the corners, if there is one.
  //
  // A flat tag looks nearly the same if it is mirrored about the line of sight,
  // so there are usually two poses which fit.  They are hardest to tell apart
  // when the tag is far away, or nearly square to the line of sight.
  //
  // This is nullopt if both fits converged to the same pose, which happens when
  // the tag is close to square.  It's also nullopt if the second pose isn't in
  // front of the camera and facing it.
  std::optional<TagPose> other;

  // Returns how ambiguous the pose is, from 0 to 1.  This is the ratio of the
  // squared reprojection errors of `best` and `other`.  At 1, both fit equally
  // well.  Returns 0 if there is no other pose.
  double error_ratio() const {
    if (!other.has_value()) return 0.0;
    const double other_squared = other->error_px * other->error_px;
    return other_squared > 0 ? best.error_px * best.error_px / other_squared
                             : 1.0;
  }
};

// Estimates the pose of a tag from its four corners in the image.
//
// `undistorted` has a corner in each column, as (x, y) in undistorted pixels,
// from CameraLens::UndistortPixel().  The corners are in the AprilTag library's
// order, which is (-x, +y), (+x, +y), (+x, -y), (-x, -y) on the tag.
// `tag_size` is the width of the tag across its black border, in meters.
//
// Returns nullopt if the corners can't be from a tag in front of the camera.
// Doesn't allocate, so realtime code can call this.
std::optional<TagPoseEstimate> EstimateTagPose(
    const Eigen::Matrix<double, 2, 4> &undistorted, double tag_size,
    const vision::CameraLens &lens);

}  // namespace frc::apriltag

#endif  // FRC_ORIN_TAG_POSE_H_
