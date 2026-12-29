#ifndef FRC_VISION_UTIL_VISION_UTIL_LIB_H_
#define FRC_VISION_UTIL_VISION_UTIL_LIB_H_
#include <optional>
#include <string_view>
#include <vector>

#include "Eigen/Dense"
#include "Eigen/Geometry"
#include "Eigen/SVD"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"

#include "frc/vision/calibration_generated.h"
#include "frc/vision/ceres/types.h"

// Extract the CameraExtrinsics from a CameraCalibration struct
namespace frc::vision {
std::optional<cv::Mat> CameraExtrinsics(
    const frc::vision::calibration::CameraCalibration *camera_calibration);

// Extract the CameraIntrinsics from a CameraCalibration struct
cv::Mat CameraIntrinsics(
    const frc::vision::calibration::CameraCalibration *camera_calibration);

// Extract the CameraDistCoeffs from a CameraCalibration struct
cv::Mat CameraDistCoeffs(
    const frc::vision::calibration::CameraCalibration *camera_calibration);

// A camera's lens, as OpenCV's functions take it: its camera matrix and
// distortion coefficients, which distortion_model says are its pinhole model's,
// or Kannala-Brandt's k1..k4, which its fisheye functions take.  Code that
// undistorts, projects or fits poses goes through this, so it works with either
// model.
//
// Places in an image are from the upper left corner of its first pixel: see
// intrinsics in calibration.fbs.  OpenCV's functions that read an image's
// pixels have that pixel's middle at (0, 0) instead.
struct CameraLens {
  // These are always doubles.  Floats are converted when they're assigned.
  //
  // 3x3.
  cv::Mat_<double> camera_matrix;
  // This can be empty for OpenCV's models, which means no distortion.
  cv::Mat_<double> dist_coeffs;
  calibration::DistortionModel distortion_model =
      calibration::DistortionModel::OPENCV_RATIONAL;

  // Returns the lens from `calibration`.
  static CameraLens FromCalibration(
      const frc::vision::calibration::CameraCalibration *calibration);

  // Where `points` would be without the lens's distortion, as pixels of a
  // pinhole camera with the same camera matrix.
  std::vector<cv::Point2f> Undistort(
      const std::vector<cv::Point2f> &points) const;

  // Where `object` lands in the image at the pose (rvec, tvec).
  std::vector<cv::Point2f> Project(const std::vector<cv::Point3f> &object,
                                   const cv::Vec3d &rvec,
                                   const cv::Vec3d &tvec) const;

  // The pose of `object` seen at `image`, as cv::solvePnP finds it: for
  // Kannala-Brandt, from the undistorted points.  `refine` polishes it with
  // solvePnPRefineLM, keeping it only if it fits better.  Returns false for
  // points which don't say: fewer than 4, or all on a line.
  bool SolvePnP(const std::vector<cv::Point3f> &object,
                const std::vector<cv::Point2f> &image, cv::Vec3d &rvec,
                cv::Vec3d &tvec, int flags = cv::SOLVEPNP_ITERATIVE,
                bool refine = false) const;

  // `image` undistorted, as a pinhole camera with the same camera matrix sees
  // it.
  cv::Mat UndistortImage(const cv::Mat &image) const;

  // Draws the axes at the pose (rvec, tvec) on `image`, `length` long: x red, y
  // green and z blue, as cv::drawFrameAxes does.
  void DrawAxes(const cv::Vec3d &rvec, const cv::Vec3d &tvec, double length,
                cv::Mat *image) const;

  // The rest of these are for one pixel at a time.  They don't allocate, so
  // realtime code can use them.  dist_coeffs can't be empty.

  // Returns where `pixel` would be without the lens's distortion.  Returns
  // nullopt if that can't be found, which can happen far from the middle of the
  // image.
  std::optional<Eigen::Vector2d> UndistortPixel(
      const Eigen::Vector2d &pixel) const;

  // Returns where the undistorted pixel `undistorted` is in the image.  This is
  // the inverse of UndistortPixel().
  Eigen::Vector2d DistortPixel(const Eigen::Vector2d &undistorted) const;

  // Returns the direction from the camera to what is seen at the undistorted
  // pixel `undistorted`, as (x / z, y / z).  This is how far right and down it
  // is for each meter in front of the camera.  A pixel doesn't say how far away
  // something is, so this is all that it can tell us.
  Eigen::Vector2d Direction(const Eigen::Vector2d &undistorted) const;

  // Returns how much the pixel that something is seen at moves, with
  // distortion, when its Direction() changes.  The columns are for x / z and
  // y / z.
  Eigen::Matrix2d PixelSlope(const Eigen::Vector2d &undistorted) const;
};

// Get the camera number from a camera channel name, e.g., return 2 from
// "/camera2".  Returns nullopt if string doesn't start with "/camera" or does
// not have a number
std::optional<uint16_t> CameraNumberFromChannel(std::string camera_channel);

// Return a calibration filename to save to based on the given data
std::string CalibrationFilename(std::string calibration_folder,
                                std::string node_name, int team_number,
                                int camera_number, std::string camera_id,
                                std::string timestamp);

// Utility functions for dealing with ceres::examples::Pose3d structs
class PoseUtils {
 public:
  // Embeds a 3d pose into an affine transformation
  static Eigen::Affine3d Pose3dToAffine3d(
      const ceres::examples::Pose3d &pose3d);
  // Inverse of above function
  static ceres::examples::Pose3d Affine3dToPose3d(const Eigen::Affine3d &H);

  // Computes pose_2 relative to pose_1. This is equivalent to (pose_1^-1 *
  // pose_2)
  static ceres::examples::Pose3d ComputeRelativePose(
      const ceres::examples::Pose3d &pose_1,
      const ceres::examples::Pose3d &pose_2);

  // Computes pose_2 given a pose_1 and pose_2 relative to pose_1. This is
  // equivalent to (pose_1 * pose_2_relative)
  static ceres::examples::Pose3d ComputeOffsetPose(
      const ceres::examples::Pose3d &pose_1,
      const ceres::examples::Pose3d &pose_2_relative);

  // Converts a rotation with roll, pitch, and yaw into a quaternion
  static Eigen::Quaterniond EulerAnglesToQuaternion(const Eigen::Vector3d &rpy);
  // Inverse of above function
  static Eigen::Vector3d QuaternionToEulerAngles(const Eigen::Quaterniond &q);
  // Converts a 3d rotation matrix into a rotation with roll, pitch, and yaw
  static Eigen::Vector3d RotationMatrixToEulerAngles(const Eigen::Matrix3d &R);
};

// Compute the average of a set of quaternions
Eigen::Vector4d QuaternionAverage(std::vector<Eigen::Vector4d> quaternions);

// Compute the average pose given a list of translations (as
// Eigen::Vector3d's) and rotations (as Eigen::Vector4d quaternions)
// Returned as an Eigen::Affine3d pose
// Also, compute the variance of each of these list of vectors
Eigen::Affine3d ComputeAveragePose(
    std::vector<Eigen::Vector3d> &translation_list,
    std::vector<Eigen::Vector4d> &rotation_list,
    Eigen::Vector3d *translation_variance = nullptr,
    Eigen::Vector3d *rotation_variance = nullptr);

// Helper function to compute average pose when supplied with list
// of Eigen::Affine3d's
Eigen::Affine3d ComputeAveragePose(
    std::vector<Eigen::Affine3d> &pose_list,
    Eigen::Vector3d *translation_variance = nullptr,
    Eigen::Vector3d *rotation_variance = nullptr);

}  // namespace frc::vision

#endif  // FRC_VISION_UTIL_VISION_UTIL_LIB_H_
