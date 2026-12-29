#include "frc/vision/util/vision_util_lib.h"

#include <algorithm>
#include <numeric>

#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/str_format.h"

#include "aos/util/math.h"
#include "frc/control_loops/quaternion_utils.h"
#include "frc/orin/distortion.h"

namespace frc::vision {

std::optional<cv::Mat> CameraExtrinsics(
    const frc::vision::calibration::CameraCalibration *camera_calibration) {
  ABSL_CHECK(!camera_calibration->has_turret_extrinsics())
      << "Turret not currently supported";

  if (!camera_calibration->has_fixed_extrinsics()) {
    return std::nullopt;
  }
  ABSL_CHECK(camera_calibration->fixed_extrinsics()->has_data());
  cv::Mat result(4, 4, CV_32F,
                 const_cast<void *>(static_cast<const void *>(
                     camera_calibration->fixed_extrinsics()->data()->data())));
  result.convertTo(result, CV_64F);
  ABSL_CHECK_EQ(result.total(),
                camera_calibration->fixed_extrinsics()->data()->size());

  return result;
}

cv::Mat CameraIntrinsics(
    const frc::vision::calibration::CameraCalibration *camera_calibration) {
  cv::Mat result(3, 3, CV_32F,
                 const_cast<void *>(static_cast<const void *>(
                     camera_calibration->intrinsics()->data())));
  ABSL_CHECK_EQ(result.total(), camera_calibration->intrinsics()->size());

  return result;
}

cv::Mat CameraDistCoeffs(
    const frc::vision::calibration::CameraCalibration *camera_calibration) {
  const cv::Mat result(camera_calibration->dist_coeffs()->size(), 1, CV_32F,
                       const_cast<void *>(static_cast<const void *>(
                           camera_calibration->dist_coeffs()->data())));
  ABSL_CHECK_EQ(result.total(), camera_calibration->dist_coeffs()->size());
  return result;
}

CameraLens CameraLens::FromCalibration(
    const frc::vision::calibration::CameraCalibration *camera_calibration) {
  CameraLens lens;
  // These point into the calibration.  They're floats, so assigning them makes
  // a copy.
  lens.camera_matrix = CameraIntrinsics(camera_calibration);
  lens.dist_coeffs = CameraDistCoeffs(camera_calibration);
  lens.distortion_model = camera_calibration->distortion_model();
  return lens;
}

namespace {

// Whether `points` are all on one line, or in one place.
bool OnALine(const std::vector<cv::Point3f> &points) {
  cv::Point3f along(0, 0, 0);
  for (const cv::Point3f &p : points) {
    if (cv::norm(p - points[0]) > cv::norm(along)) along = p - points[0];
  }
  const double length = cv::norm(along);
  return std::all_of(points.begin(), points.end(), [&](const cv::Point3f &p) {
    // The distance from the line, times its length.
    return cv::norm((p - points[0]).cross(along)) <= 1e-5 * length * length;
  });
}

// A pinhole camera's view: where it has the points, and its distortion.
struct PinholeView {
  std::vector<cv::Point2f> points;
  cv::Mat dist_coeffs;
};

// `points` in `lens`'s image as OpenCV's functions which know only its own
// models can take them, with the same camera matrix.
PinholeView AsPinhole(const CameraLens &lens,
                      const std::vector<cv::Point2f> &points) {
  switch (lens.distortion_model) {
    case calibration::DistortionModel::KANNALA_BRANDT:
      return {.points = lens.Undistort(points), .dist_coeffs = cv::Mat()};
    case calibration::DistortionModel::OPENCV:
    case calibration::DistortionModel::OPENCV_RATIONAL:
      return {.points = points, .dist_coeffs = lens.dist_coeffs};
  }
  ABSL_LOG(FATAL) << "Unknown distortion model "
                  << static_cast<int>(lens.distortion_model);
}

}  // namespace

std::vector<cv::Point2f> CameraLens::Undistort(
    const std::vector<cv::Point2f> &points) const {
  std::vector<cv::Point2f> undistorted;
  if (points.empty()) {
    return undistorted;
  }
  switch (distortion_model) {
    case calibration::DistortionModel::KANNALA_BRANDT:
      cv::fisheye::undistortPoints(points, undistorted, camera_matrix,
                                   dist_coeffs, cv::noArray(), camera_matrix);
      return undistorted;
    case calibration::DistortionModel::OPENCV:
    case calibration::DistortionModel::OPENCV_RATIONAL:
      cv::undistortPoints(points, undistorted, camera_matrix, dist_coeffs,
                          cv::noArray(), camera_matrix);
      return undistorted;
  }
  ABSL_LOG(FATAL) << "Unknown distortion model "
                  << static_cast<int>(distortion_model);
}

std::vector<cv::Point2f> CameraLens::Project(
    const std::vector<cv::Point3f> &object, const cv::Vec3d &rvec,
    const cv::Vec3d &tvec) const {
  std::vector<cv::Point2f> projected;
  if (object.empty()) {
    return projected;
  }
  switch (distortion_model) {
    case calibration::DistortionModel::KANNALA_BRANDT:
      cv::fisheye::projectPoints(object, projected, rvec, tvec, camera_matrix,
                                 dist_coeffs);
      return projected;
    case calibration::DistortionModel::OPENCV:
    case calibration::DistortionModel::OPENCV_RATIONAL:
      cv::projectPoints(object, rvec, tvec, camera_matrix, dist_coeffs,
                        projected);
      return projected;
  }
  ABSL_LOG(FATAL) << "Unknown distortion model "
                  << static_cast<int>(distortion_model);
}

bool CameraLens::SolvePnP(const std::vector<cv::Point3f> &object,
                          const std::vector<cv::Point2f> &image,
                          cv::Vec3d &rvec, cv::Vec3d &tvec, int flags,
                          bool refine) const {
  if (object.size() < 4 || OnALine(object)) {
    return false;
  }
  const PinholeView view = AsPinhole(*this, image);
  if (!cv::solvePnP(object, view.points, camera_matrix, view.dist_coeffs, rvec,
                    tvec, false, flags)) {
    return false;
  }
  if (refine) {
    const auto error = [&](const cv::Vec3d &r, const cv::Vec3d &t) {
      const std::vector<cv::Point2f> projected = Project(object, r, t);
      double sum = 0;
      for (size_t i = 0; i < projected.size(); ++i) {
        const cv::Point2f d = image[i] - projected[i];
        sum += d.dot(d);
      }
      return sum;
    };
    cv::Vec3d refined_rvec = rvec, refined_tvec = tvec;
    cv::solvePnPRefineLM(object, view.points, camera_matrix, view.dist_coeffs,
                         refined_rvec, refined_tvec);
    if (refined_tvec[2] > 0 &&
        error(refined_rvec, refined_tvec) < error(rvec, tvec)) {
      rvec = refined_rvec;
      tvec = refined_tvec;
    }
  }
  return true;
}

cv::Mat CameraLens::UndistortImage(const cv::Mat &image) const {
  // From the first pixel's middle, as OpenCV reads images.
  cv::Mat from_middle = camera_matrix.clone();
  from_middle.at<double>(0, 2) -= 0.5;
  from_middle.at<double>(1, 2) -= 0.5;
  cv::Mat undistorted;
  switch (distortion_model) {
    case calibration::DistortionModel::KANNALA_BRANDT:
      cv::fisheye::undistortImage(image, undistorted, from_middle, dist_coeffs,
                                  from_middle);
      return undistorted;
    case calibration::DistortionModel::OPENCV:
    case calibration::DistortionModel::OPENCV_RATIONAL:
      cv::undistort(image, undistorted, from_middle, dist_coeffs);
      return undistorted;
  }
  ABSL_LOG(FATAL) << "Unknown distortion model "
                  << static_cast<int>(distortion_model);
}

void CameraLens::DrawAxes(const cv::Vec3d &rvec, const cv::Vec3d &tvec,
                          double length, cv::Mat *image) const {
  const float l = length;
  std::vector<cv::Point2f> ends =
      Project({{0, 0, 0}, {l, 0, 0}, {0, l, 0}, {0, 0, l}}, rvec, tvec);
  // From the first pixel's middle, as OpenCV draws.
  for (cv::Point2f &p : ends) p -= cv::Point2f(0.5f, 0.5f);
  cv::line(*image, ends[0], ends[1], cv::Scalar(0, 0, 255), 3);
  cv::line(*image, ends[0], ends[2], cv::Scalar(0, 255, 0), 3);
  cv::line(*image, ends[0], ends[3], cv::Scalar(255, 0, 0), 3);
}

namespace {

// These return the lens in the form that distortion.h takes.
apriltag::CameraMatrix DetectorMatrix(const CameraLens &lens) {
  const cv::Mat_<double> &k = lens.camera_matrix;
  return {.fx = k(0, 0), .cx = k(0, 2), .fy = k(1, 1), .cy = k(1, 2)};
}

apriltag::DistCoeffs DetectorDistortion(const CameraLens &lens) {
  ABSL_CHECK(!lens.dist_coeffs.empty());
  return apriltag::GetDistCoeffs(lens.distortion_model,
                                 lens.dist_coeffs.ptr<double>(),
                                 lens.dist_coeffs.total());
}

}  // namespace

std::optional<Eigen::Vector2d> CameraLens::UndistortPixel(
    const Eigen::Vector2d &pixel) const {
  Eigen::Vector2d result = pixel;
  if (!apriltag::UnDistort(&result.x(), &result.y(), DetectorMatrix(*this),
                           DetectorDistortion(*this))) {
    return std::nullopt;
  }
  return result;
}

Eigen::Vector2d CameraLens::DistortPixel(
    const Eigen::Vector2d &undistorted) const {
  Eigen::Vector2d result = undistorted;
  apriltag::ReDistort(&result.x(), &result.y(), DetectorMatrix(*this),
                      DetectorDistortion(*this));
  return result;
}

Eigen::Vector2d CameraLens::Direction(
    const Eigen::Vector2d &undistorted) const {
  const apriltag::CameraMatrix k = DetectorMatrix(*this);
  return {(undistorted.x() - k.cx) / k.fx, (undistorted.y() - k.cy) / k.fy};
}

Eigen::Matrix2d CameraLens::PixelSlope(
    const Eigen::Vector2d &undistorted) const {
  const apriltag::CameraMatrix k = DetectorMatrix(*this);
  const apriltag::DistCoeffs d = DetectorDistortion(*this);
  // Find the derivative numerically, by moving the undistorted pixel half a
  // pixel each way.
  Eigen::Matrix2d slope;
  for (int axis = 0; axis < 2; ++axis) {
    Eigen::Vector2d from = undistorted, to = undistorted;
    from[axis] -= 0.5;
    to[axis] += 0.5;
    apriltag::ReDistort(&from.x(), &from.y(), k, d);
    apriltag::ReDistort(&to.x(), &to.y(), k, d);
    slope.col(axis) = (to - from) * (axis == 0 ? k.fx : k.fy);
  }
  return slope;
}

std::optional<uint16_t> CameraNumberFromChannel(std::string camera_channel) {
  if (camera_channel.find("/camera") == std::string::npos) {
    return std::nullopt;
  }
  // If the string doesn't end in /camera#, return nullopt
  uint16_t cam_len = std::string("/camera").length();
  if (camera_channel.length() < camera_channel.find("/camera") + cam_len + 1) {
    return std::nullopt;
  }

  uint16_t camera_number = std::stoi(
      camera_channel.substr(camera_channel.find("/camera") + cam_len, 1));
  return camera_number;
}

std::string CalibrationFilename(std::string calibration_folder,
                                std::string node_name, int team_number,
                                int camera_number, std::string camera_id,
                                std::string timestamp) {
  // Get rid of any fractional seconds-- we shouldn't need those and it makes
  // the string unnecessarily longer
  timestamp = timestamp.substr(0, timestamp.find("."));
  std::string calibration_filename =
      calibration_folder +
      absl::StrFormat("/calibration_%s-%d-%d_cam-%s_%s.json", node_name.c_str(),
                      team_number, camera_number, camera_id.c_str(),
                      timestamp.c_str());
  return calibration_filename;
}

Eigen::Affine3d PoseUtils::Pose3dToAffine3d(
    const ceres::examples::Pose3d &pose3d) {
  Eigen::Affine3d H_world_pose =
      Eigen::Translation3d(pose3d.p(0), pose3d.p(1), pose3d.p(2)) * pose3d.q;
  return H_world_pose;
}

ceres::examples::Pose3d PoseUtils::Affine3dToPose3d(const Eigen::Affine3d &H) {
  return ceres::examples::Pose3d{.p = H.translation(),
                                 .q = Eigen::Quaterniond(H.rotation())};
}

ceres::examples::Pose3d PoseUtils::ComputeRelativePose(
    const ceres::examples::Pose3d &pose_1,
    const ceres::examples::Pose3d &pose_2) {
  Eigen::Affine3d H_world_1 = Pose3dToAffine3d(pose_1);
  Eigen::Affine3d H_world_2 = Pose3dToAffine3d(pose_2);

  // Get the location of 2 in the 1 frame
  Eigen::Affine3d H_1_2 = H_world_1.inverse() * H_world_2;
  return Affine3dToPose3d(H_1_2);
}

ceres::examples::Pose3d PoseUtils::ComputeOffsetPose(
    const ceres::examples::Pose3d &pose_1,
    const ceres::examples::Pose3d &pose_2_relative) {
  auto H_world_1 = Pose3dToAffine3d(pose_1);
  auto H_1_2 = Pose3dToAffine3d(pose_2_relative);
  auto H_world_2 = H_world_1 * H_1_2;

  return Affine3dToPose3d(H_world_2);
}

Eigen::Quaterniond PoseUtils::EulerAnglesToQuaternion(
    const Eigen::Vector3d &rpy) {
  Eigen::AngleAxisd roll_angle(rpy.x(), Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd pitch_angle(rpy.y(), Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd yaw_angle(rpy.z(), Eigen::Vector3d::UnitZ());

  return yaw_angle * pitch_angle * roll_angle;
}

Eigen::Vector3d PoseUtils::QuaternionToEulerAngles(
    const Eigen::Quaterniond &q) {
  return RotationMatrixToEulerAngles(q.toRotationMatrix());
}

Eigen::Vector3d PoseUtils::RotationMatrixToEulerAngles(
    const Eigen::Matrix3d &R) {
  double roll = aos::math::NormalizeAngle(std::atan2(R(2, 1), R(2, 2)));
  double pitch = aos::math::NormalizeAngle(-std::asin(R(2, 0)));
  double yaw = aos::math::NormalizeAngle(std::atan2(R(1, 0), R(0, 0)));

  return Eigen::Vector3d(roll, pitch, yaw);
}

// Compute the average pose given a list of translations (as
// Eigen::Vector3d's) and rotations (as Eigen::Vector4d quaternions)
// Returned as an Eigen::Affine3d pose
// Also, compute the variance of each of these list of vectors

// NOTE: variance for rotations can get dicey, so we've cheated a
// little by doing two things:
// 1) Computing variance relative to the mean, so that we're doing
// this on small angles and don't have to deal with wrapping at
// 180/360 degrees
// 2) Returning the variance in Euler angles, since I'm not sure of a
// better way to represent variance for rotations.  (Maybe log of
// rotations, in the Lie algebra?)

Eigen::Affine3d ComputeAveragePose(
    std::vector<Eigen::Vector3d> &translation_list,
    std::vector<Eigen::Vector4d> &rotation_list,
    Eigen::Vector3d *translation_variance, Eigen::Vector3d *rotation_variance) {
  Eigen::Vector3d avg_translation =
      std::accumulate(translation_list.begin(), translation_list.end(),
                      Eigen::Vector3d{0, 0, 0}) /
      translation_list.size();

  Eigen::Quaterniond avg_rotation_q(
      frc::controls::QuaternionMean(rotation_list));
  Eigen::Affine3d average_pose =
      Eigen::Translation3d(avg_translation) * avg_rotation_q;

  ABSL_CHECK_EQ(translation_list.size(), rotation_list.size());
  if (translation_variance != nullptr) {
    ABSL_CHECK(rotation_variance != nullptr);
    Eigen::Vector3d translation_variance_sum(0.0, 0.0, 0.0);
    Eigen::Vector3d rotation_variance_sum(0.0, 0.0, 0.0);
    for (uint i = 0; i < translation_list.size(); i++) {
      Eigen::Quaterniond rotation_q(rotation_list[i]);
      Eigen::Affine3d pose =
          Eigen::Translation3d(translation_list[i]) * rotation_q;
      Eigen::Affine3d delta_pose = average_pose * pose.inverse();
      translation_variance_sum =
          translation_variance_sum +
          Eigen::Vector3d(delta_pose.translation().array().square());
      rotation_variance_sum =
          rotation_variance_sum +
          Eigen::Vector3d(PoseUtils::RotationMatrixToEulerAngles(
                              delta_pose.rotation().matrix())
                              .array()
                              .square());
    }
    // Compute the variance on the translations (in m)
    if (translation_variance != nullptr) {
      ABSL_CHECK(translation_list.size() > 1)
          << "Have to have at least two translations to compute variance";
      *translation_variance =
          translation_variance_sum / translation_list.size();
    }

    // Compute the variance on the rotations (in euler angles, radians),
    // referenced to the mean, to remove issues with Euler angles by
    // keeping them near zero
    if (rotation_variance != nullptr) {
      ABSL_CHECK(rotation_list.size() > 1)
          << "Have to have at least two rotations to compute variance";
      *rotation_variance = rotation_variance_sum / rotation_list.size();
    }
  }
  return average_pose;
}

// Helper function to compute average pose when supplied with list
// of Eigen::Affine3d's
Eigen::Affine3d ComputeAveragePose(std::vector<Eigen::Affine3d> &pose_list,
                                   Eigen::Vector3d *translation_variance,
                                   Eigen::Vector3d *rotation_variance) {
  std::vector<Eigen::Vector3d> translation_list;
  std::vector<Eigen::Vector4d> rotation_list;

  for (Eigen::Affine3d pose : pose_list) {
    translation_list.push_back(pose.translation());
    Eigen::Quaterniond quat(pose.rotation().matrix());
    rotation_list.push_back(
        Eigen::Vector4d(quat.x(), quat.y(), quat.z(), quat.w()));
  }

  return ComputeAveragePose(translation_list, rotation_list,
                            translation_variance, rotation_variance);
}

}  // namespace frc::vision
