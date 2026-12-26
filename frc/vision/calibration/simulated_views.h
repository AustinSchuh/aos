#ifndef FRC_VISION_CALIBRATION_SIMULATED_VIEWS_H_
#define FRC_VISION_CALIBRATION_SIMULATED_VIEWS_H_

// Simulated lenses, and what they see of a board, for tests.

#include <random>
#include <utility>
#include <vector>

#include "Eigen/Geometry"
#include "opencv2/core.hpp"

#include "frc/vision/calibration/board_pose.h"
#include "frc/vision/calibration/intrinsics_solver.h"
#include "frc/vision/util/to_eigen.h"
#include "frc/vision/util/vision_util_lib.h"

namespace frc::vision::testing {

// The size of the images from Pinhole() and Truth(), in pixels.
inline const cv::Size kSize(1456, 1088);

inline CameraLens Pinhole(double f) {
  return CameraLens{.camera_matrix = (cv::Mat_<double>(3, 3) << f, 0, 728, 0, f,
                                      544, 0, 0, 1),
                    .dist_coeffs = cv::Mat::zeros(5, 1, CV_64F),
                    .distortion_model = calibration::DistortionModel::OPENCV};
}

// A Kannala-Brandt lens with no distortion coefficients, which puts a ray at
// the angle theta f * theta pixels from the center.
inline CameraLens Fisheye(double f) {
  return CameraLens{
      .camera_matrix = Pinhole(f).camera_matrix,
      .dist_coeffs = cv::Mat::zeros(4, 1, CV_64F),
      .distortion_model = calibration::DistortionModel::KANNALA_BRANDT};
}

// Roughly the test robot's camera.  It sees 74 degrees across, with a little
// pincushion distortion.
inline CameraLens Truth() {
  return CameraLens{
      .camera_matrix =
          (cv::Mat_<double>(3, 3) << 957.5, 0, 706.7, 0, 957.4, 520.6, 0, 0, 1),
      .dist_coeffs = (cv::Mat_<double>(4, 1) << 0.508, 0.048, -0.168, 0.208),
      .distortion_model = calibration::DistortionModel::KANNALA_BRANDT};
}

// The KAYETON camera, which is an AR0234 at 1920x1200 behind a 3.3 mm ACOF10118
// lens.  The coefficients are a Kannala-Brandt fit to the lens's published
// angles.
inline CameraLens Acof10118() {
  return CameraLens{
      .camera_matrix =
          (cv::Mat_<double>(3, 3) << 1104, 0, 960, 0, 1104, 600, 0, 0, 1),
      .dist_coeffs = (cv::Mat_<double>(4, 1) << -0.1038, 0.0050, 0, 0),
      .distortion_model = calibration::DistortionModel::KANNALA_BRANDT};
}

// Returns the pose (rvec, tvec), board to camera, that puts the middle of the
// board at `pixel`, `distance` meters from the camera.  The board is turned by
// `ay` about the camera's y axis, and then by `ax` about its x axis, in
// radians.
inline std::pair<cv::Vec3d, cv::Vec3d> PoseAt(
    const CameraLens &lens, const calibration::BoardSpecT &board,
    cv::Point2d pixel, double distance, double ax, double ay) {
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
  const Eigen::Vector3d center(board.squares_x * board.square_length / 2,
                               board.squares_y * board.square_length / 2, 0);
  const Eigen::Vector3d t = distance * ray - R * center;
  const Eigen::AngleAxisd aa(R);
  const Eigen::Vector3d r = aa.angle() * aa.axis();
  return {cv::Vec3d(r.x(), r.y(), r.z()), cv::Vec3d(t.x(), t.y(), t.z())};
}

// The corners that a lens sees: where they are on the board, in meters, and in
// the image, in pixels.
struct Seen {
  std::vector<cv::Point3f> object;
  std::vector<cv::Point2f> image;
};

// Returns the corners that `lens` sees with the board at `pose`, with 0.25
// pixels of noise.  Only includes corners that are at least 5 pixels inside of
// a kSize image.
//
// The board is bent by `bend`.  Seen::object is where the corners would be if
// it were flat, because that is all that a calibration knows.
inline Seen See(const CameraLens &lens, const calibration::BoardSpecT &board,
                const std::pair<cv::Vec3d, cv::Vec3d> &pose,
                std::mt19937 *random, const BoardBend &bend = BoardBend()) {
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  std::vector<cv::Point3f> bent;
  for (const cv::Point3f &corner : corners) {
    const Eigen::Vector3d p = Bent(board, bend, ToEigen(corner));
    bent.emplace_back(p.x(), p.y(), p.z());
  }
  const std::vector<cv::Point2f> projected =
      lens.Project(bent, pose.first, pose.second);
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

}  // namespace frc::vision::testing

#endif  // FRC_VISION_CALIBRATION_SIMULATED_VIEWS_H_
