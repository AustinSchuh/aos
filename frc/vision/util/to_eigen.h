#ifndef FRC_VISION_UTIL_TO_EIGEN_H_
#define FRC_VISION_UTIL_TO_EIGEN_H_

#include "Eigen/Core"
#include "opencv2/core.hpp"

namespace frc::vision {

// These convert OpenCV's points and vectors to Eigen's.
inline Eigen::Vector2d ToEigen(const cv::Point2f &p) { return {p.x, p.y}; }
inline Eigen::Vector3d ToEigen(const cv::Point3f &p) { return {p.x, p.y, p.z}; }
inline Eigen::Vector3d ToEigen(const cv::Vec3d &v) {
  return {v[0], v[1], v[2]};
}

}  // namespace frc::vision

#endif  // FRC_VISION_UTIL_TO_EIGEN_H_
