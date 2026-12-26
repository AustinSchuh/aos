#include "frc/vision/calibration/board_pose.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include "Eigen/Geometry"
#include "opencv2/imgproc.hpp"

namespace frc::vision {

Eigen::Matrix3d RotationMatrix(const cv::Vec3d &rvec) {
  const Eigen::Vector3d axis = ToEigen(rvec);
  // normalized() leaves a vector of zeros alone, and then the angle is 0 too.
  return Eigen::AngleAxisd(axis.norm(), axis.normalized()).toRotationMatrix();
}

cv::Vec3d RotationVector(const Eigen::Matrix3d &rotation) {
  const Eigen::AngleAxisd turn(rotation);
  const Eigen::Vector3d rvec = turn.angle() * turn.axis();
  return {rvec.x(), rvec.y(), rvec.z()};
}

std::array<cv::Point3f, 4> BoardOutline(const calibration::BoardSpecT &board) {
  const float w = board.squares_x * board.square_length;
  const float h = board.squares_y * board.square_length;
  return {cv::Point3f(0, 0, 0), cv::Point3f(w, 0, 0), cv::Point3f(w, h, 0),
          cv::Point3f(0, h, 0)};
}

cv::Vec3d BoardMiddle(const calibration::BoardSpecT &board,
                      const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  const Eigen::Vector3d middle =
      RotationMatrix(rvec) *
          Eigen::Vector3d(board.squares_x * board.square_length / 2,
                          board.squares_y * board.square_length / 2, 0) +
      ToEigen(tvec);
  return {middle.x(), middle.y(), middle.z()};
}

namespace {

// Returns how far each of `points` on the board is from the camera, along its
// optical axis, in meters.
std::vector<double> Depths(const std::vector<cv::Point3f> &points,
                           const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  // The camera's z axis, in the board's frame.
  const Eigen::RowVector3d z = RotationMatrix(rvec).row(2);
  std::vector<double> depths;
  depths.reserve(points.size());
  for (const cv::Point3f &p : points) {
    depths.push_back(z.dot(Eigen::Vector3d(p.x, p.y, p.z)) + tvec[2]);
  }
  return depths;
}

}  // namespace

double NearestDistance(const std::vector<cv::Point3f> &points,
                       const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  const std::vector<double> depths = Depths(points, rvec, tvec);
  return depths.empty() ? std::numeric_limits<double>::infinity()
                        : *std::min_element(depths.begin(), depths.end());
}

double FarthestDistance(const std::vector<cv::Point3f> &points,
                        const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  const std::vector<double> depths = Depths(points, rvec, tvec);
  return depths.empty() ? -std::numeric_limits<double>::infinity()
                        : *std::max_element(depths.begin(), depths.end());
}

double FarthestDistance(const calibration::BoardSpecT &board,
                        const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  const std::array<cv::Point3f, 4> outline = BoardOutline(board);
  return FarthestDistance(
      std::vector<cv::Point3f>(outline.begin(), outline.end()), rvec, tvec);
}

double NearestDistance(const calibration::BoardSpecT &board,
                       const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  const std::array<cv::Point3f, 4> outline = BoardOutline(board);
  return NearestDistance(
      std::vector<cv::Point3f>(outline.begin(), outline.end()), rvec, tvec);
}

cv::Vec2d TiltBetween(const cv::Vec3d &from, const cv::Vec3d &to) {
  // Compare the directions that the boards face, instead of their outlines.
  // With a wide lens, the outline hardly shows the tilt.  A tilt of 40 degrees
  // can change the lengths of its edges by only a tenth.
  const auto tilt = [](const cv::Vec3d &rvec) {
    const Eigen::Matrix3d R = RotationMatrix(rvec);
    // The third column of R is n, the direction that points into the board,
    // away from the camera.  A plane with that normal gets farther away with
    // these slopes, to the right and down:
    //
    //   dz/dx = -n.x / n.z
    //   dz/dy = -n.y / n.z
    //
    // The tilts are the angles of those slopes.
    return cv::Vec2d(std::atan2(-R(0, 2), R(2, 2)),
                     std::atan2(-R(1, 2), R(2, 2))) *
           (180 / std::numbers::pi);
  };
  return tilt(to) - tilt(from);
}

double TurnBetween(const cv::Vec3d &from, const cv::Vec3d &to) {
  const Eigen::Matrix3d a = RotationMatrix(from), b = RotationMatrix(to);
  // Take out the tilt, by rotating `from` the shortest way that makes it face
  // the same direction as `to`.  x is where its x axis ends up, which is in the
  // plane of `to`.  The turn is the angle from the x axis of `to` to it.
  const Eigen::Vector3d x =
      Eigen::Quaterniond::FromTwoVectors(a.col(2), b.col(2)) * a.col(0);
  const double turn = std::atan2(x.dot(b.col(1)), x.dot(b.col(0)));
  // Wrap to within a quarter turn, since half a turn counts as the same board.
  return std::remainder(turn, std::numbers::pi) * 180 / std::numbers::pi;
}

std::vector<std::vector<cv::Point2f>> ProjectBoardLines(
    const CameraLens &lens, const calibration::BoardSpecT &board,
    const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  const float w = board.squares_x * board.square_length;
  const float h = board.squares_y * board.square_length;
  // How many pieces to draw each line with.  This is enough to follow the
  // lens's curve.
  constexpr int kSteps = 16;
  const auto line = [&](cv::Point3f from, cv::Point3f to) {
    std::vector<cv::Point3f> points;
    for (int i = 0; i <= kSteps; ++i) {
      points.push_back(from + (to - from) * (static_cast<float>(i) / kSteps));
    }
    return lens.Project(points, rvec, tvec);
  };
  const std::array<cv::Point3f, 4> corners = BoardOutline(board);
  std::vector<std::vector<cv::Point2f>> lines(1);
  for (int i = 0; i < 4; ++i) {
    const std::vector<cv::Point2f> side =
        line(corners[i], corners[(i + 1) % 4]);
    // Leave off the end of each side, since it's the start of the next one.
    lines[0].insert(lines[0].end(), side.begin(), side.end() - 1);
  }
  for (const float third : {1.0f / 3, 2.0f / 3}) {
    lines.push_back(line({third * w, 0, 0}, {third * w, h, 0}));
    lines.push_back(line({0, third * h, 0}, {w, third * h, 0}));
  }
  return lines;
}

double IntersectionOverUnion(const std::array<cv::Point2f, 4> &a,
                             const std::array<cv::Point2f, 4> &b) {
  const std::vector<cv::Point2f> pa(a.begin(), a.end()), pb(b.begin(), b.end());
  std::vector<cv::Point2f> hull_a, hull_b, shared;
  cv::convexHull(pa, hull_a);
  cv::convexHull(pb, hull_b);
  const double intersection =
      cv::intersectConvexConvex(hull_a, hull_b, shared, true);
  const double total =
      cv::contourArea(hull_a) + cv::contourArea(hull_b) - intersection;
  return total > 0 ? std::max(0.0, intersection) / total : 0.0;
}

}  // namespace frc::vision
