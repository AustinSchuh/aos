#include "frc/orin/tag_pose.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "Eigen/Geometry"

namespace frc::apriltag {
namespace {

using Corners = Eigen::Matrix<double, 2, 4>;
using Points = Eigen::Matrix<double, 3, 4>;

// The detected corners, and what it takes to compare a pose to them.
struct Seen {
  // The corners in the tag's coordinates, in meters.
  Points tag;
  // The detected corners, undistorted, as (x / z, y / z) from the camera.
  Corners at;
  // The derivative of each corner's position in the image, in pixels, with
  // respect to its position in `at`.  This includes the lens distortion.
  //
  // This is evaluated at the detected corner, not where a pose puts it.  That's
  // accurate enough, because the poses worth comparing are within a pixel or
  // so.
  std::array<Eigen::Matrix2d, 4> to_pixels;
};

// Returns the matrix for which Cross(v) * w is the cross product of v and w.
Eigen::Matrix3d Cross(const Eigen::Vector3d &v) {
  Eigen::Matrix3d m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}

// Returns the sum of the squared distances in the image between the detected
// corners and where the pose (R, t) puts them, in pixels^2.  Returns infinity
// if any corner is behind the camera.
//
// If `H` and `g` aren't null, this also fills in the normal equations for the
// Gauss-Newton step, H * step = -g.  The first 3 terms of the step are a
// rotation vector about the camera's axes, to apply after R.  The last 3 are
// added to t.
double Cost(const Seen &seen, const Eigen::Matrix3d &R,
            const Eigen::Vector3d &t, Eigen::Matrix<double, 6, 6> *H = nullptr,
            Eigen::Matrix<double, 6, 1> *g = nullptr) {
  if (H != nullptr) {
    H->setZero();
    g->setZero();
  }
  double cost = 0;
  for (int i = 0; i < 4; ++i) {
    const Eigen::Vector3d turned = R * seen.tag.col(i);
    const Eigen::Vector3d p = turned + t;
    if (!(p.z() > 1e-6)) return std::numeric_limits<double>::infinity();
    const Eigen::Vector2d projected(p.x() / p.z(), p.y() / p.z());
    const Eigen::Vector2d r =
        seen.to_pixels[i] * (projected - Eigen::Vector2d(seen.at.col(i)));
    cost += r.squaredNorm();
    if (H == nullptr) continue;
    // The derivative of (x / z, y / z) with respect to p.
    Eigen::Matrix<double, 2, 3> projection;
    projection << 1 / p.z(), 0, -projected.x() / p.z(), 0, 1 / p.z(),
        -projected.y() / p.z();
    const Eigen::Matrix<double, 2, 3> moved = seen.to_pixels[i] * projection;
    // The derivative of r with respect to the step.  A small rotation w moves p
    // by the cross product of w and turned.  That's -Cross(turned) * w.
    Eigen::Matrix<double, 2, 6> J;
    J.leftCols<3>() = -moved * Cross(turned);
    J.rightCols<3>() = moved;
    H->noalias() += J.transpose() * J;
    g->noalias() += J.transpose() * r;
  }
  return cost;
}

// Refines the pose (R, t) to a local minimum of Cost(), with
// Levenberg-Marquardt.
//
// This runs twice for every tag in every frame, so it has to be fast, and it
// can't allocate.  The full Ceres solver allocates.  ceres::TinySolver doesn't,
// and finds the same poses, but it's slower.  These are the times on an Orin
// for all of EstimateTagPose(), with real corners:
//
//   this:                                    10 us
//   TinySolver with our derivatives:         12 us
//   TinySolver with automatic derivatives:   15 us
//
// If you try TinySolver again, set function_tolerance to 0.  By default, it can
// stop before the two poses have converged.
void Settle(const Seen &seen, Eigen::Matrix3d *R, Eigen::Vector3d *t) {
  // Each step solves
  //
  //   (H + damping * diagonal(H)) * step = -g
  //
  // If the step doesn't raise the cost, it's kept, and the damping is reduced.
  // With little damping, this is a Gauss-Newton step, which converges quickly.
  // Otherwise, the step is thrown out, and tried again with more damping, which
  // shortens it.
  Eigen::Matrix<double, 6, 6> H;
  Eigen::Matrix<double, 6, 1> g;
  double cost = Cost(seen, *R, *t, &H, &g);
  double damping = 1e-3;
  // This usually takes about 6 steps.  It takes about twice that when the tag
  // is almost square enough for the two poses to become one.
  for (int step = 0; step < 100 && std::isfinite(cost); ++step) {
    Eigen::Matrix<double, 6, 6> damped = H;
    damped.diagonal() *= 1 + damping;
    const Eigen::Matrix<double, 6, 1> d = -damped.ldlt().solve(g);
    const double angle = d.head<3>().norm();
    const Eigen::Matrix3d turned =
        angle > 0
            ? Eigen::AngleAxisd(angle, d.head<3>() / angle).toRotationMatrix() *
                  *R
            : *R;
    const Eigen::Vector3d moved = *t + d.tail<3>();
    const double new_cost = Cost(seen, turned, moved);
    if (!(new_cost <= cost)) {
      damping *= 10;
      // Even a tiny step doesn't help, so this is the minimum.
      if (damping > 1e12) return;
      continue;
    }
    *R = turned;
    *t = moved;
    // It has converged when a step turns it by less than a millionth of a
    // radian, and moves it by less than a millionth of its distance.
    if (angle < 1e-6 && d.tail<3>().norm() < 1e-6 * t->norm()) return;
    damping = std::max(damping / 10, 1e-12);
    cost = Cost(seen, *R, *t, &H, &g);
  }
}

// Returns the approximate pose (R, t) from the homography between the tag and
// `seen.at`.  `half` is half of the tag's width, in meters.  Returns nullopt if
// there isn't a usable homography.
std::optional<std::pair<Eigen::Matrix3d, Eigen::Vector3d>> FromHomography(
    const Seen &seen, double half) {
  // Solve for the homography from the square with corners (-1, 1), (1, 1), (1,
  // -1) and (-1, -1) to `seen.at`.  Its last entry is fixed at 1, which leaves
  // 8 unknowns:
  //
  //   u = (h0 * x + h1 * y + h2) / (h6 * x + h7 * y + 1)
  //   v = (h3 * x + h4 * y + h5) / (h6 * x + h7 * y + 1)
  //
  // Multiplying by the denominator makes these linear in h.  Each corner gives
  // two equations, so four corners are just enough.
  Eigen::Matrix<double, 8, 8> A;
  Eigen::Matrix<double, 8, 1> b;
  for (int i = 0; i < 4; ++i) {
    const double x = seen.tag(0, i) / half, y = seen.tag(1, i) / half;
    const double u = seen.at(0, i), v = seen.at(1, i);
    A.row(2 * i) << x, y, 1, 0, 0, 0, -u * x, -u * y;
    A.row(2 * i + 1) << 0, 0, 0, x, y, 1, -v * x, -v * y;
    b[2 * i] = u;
    b[2 * i + 1] = v;
  }
  const Eigen::PartialPivLU<Eigen::Matrix<double, 8, 8>> lu(A);
  const Eigen::Matrix<double, 8, 1> h = lu.solve(b);
  if (!h.allFinite()) return std::nullopt;
  // The tag is flat, so the homography's columns are half * R.col(0), half *
  // R.col(1) and t, all times an unknown scale.  The columns of R have a length
  // of 1, which gives the scale.
  Eigen::Vector3d x(h[0], h[3], h[6]), y(h[1], h[4], h[7]);
  const double scale = 2 * half / (x.norm() + y.norm());
  if (!std::isfinite(scale)) return std::nullopt;
  const Eigen::Vector3d t = Eigen::Vector3d(h[2], h[5], 1) * scale;
  // The columns of R have to be perpendicular, but these aren't quite.  Turn
  // both by the same amount to fix that.
  x.normalize();
  y.normalize();
  const Eigen::Vector3d middle = (x + y).normalized();
  const Eigen::Vector3d across = (x - y).normalized();
  Eigen::Matrix3d R;
  R.col(0) = (middle + across) / std::sqrt(2.0);
  R.col(1) = (middle - across) / std::sqrt(2.0);
  R.col(2) = R.col(0).cross(R.col(1));
  if (!R.allFinite()) return std::nullopt;
  return std::make_pair(R, t);
}

// Returns the pose (R, t) with its errors filled in.
TagPose Measure(const Seen &seen, const Eigen::Matrix3d &R,
                const Eigen::Vector3d &t) {
  double object_error = 0;
  for (int i = 0; i < 4; ++i) {
    const Eigen::Vector3d p = R * seen.tag.col(i) + t;
    const Eigen::Vector3d ray = seen.at.col(i).homogeneous().normalized();
    object_error += (p - ray * ray.dot(p)).squaredNorm();
  }
  return {.R = R,
          .t = t,
          .error_px = std::sqrt(Cost(seen, R, t) / 4),
          .object_error = object_error};
}

}  // namespace

std::optional<TagPoseEstimate> EstimateTagPose(
    const Eigen::Matrix<double, 2, 4> &undistorted, double tag_size,
    const vision::CameraLens &lens) {
  // This finds the pose which minimizes the reprojection error, which is the
  // squared distance in the image between the detected corners and where the
  // pose puts them.  The distance is measured in the original image, with the
  // lens distortion, because that's where the corners are detected equally well
  // in every direction.
  //
  // A flat tag usually has two poses which are local minima, and they are close
  // to mirror images of each other.  So this:
  //
  //   1. Computes a rough pose from the homography from the tag to the image.
  //   2. Mirrors it about the line of sight, to get a rough second pose.
  //   3. Refines both with Levenberg-Marquardt.
  //   4. Returns the one with the lowest error as the best.
  //
  // Both have to converge fully before their errors can be compared.  The
  // AprilTag library uses orthogonal iteration instead, which is very slow to
  // converge when the two poses are nearly alike.  After 50 steps, either pose
  // could have had the lower error.
  const double half = tag_size / 2;
  Seen seen;
  seen.tag << -half, half, half, -half, half, half, -half, -half, 0, 0, 0, 0;
  for (int i = 0; i < 4; ++i) {
    seen.at.col(i) = lens.Direction(undistorted.col(i));
    seen.to_pixels[i] = lens.PixelSlope(undistorted.col(i));
  }
  if (!seen.at.allFinite()) return std::nullopt;
  // Check that the corners go around a convex shape in the right direction.
  // This is the cross product of the two edges at each corner, in pixels^2.
  // It's near 0 if the corners are in a line, or on top of each other.
  for (int i = 0; i < 4; ++i) {
    const Eigen::Vector2d in =
        undistorted.col((i + 1) % 4) - undistorted.col(i);
    const Eigen::Vector2d out =
        undistorted.col((i + 2) % 4) - undistorted.col((i + 1) % 4);
    if (!(in.x() * out.y() - in.y() * out.x() < -1)) return std::nullopt;
  }

  const std::optional<std::pair<Eigen::Matrix3d, Eigen::Vector3d>> start =
      FromHomography(seen, half);
  if (!start.has_value()) return std::nullopt;
  // From far away, a tag looks the same as its mirror image across the plane
  // perpendicular to the line of sight.  So start the second pose from that.
  //
  // Mirroring turns R into a reflection, which isn't a valid rotation.
  // Flipping the tag's z axis makes it a rotation again.  All of the tag's
  // points have z = 0, so that doesn't move them.
  const Eigen::Vector3d sight = start->second.normalized();
  const Eigen::Matrix3d mirrored =
      (Eigen::Matrix3d::Identity() - 2 * sight * sight.transpose()) *
      start->first * Eigen::Vector3d(1, 1, -1).asDiagonal();

  std::array<std::optional<TagPose>, 2> poses;
  for (int i = 0; i < 2; ++i) {
    Eigen::Matrix3d R = i == 0 ? start->first : mirrored;
    Eigen::Vector3d t = start->second;
    Settle(seen, &R, &t);
    const TagPose pose = Measure(seen, R, t);
    // The tag has to be in front of the camera, and facing it.
    if (std::isfinite(pose.error_px) && t.z() > 0 && R.col(2).dot(t) > 0) {
      poses[i] = pose;
    }
  }
  if (poses[0].has_value() && poses[1].has_value() &&
      poses[0]->R.col(2).dot(poses[1]->R.col(2)) > std::cos(1e-3)) {
    // Both converged to the same pose.
    poses[1].reset();
  }
  // Put the pose with the lowest error first.
  if (!poses[0].has_value() ||
      (poses[1].has_value() && poses[1]->error_px < poses[0]->error_px)) {
    std::swap(poses[0], poses[1]);
  }
  if (!poses[0].has_value()) return std::nullopt;
  return TagPoseEstimate{.best = *poses[0], .other = poses[1]};
}

}  // namespace frc::apriltag
