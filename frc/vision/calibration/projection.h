#ifndef FRC_VISION_CALIBRATION_PROJECTION_H_
#define FRC_VISION_CALIBRATION_PROJECTION_H_

#include <cmath>

#include "Eigen/Core"
#include "ceres/rotation.h"

#include "frc/vision/calibration_generated.h"

// How a point on a board gets to a pixel.  These are templates, so that Ceres's
// Jets can go through them to get the derivatives too.
namespace frc::vision {

// The most distortion coefficients that any model has.  This is OpenCV's
// rational model, with k1, k2, p1, p2, k3, k4, k5, k6.  The other models use
// the first few of these: 5 for OPENCV, and 4 for KANNALA_BRANDT.
inline constexpr int kDistortionTerms = 8;

// Distorts the point (x, y) with `model` and its coefficients, `d`.  Both the
// point and the result are on the normalized image plane, at z = 1 in front of
// the camera.
template <typename T>
void Distort(calibration::DistortionModel model, const T *d, const T &x,
             const T &y, T *xd, T *yd) {
  const T r2 = x * x + y * y;
  switch (model) {
    case calibration::DistortionModel::KANNALA_BRANDT: {
      // theta is the angle between the ray and the optical axis.  The
      // distortion changes that angle, and not the direction around the axis:
      //
      //   r = sqrt(x^2 + y^2)
      //   theta = atan(r)
      //   theta_d = theta * (1 + k1 * theta^2 + k2 * theta^4 + k3 * theta^6 +
      //                      k4 * theta^8)
      //   (xd, yd) = (x, y) * theta_d / r
      using std::atan;
      using std::sqrt;
      // theta_d / r goes to 1 on the axis, but can't be calculated there.
      if (r2 < T(1e-16)) {
        *xd = x;
        *yd = y;
        return;
      }
      const T r = sqrt(r2);
      const T theta = atan(r);
      const T theta2 = theta * theta;
      const T theta_d =
          theta *
          (T(1) +
           theta2 * (d[0] + theta2 * (d[1] + theta2 * (d[2] + theta2 * d[3]))));
      const T scale = theta_d / r;
      *xd = x * scale;
      *yd = y * scale;
      return;
    }
    case calibration::DistortionModel::OPENCV:
    case calibration::DistortionModel::OPENCV_RATIONAL: {
      // The radial part is a ratio of polynomials in r^2, and p1 and p2 are the
      // tangential part.  In OPENCV, k4, k5 and k6 are 0, so the radial part
      // is only the numerator.
      const T r4 = r2 * r2;
      const T r6 = r4 * r2;
      const T &k1 = d[0], &k2 = d[1], &p1 = d[2], &p2 = d[3], &k3 = d[4],
              &k4 = d[5], &k5 = d[6], &k6 = d[7];
      const T radial = (T(1) + k1 * r2 + k2 * r4 + k3 * r6) /
                       (T(1) + k4 * r2 + k5 * r4 + k6 * r6);
      *xd = x * radial + T(2) * p1 * x * y + p2 * (r2 + T(2) * x * x);
      *yd = y * radial + p1 * (r2 + T(2) * y * y) + T(2) * p2 * x * y;
      return;
    }
  }
}

// Moves `point`, which is on a flat board, to where it is once the board is
// bent and stretched.  `point` is in meters, and `on` is where it is on the
// board, from OnBoard().  `bend_mm` is BoardBend's three terms, and then its
// stretch.
template <typename T>
void Bend(const T *bend_mm, const Eigen::Vector2d &on, T *point) {
  const double x = on.x(), y = on.y();
  point[2] +=
      (bend_mm[0] * T(x * x) + bend_mm[1] * T(x * y) + bend_mm[2] * T(y * y)) /
      T(1000);
  point[1] += bend_mm[3] * T(y / 1000);
}

// Projects `camera`, a point in the camera's frame, into the image:
//
//   (xd, yd) = Distort(camera.x / camera.z, camera.y / camera.z)
//   (u, v) = (fx * xd + cx, fy * yd + cy)
//
// `intrinsics` is fx, fy, cx, cy.
template <typename T>
void ProjectFromCamera(calibration::DistortionModel model, const T *intrinsics,
                       const T *distortion, const T *camera, T *u, T *v) {
  T xd, yd;
  Distort(model, distortion, camera[0] / camera[2], camera[1] / camera[2], &xd,
          &yd);
  *u = intrinsics[0] * xd + intrinsics[2];
  *v = intrinsics[1] * yd + intrinsics[3];
}

// Projects `board`, a point on the board, into the image.  `pose` is board to
// camera: the rotation as an angle-axis vector, and then the translation.
template <typename T>
void Project(calibration::DistortionModel model, const T *intrinsics,
             const T *distortion, const T *pose, const T *board, T *u, T *v) {
  T camera[3];
  ceres::AngleAxisRotatePoint(pose, board, camera);
  for (int i = 0; i < 3; ++i) camera[i] += pose[3 + i];
  ProjectFromCamera(model, intrinsics, distortion, camera, u, v);
}

template <typename T>
void Project(calibration::DistortionModel model, const T *intrinsics,
             const T *distortion, const T *pose, const Eigen::Vector3d &point,
             T *u, T *v) {
  const T board[3] = {T(point.x()), T(point.y()), T(point.z())};
  Project(model, intrinsics, distortion, pose, board, u, v);
}

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_PROJECTION_H_
