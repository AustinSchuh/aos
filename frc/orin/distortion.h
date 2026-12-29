#ifndef FRC_ORIN_DISTORTION_H_
#define FRC_ORIN_DISTORTION_H_

#include <cmath>

#include "absl/log/absl_log.h"

#include "frc/vision/calibration_generated.h"

// OpenCV's pinhole camera model with its 8 parameter rational distortion, or
// Kannala-Brandt's, as the AprilTag detector applies and inverts them.
// Everything here is inline so the detector's CUDA translation units compile it
// in place, and frc/vision/calibration/calibration_validator.h checks a
// calibration with the same code.
namespace frc::apriltag {

// In pixels from the upper left corner of the image's first pixel, as tags'
// corners are found: see intrinsics in frc/vision/calibration.fbs.
struct CameraMatrix {
  double fx;
  double cx;
  double fy;
  double cy;
};

struct DistCoeffs {
  // OpenCV's coefficients, or Kannala-Brandt's k1..k4 in k1..k4, with p1, p2,
  // k5 and k6 0.
  double k1;
  double k2;
  double p1;
  double p2;
  double k3;
  double k4;
  double k5;
  double k6;
  // Are we using 5 or 8 parameter model?  4 for Kannala-Brandt.
  int num_params;
  frc::vision::calibration::DistortionModel model =
      frc::vision::calibration::DistortionModel::OPENCV_RATIONAL;
};

// Returns calibration's intrinsics in the forms the detector takes.
// gpu_apriltag and apriltag_benchmark both use these, so the benchmark
// undistorts the way the robot does.
inline CameraMatrix GetCameraMatrix(
    const frc::vision::calibration::CameraCalibration *calibration) {
  auto intrinsics = calibration->intrinsics();
  return CameraMatrix{
      .fx = intrinsics->Get(0),
      .cx = intrinsics->Get(2),
      .fy = intrinsics->Get(4),
      .cy = intrinsics->Get(5),
  };
}

// Returns the `num_params` coefficients at `dist_coeffs`, which are in the
// order that OpenCV has them for `model`.
//
// Only the first 8 coefficients: the thin prism and tilt terms of OpenCV's 14
// parameter model are ignored.
template <typename T>
inline DistCoeffs GetDistCoeffs(frc::vision::calibration::DistortionModel model,
                                const T *dist_coeffs, int num_params) {
  switch (model) {
    case frc::vision::calibration::DistortionModel::KANNALA_BRANDT: {
      const auto get = [&](int i) {
        return i < num_params ? dist_coeffs[i] : 0.0;
      };
      return DistCoeffs{.k1 = get(0),
                        .k2 = get(1),
                        .p1 = 0.0,
                        .p2 = 0.0,
                        .k3 = get(2),
                        .k4 = get(3),
                        .k5 = 0.0,
                        .k6 = 0.0,
                        .num_params = num_params,
                        .model = model};
    }
    case frc::vision::calibration::DistortionModel::OPENCV:
    case frc::vision::calibration::DistortionModel::OPENCV_RATIONAL:
      return DistCoeffs{.k1 = dist_coeffs[0],
                        .k2 = dist_coeffs[1],
                        .p1 = dist_coeffs[2],
                        .p2 = dist_coeffs[3],
                        .k3 = dist_coeffs[4],
                        .k4 = (num_params >= 8 ? dist_coeffs[5] : 0.0),
                        .k5 = (num_params >= 8 ? dist_coeffs[6] : 0.0),
                        .k6 = (num_params >= 8 ? dist_coeffs[7] : 0.0),
                        .num_params = num_params,
                        .model = model};
  }
  ABSL_LOG(FATAL) << "Unknown distortion model " << static_cast<int>(model);
}

inline DistCoeffs GetDistCoeffs(
    const frc::vision::calibration::CameraCalibration *calibration) {
  return GetDistCoeffs(calibration->distortion_model(),
                       calibration->dist_coeffs()->data(),
                       calibration->dist_coeffs()->size());
}

// The rational model's radial factor, which UnDistort divides by and ReDistort
// multiplies by, is Factor(s) = N(s) / D(s), with s = r^2.  dN and dD are N's
// and D's derivatives in s.
class RadialModel {
 public:
  explicit RadialModel(const DistCoeffs &distortion_coefficients)
      : d_(distortion_coefficients) {}

  double Factor(double s) const { return N(s) / D(s); }

  double N(double s) const {
    return 1 + (d_.k1 * s) + (d_.k2 * s * s) + (d_.k3 * s * s * s);
  }
  double D(double s) const {
    return 1 + (d_.k4 * s) + (d_.k5 * s * s) + (d_.k6 * s * s * s);
  }
  double dN(double s) const { return d_.k1 + s * (2 * d_.k2 + s * 3 * d_.k3); }
  double dD(double s) const { return d_.k4 + s * (2 * d_.k5 + s * 3 * d_.k6); }

 private:
  const DistCoeffs d_;
};

// Sets (*dx, *dy) to how far OpenCV's tangential terms move the normalized
// undistorted point (x, y).
inline void TangentialShift(const DistCoeffs &d, double x, double y, double *dx,
                            double *dy) {
  const double s = x * x + y * y;
  *dx = 2 * d.p1 * x * y + d.p2 * (s + 2 * x * x);
  *dy = d.p1 * (s + 2 * y * y) + 2 * d.p2 * x * y;
}

// UnDistort gives up once it has taken more than this many steps, and stops
// after a step which moves both normalized coordinates by at most
// kUndistortConvergenceEpsilon.
inline constexpr int kUndistortIterationThreshold = 100;
inline constexpr double kUndistortConvergenceEpsilon = 1e-6;

// One step of UnDistort's fixed point iteration: moves (*x, *y) closer to the
// normalized point which distorts to (x0, y0).
inline void UnDistortStep(const DistCoeffs &distortion_coefficients, double x0,
                          double y0, double *x, double *y) {
  const double xP = *x;
  const double yP = *y;

  double rSq = xP * xP + yP * yP;

  double radial_distortion_inv =
      1 / RadialModel(distortion_coefficients).Factor(rSq);

  double tangential_dx, tangential_dy;
  TangentialShift(distortion_coefficients, xP, yP, &tangential_dx,
                  &tangential_dy);

  *x = (x0 - tangential_dx) * radial_distortion_inv;
  *y = (y0 - tangential_dy) * radial_distortion_inv;
}

// Kannala-Brandt's distorted angle from the axis for the angle theta.
inline double KannalaBrandtThetaD(const DistCoeffs &d, double theta) {
  const double t2 = theta * theta;
  return theta * (1 + t2 * (d.k1 + t2 * (d.k2 + t2 * (d.k3 + t2 * d.k4))));
}

// Its derivative in theta.
inline double KannalaBrandtSlope(const DistCoeffs &d, double theta) {
  const double t2 = theta * theta;
  return 1 +
         t2 * (3 * d.k1 + t2 * (5 * d.k2 + t2 * (7 * d.k3 + t2 * 9 * d.k4)));
}

// The angle from the axis which Kannala-Brandt distorts to theta_d, by
// Newton's method from theta_d, as OpenCV's fisheye undistortPoints does.
// Returns false if it doesn't converge to an angle in front of the camera
// where the mapping increases, and sets *iterations to the steps it took.
inline bool KannalaBrandtTheta(const DistCoeffs &d, double theta_d,
                               double *theta, int *iterations) {
  double t = theta_d;
  *theta = t;
  for (*iterations = 0; *iterations <= kUndistortIterationThreshold;
       ++*iterations) {
    const double slope = KannalaBrandtSlope(d, t);
    if (!(slope > 0)) {
      return false;
    }
    const double step = (KannalaBrandtThetaD(d, t) - theta_d) / slope;
    t -= step;
    *theta = t;
    if (std::abs(step) <= kUndistortConvergenceEpsilon * 1e-3) {
      // In front of the camera, on the increasing branch.
      return t >= 0 && t < M_PI / 2 && KannalaBrandtSlope(d, t) > 0;
    }
  }
  return false;
}

// UnDistort for OpenCV's model, by its fixed point iteration, starting from the
// distorted point itself.
//
// We're undistorting using math found from this github page
// https://yangyushi.github.io/code/2020/03/04/opencv-undistort.html
// Also, see for reference the source code:
// https://github.com/opencv/opencv/blob/master/modules/calib3d/src/undistort.dispatch.cpp
inline bool UnDistortOpenCv(double *u, double *v,
                            const CameraMatrix &camera_matrix,
                            const DistCoeffs &distortion_coefficients,
                            int *iterations_out) {
  bool converged = true;

  const double fx = camera_matrix.fx;
  const double cx = camera_matrix.cx;
  const double fy = camera_matrix.fy;
  const double cy = camera_matrix.cy;

  const double xPP = (*u - cx) / fx;
  const double yPP = (*v - cy) / fy;

  double xP = xPP;
  double yP = yPP;

  double x0 = xP;
  double y0 = yP;

  double prev_x = 0, prev_y = 0;

  int iterations = 0;
  do {
    prev_x = xP;
    prev_y = yP;

    UnDistortStep(distortion_coefficients, x0, y0, &xP, &yP);

    if (iterations > kUndistortIterationThreshold) {
      converged = false;
      break;
    }

    iterations++;
  } while (std::abs(xP - prev_x) > kUndistortConvergenceEpsilon ||
           std::abs(yP - prev_y) > kUndistortConvergenceEpsilon);

  *u = xP * fx + cx;
  *v = yP * fy + cy;
  if (iterations_out != nullptr) {
    *iterations_out = iterations;
  }

  return converged;
}

// UnDistort for Kannala-Brandt's.
inline bool UnDistortKannalaBrandt(double *u, double *v,
                                   const CameraMatrix &camera_matrix,
                                   const DistCoeffs &distortion_coefficients,
                                   int *iterations_out) {
  const double x = (*u - camera_matrix.cx) / camera_matrix.fx;
  const double y = (*v - camera_matrix.cy) / camera_matrix.fy;
  const double theta_d = std::hypot(x, y);
  double theta = 0;
  int iterations = 0;
  const bool converged =
      theta_d < 1e-12 ||
      KannalaBrandtTheta(distortion_coefficients, theta_d, &theta, &iterations);
  const double scale = theta_d < 1e-12 ? 1.0 : std::tan(theta) / theta_d;
  *u = x * scale * camera_matrix.fx + camera_matrix.cx;
  *v = y * scale * camera_matrix.fy + camera_matrix.cy;
  if (iterations_out != nullptr) {
    *iterations_out = iterations;
  }
  return converged;
}

// Moves the pixel (*u, *v) to where it would be without distortion.  Returns
// false if it gives up, and sets *iterations_out, if given, to how many steps
// it took before stopping.
inline bool UnDistort(double *u, double *v, const CameraMatrix &camera_matrix,
                      const DistCoeffs &distortion_coefficients,
                      int *iterations_out = nullptr) {
  switch (distortion_coefficients.model) {
    case frc::vision::calibration::DistortionModel::KANNALA_BRANDT:
      return UnDistortKannalaBrandt(u, v, camera_matrix,
                                    distortion_coefficients, iterations_out);
    case frc::vision::calibration::DistortionModel::OPENCV:
    case frc::vision::calibration::DistortionModel::OPENCV_RATIONAL:
      return UnDistortOpenCv(u, v, camera_matrix, distortion_coefficients,
                             iterations_out);
  }
  ABSL_LOG(FATAL) << "Unknown distortion model "
                  << static_cast<int>(distortion_coefficients.model);
}

// ReDistort for OpenCV's model.
// Algorithm mainly taken from
// https://docs.opencv.org/4.0.0/d9/d0c/group__calib3d.html#ga7dfb72c9cf9780a347fbe3d1c47e5d5a
inline void ReDistortOpenCv(double *x, double *y,
                            const CameraMatrix &camera_matrix,
                            const DistCoeffs &distortion_coefficients) {
  double fx = camera_matrix.fx;
  double cx = camera_matrix.cx;
  double fy = camera_matrix.fy;
  double cy = camera_matrix.cy;

  double xP = (*x - cx) / fx;
  double yP = (*y - cy) / fy;

  double rSq = xP * xP + yP * yP;

  double linCoef = RadialModel(distortion_coefficients).Factor(rSq);
  double tangential_dx, tangential_dy;
  TangentialShift(distortion_coefficients, xP, yP, &tangential_dx,
                  &tangential_dy);
  double xPP = xP * linCoef + tangential_dx;
  double yPP = yP * linCoef + tangential_dy;

  *x = xPP * fx + cx;
  *y = yPP * fy + cy;
}

// ReDistort for Kannala-Brandt's.
inline void ReDistortKannalaBrandt(double *x, double *y,
                                   const CameraMatrix &camera_matrix,
                                   const DistCoeffs &distortion_coefficients) {
  const double xP = (*x - camera_matrix.cx) / camera_matrix.fx;
  const double yP = (*y - camera_matrix.cy) / camera_matrix.fy;
  const double r = std::hypot(xP, yP);
  const double scale =
      r < 1e-12
          ? 1.0
          : KannalaBrandtThetaD(distortion_coefficients, std::atan(r)) / r;
  *x = xP * scale * camera_matrix.fx + camera_matrix.cx;
  *y = yP * scale * camera_matrix.fy + camera_matrix.cy;
}

// (Re-)distorts the pixel (*x, *y).
inline void ReDistort(double *x, double *y, const CameraMatrix &camera_matrix,
                      const DistCoeffs &distortion_coefficients) {
  switch (distortion_coefficients.model) {
    case frc::vision::calibration::DistortionModel::KANNALA_BRANDT:
      ReDistortKannalaBrandt(x, y, camera_matrix, distortion_coefficients);
      return;
    case frc::vision::calibration::DistortionModel::OPENCV:
    case frc::vision::calibration::DistortionModel::OPENCV_RATIONAL:
      ReDistortOpenCv(x, y, camera_matrix, distortion_coefficients);
      return;
  }
  ABSL_LOG(FATAL) << "Unknown distortion model "
                  << static_cast<int>(distortion_coefficients.model);
}

}  // namespace frc::apriltag

#endif  // FRC_ORIN_DISTORTION_H_
