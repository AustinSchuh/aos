#ifndef FRC_VISION_CALIBRATION_INTRINSICS_SOLVER_H_
#define FRC_VISION_CALIBRATION_INTRINSICS_SOLVER_H_

#include <array>
#include <optional>
#include <vector>

#include "Eigen/Core"
#include "opencv2/core.hpp"

#include "aos/util/status.h"
#include "frc/vision/calibration_generated.h"
#include "frc/vision/util/charuco_board.h"
#include "frc/vision/util/vision_util_lib.h"

namespace frc::vision {

// How a board's shape differs from the flat board that it should be.
//
// The bend is a quadratic surface.  Its depth at (x, y) is:
//
//   mm[0] * x^2 + mm[1] * x * y + mm[2] * y^2
//
// x and y go from -1/2 to 1/2 across the board and down it.  A positive depth
// is away from the camera, when the board is facing the camera.
struct BoardBend {
  // The coefficients of the bend, in millimeters.
  std::array<double, 3> mm = {0, 0, 0};
  // How much taller the whole board is than it should be, compared to its
  // width, in millimeters.  This is only set if the board was captured both
  // ways around: with its long side across the image, and with it up and down.
  std::optional<double> stretch_mm;
};

// Returns how far `bend` takes `board` from flat, in millimeters.  This fits a
// plane to the inner corners, and returns the distance between the corners that
// are the farthest in front of it and behind it.
double BendDepthMm(const calibration::BoardSpecT &board, const BoardBend &bend);

// Returns where `point` is on `board`, in BoardBend's coordinates: from -1/2 to
// 1/2 across the board and down it.
Eigen::Vector2d OnBoard(const calibration::BoardSpecT &board,
                        const Eigen::Vector3d &point);

// Returns where `point` on a flat board ends up when the board is bent and
// stretched by `bend`, in meters.
Eigen::Vector3d Bent(const calibration::BoardSpecT &board,
                     const BoardBend &bend, Eigen::Vector3d point);

struct SolveOptions {
  // The lens model to solve for.  Kannala-Brandt fits a wide lens as well as
  // the rational model does, with half as many coefficients, and it doesn't
  // fold outside of the captures.  See the CompareModels test in
  // intrinsics_calibration_test.cc.
  calibration::DistortionModel model =
      calibration::DistortionModel::KANNALA_BRANDT;
  // Whether to solve for the board's bend and stretch too, or to assume that
  // it's flat.
  bool board_bend = true;
  int threads = 4;
  // Whether to log a summary of the solve.
  bool log = true;
};

struct IntrinsicsSolution {
  // The lens.  Its camera matrix and coefficients are CV_64F.  There are 5
  // coefficients for OPENCV, 4 for KANNALA_BRANDT, and 14 for OPENCV_RATIONAL.
  CameraLens lens;
  // The RMS distance between where the corners were found and where the
  // solution puts them, in pixels.
  double reprojection_error;
  // The same for each capture, in pixels.
  std::vector<double> per_view_errors;
  // The board's pose in each capture, board to camera.
  std::vector<cv::Vec3d> rvecs;
  std::vector<cv::Vec3d> tvecs;
  // The error of each corner in each capture, in pixels.  This is where it was
  // found, minus where the solution puts it.  The corners are in the same order
  // as in the capture.
  std::vector<std::vector<cv::Point2f>> residuals;
  // The board's bend.  It's flat if SolveOptions::board_bend is false.
  BoardBend bend;
};

// The largest RMS reprojection error that SolveIntrinsics accepts, in pixels.
inline constexpr double kMaxReprojectionError = 5.0;

// Solves for a camera's intrinsics from `captures` of `board`.  `image_size` is
// the size of the images that they came from.
//
// The solve starts from `guess`.  It can be rough, and it can be in a different
// lens model than the one to solve for.  If it doesn't have a camera matrix,
// the solve starts from a 60 degree field of view.
//
// Returns an error if there are fewer than 4 captures, if a capture can't be
// used, or if the reprojection error is over kMaxReprojectionError.
[[nodiscard]] aos::Result<IntrinsicsSolution> SolveIntrinsics(
    const calibration::BoardSpecT &board,
    const std::vector<CharucoCapture> &captures, cv::Size image_size,
    const CameraLens &guess, const SolveOptions &options);

// Where a corner was found in the image, and its error, both in pixels.  The
// error is where it was found, minus where the solution puts it.
struct CornerResidual {
  cv::Point2f corner;
  cv::Point2f residual;
};

// Returns the error of every corner in `captures`.  This solves for the board's
// pose in each capture, and leaves the intrinsics and the board's bend as they
// are in `solution`.
//
// To check a solution, pass captures that it wasn't solved from.  A solution
// can fit the ones that it was solved from better than it should.
//
// Returns an error if the board's pose can't be found in a capture.
[[nodiscard]] aos::Result<std::vector<CornerResidual>> ReprojectionResiduals(
    const calibration::BoardSpecT &board,
    const std::vector<CharucoCapture> &captures,
    const IntrinsicsSolution &solution);

// Returns the RMS of the errors from ReprojectionResiduals, in pixels.  Also
// returns an error if there are no captures.
[[nodiscard]] aos::Result<double> ReprojectionError(
    const calibration::BoardSpecT &board,
    const std::vector<CharucoCapture> &captures,
    const IntrinsicsSolution &solution);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_INTRINSICS_SOLVER_H_
