#include "frc/vision/calibration/intrinsics_solver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <utility>
#include <vector>

#include "Eigen/Dense"
#include "absl/log/absl_log.h"
#include "absl/strings/str_cat.h"
#include "ceres/ceres.h"
#include "ceres/rotation.h"

#include "aos/util/status.h"
#include "frc/vision/calibration/projection.h"
#include "frc/vision/util/charuco_board.h"
#include "frc/vision/util/to_eigen.h"

namespace frc::vision {
namespace {

// How many captures of the board it takes each way around, across the image and
// on its side, to solve for its stretch.
constexpr int kEachWay = 5;

// The reprojection error of one corner in one capture, in pixels.  This is
// where the current solution puts the corner, minus where it was found.
struct CornerError {
  CornerError(calibration::DistortionModel model, const Eigen::Vector3d &board,
              const Eigen::Vector2d &on_board, const Eigen::Vector2d &image)
      : model_(model), board_(board), on_board_(on_board), image_(image) {}

  template <typename T>
  bool operator()(const T *intrinsics, const T *distortion, const T *pose,
                  const T *bend_mm, T *residual) const {
    T board[3] = {T(board_.x()), T(board_.y()), T(board_.z())};
    Bend(bend_mm, on_board_, board);
    T u, v;
    Project(model_, intrinsics, distortion, pose, board, &u, &v);
    residual[0] = u - T(image_.x());
    residual[1] = v - T(image_.y());
    return true;
  }

 private:
  const calibration::DistortionModel model_;
  const Eigen::Vector3d board_;
  // Where the corner is on the board, from OnBoard().
  const Eigen::Vector2d on_board_;
  const Eigen::Vector2d image_;
};

// The same error as CornerError, but only the board's pose is solved for.  The
// intrinsics are fixed, and `board` has to be bent already.
struct PoseOnly {
  PoseOnly(calibration::DistortionModel model, const double *intrinsics,
           const double *distortion, const Eigen::Vector3d &board,
           const Eigen::Vector2d &image)
      : model_(model),
        intrinsics_(intrinsics),
        distortion_(distortion),
        board_(board),
        image_(image) {}

  template <typename T>
  bool operator()(const T *pose, T *residual) const {
    T intrinsics[4], distortion[kDistortionTerms];
    for (int i = 0; i < 4; ++i) {
      intrinsics[i] = T(intrinsics_[i]);
    }
    for (int i = 0; i < kDistortionTerms; ++i) {
      distortion[i] = T(distortion_[i]);
    }
    T u, v;
    Project(model_, intrinsics, distortion, pose, board_, &u, &v);
    residual[0] = u - T(image_.x());
    residual[1] = v - T(image_.y());
    return true;
  }

 private:
  const calibration::DistortionModel model_;
  const double *intrinsics_;
  const double *distortion_;
  const Eigen::Vector3d board_;
  const Eigen::Vector2d image_;
};

// Returns where each of the capture's corners is on the board, in meters.
// `index` is the capture's number, for errors.
//
// Returns an error if the capture has fewer than 4 corners, or if any of its
// ids aren't on the board.
aos::Result<std::vector<cv::Point3f>> ObjectPoints(
    const std::vector<cv::Point3f> &board_corners,
    const CharucoCapture &capture, size_t index) {
  if (capture.ids.size() != capture.corners.size() || capture.ids.size() < 4) {
    return aos::MakeError(absl::StrCat("Capture ", index, " has ",
                                       capture.ids.size(), " ids and ",
                                       capture.corners.size(), " corners"));
  }
  std::vector<cv::Point3f> points;
  for (int id : capture.ids) {
    if (id < 0 || id >= static_cast<int>(board_corners.size())) {
      return aos::MakeError(absl::StrCat("Capture ", index, " has corner ", id,
                                         ", which the board doesn't"));
    }
    points.push_back(board_corners[id]);
  }
  return points;
}

// Returns the board's pose in a capture, board to camera, for a solve to start
// from.  It's an angle-axis vector, and then a translation.  Returns nullopt if
// `lens` can't find one.
std::optional<std::array<double, 6>> StartingPose(
    const std::vector<cv::Point3f> &object, const CharucoCapture &capture,
    const CameraLens &lens) {
  cv::Vec3d rvec, tvec;
  if (!lens.SolvePnP(object, capture.corners, rvec, tvec)) {
    return std::nullopt;
  }
  return std::array<double, 6>{rvec[0], rvec[1], rvec[2],
                               tvec[0], tvec[1], tvec[2]};
}

ceres::Solver::Options SolverOptions() {
  ceres::Solver::Options options;
  // Every corner depends on the parameters that the captures share, like the
  // intrinsics.  But each board's pose only affects the corners in its own
  // capture.  So in the normal equations, the poses are independent 6x6 blocks.
  // DENSE_SCHUR eliminates those first, which leaves a small dense system in
  // only the shared parameters.  Its size doesn't depend on how many captures
  // there are.
  //
  // This solves 70 captures in well under a second.  OpenCV's
  // calibrateCameraCharuco does a dense solve, which takes 10 seconds.
  options.linear_solver_type = ceres::DENSE_SCHUR;
  options.max_num_iterations = 200;
  options.function_tolerance = 1e-12;
  options.gradient_tolerance = 1e-12;
  options.parameter_tolerance = 1e-12;
  return options;
}

// Returns true if OpenCV accepts this many distortion coefficients for `model`.
bool TakesTerms(calibration::DistortionModel model, size_t terms) {
  switch (model) {
    case calibration::DistortionModel::KANNALA_BRANDT:
      return terms == 4;
    case calibration::DistortionModel::OPENCV:
    case calibration::DistortionModel::OPENCV_RATIONAL:
      return terms == 4 || terms == 5 || terms == 8 || terms == 12 ||
             terms == 14;
  }
  return false;
}

// Returns how many distortion coefficients `model` has.
int Terms(calibration::DistortionModel model) {
  switch (model) {
    case calibration::DistortionModel::OPENCV:
      return 5;
    case calibration::DistortionModel::OPENCV_RATIONAL:
      return 8;
    case calibration::DistortionModel::KANNALA_BRANDT:
      return 4;
  }
  return 8;
}

}  // namespace

Eigen::Vector2d OnBoard(const calibration::BoardSpecT &board,
                        const Eigen::Vector3d &point) {
  return {point.x() / (board.squares_x * board.square_length) - 0.5,
          point.y() / (board.squares_y * board.square_length) - 0.5};
}

Eigen::Vector3d Bent(const calibration::BoardSpecT &board,
                     const BoardBend &bend, Eigen::Vector3d point) {
  const double bend_mm[4] = {bend.mm[0], bend.mm[1], bend.mm[2],
                             bend.stretch_mm.value_or(0)};
  Bend(bend_mm, OnBoard(board, point), point.data());
  return point;
}

double BendDepthMm(const calibration::BoardSpecT &board,
                   const BoardBend &bend) {
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  // Fit a plane to the bent corners by linear least squares:
  //
  //   z = plane[0] + plane[1] * x + plane[2] * y
  //
  // A board that is only tilted is still flat, so what matters is how far the
  // corners are from this plane.
  Eigen::MatrixXd A(corners.size(), 3);
  Eigen::VectorXd z(corners.size());
  for (size_t i = 0; i < corners.size(); ++i) {
    A.row(i) << 1, corners[i].x, corners[i].y;
    z[i] = 1000 * Bent(board, bend, ToEigen(corners[i])).z();
  }
  const Eigen::Vector3d plane = A.colPivHouseholderQr().solve(z);
  const Eigen::VectorXd off = z - A * plane;
  return off.maxCoeff() - off.minCoeff();
}

aos::Result<IntrinsicsSolution> SolveIntrinsics(
    const calibration::BoardSpecT &board,
    const std::vector<CharucoCapture> &captures, cv::Size image_size,
    const CameraLens &guess, const SolveOptions &solve_options) {
  // This finds the intrinsics, the distortion, and the board's pose in each
  // capture that together minimize the squared reprojection error:
  //
  //   sum over captures i and their corners j of
  //     |Project(intrinsics, distortion, pose[i], board[j]) - corner[i][j]|^2
  //
  // It's a nonlinear least squares problem, so it needs a good place to start.
  // The intrinsics start from `guess`.  Each pose starts from solving PnP with
  // those intrinsics.  Then Ceres solves for everything together.
  //
  // If the board is flat, OpenCV's calibrateCameraCharuco finds the same
  // answer.
  const cv::Mat &camera_matrix = guess.camera_matrix;
  const cv::Mat &dist_coeffs = guess.dist_coeffs;
  const calibration::DistortionModel model = solve_options.model;
  if (captures.size() < 4) {
    return aos::MakeError(absl::StrCat(
        "Need at least 4 captures to calibrate, not ", captures.size()));
  }
  const std::vector<cv::Point3f> board_corners = ChessboardCorners(board);

  cv::Mat guess_matrix, guess_dist;
  camera_matrix.convertTo(guess_matrix, CV_64F);
  dist_coeffs.convertTo(guess_dist, CV_64F);
  double intrinsics[4] = {0, 0, 0, 0};
  if (!guess_matrix.empty()) {
    intrinsics[0] = guess_matrix.at<double>(0, 0);
    intrinsics[1] = guess_matrix.at<double>(1, 1);
    intrinsics[2] = guess_matrix.at<double>(0, 2);
    intrinsics[3] = guess_matrix.at<double>(1, 2);
  }
  if (!(intrinsics[0] > 0 && intrinsics[1] > 0)) {
    // The guess can't be used.  Start from a 60 degree field of view across the
    // image, which is a focal length of width / (2 * tan(30 degrees)), with the
    // optical axis in the middle of the image.
    intrinsics[0] = intrinsics[1] = image_size.width * 0.87;
    intrinsics[2] = image_size.width / 2.0;
    intrinsics[3] = image_size.height / 2.0;
  }
  // Start from the guess's distortion if its coefficients mean the same in this
  // model.  OpenCV's two models have the same ones first.  Kannala-Brandt's are
  // different.  Otherwise, start without any distortion.
  double distortion[kDistortionTerms] = {};
  if ((model == calibration::DistortionModel::KANNALA_BRANDT) ==
      (guess.distortion_model ==
       calibration::DistortionModel::KANNALA_BRANDT)) {
    for (int i = 0; i < std::min<int>(guess_dist.total(), Terms(model)); ++i) {
      distortion[i] = guess_dist.at<double>(i);
    }
  }

  // Find the board's pose in each capture with the guess, including its
  // distortion.  The poses only have to be close, so this works even if the
  // guess is in a different model.
  CameraLens start = guess;
  start.camera_matrix =
      (cv::Mat_<double>(3, 3) << intrinsics[0], 0, intrinsics[2], 0,
       intrinsics[1], intrinsics[3], 0, 0, 1);
  const size_t guess_terms = guess_dist.total();
  if (!TakesTerms(guess.distortion_model, guess_terms)) {
    // OpenCV doesn't accept this many coefficients.  Leave the distortion out.
    start.dist_coeffs = cv::Mat();
    start.distortion_model = calibration::DistortionModel::OPENCV;
  }
  std::vector<std::array<double, 6>> poses(captures.size());
  std::vector<std::vector<cv::Point3f>> object_points(captures.size());
  for (size_t i = 0; i < captures.size(); ++i) {
    aos::Result<std::vector<cv::Point3f>> points =
        ObjectPoints(board_corners, captures[i], i);
    if (!points.has_value()) {
      return aos::MakeError(points.error());
    }
    object_points[i] = *std::move(points);
    const std::optional<std::array<double, 6>> pose =
        StartingPose(object_points[i], captures[i], start);
    if (!pose.has_value()) {
      return aos::MakeError(
          absl::StrCat("Couldn't find the board's pose in capture ", i));
    }
    poses[i] = *pose;
  }

  // Set up the problem.  Each corner in each capture adds one CornerError.
  ceres::Problem problem;
  // BoardBend's three terms, and then its stretch.
  double bend_mm[4] = {0, 0, 0, 0};
  size_t total_corners = 0;
  for (size_t i = 0; i < captures.size(); ++i) {
    for (size_t j = 0; j < captures[i].corners.size(); ++j) {
      const Eigen::Vector3d point = ToEigen(object_points[i][j]);
      problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<CornerError, 2, 4, kDistortionTerms,
                                          6, 4>(
              new CornerError(model, point, OnBoard(board, point),
                              ToEigen(captures[i].corners[j]))),
          nullptr, intrinsics, distortion, poses[i].data(), bend_mm);
    }
    total_corners += captures[i].corners.size();
  }
  // Even a good board is a few tenths of a millimeter from flat.  If the solve
  // assumes that it's flat, it moves the lens to make up for that.
  if (!solve_options.board_bend) problem.SetParameterBlockConstant(bend_mm);
  // The stretch can only be found if the board was captured both ways around.
  // From only one way, a board that is too tall looks the same as a camera with
  // pixels that aren't square.
  //
  // So count the captures where the board's x axis runs more across the image
  // than up and down it.
  int across = 0;
  for (const std::array<double, 6> &pose : poses) {
    Eigen::Matrix3d R;
    ceres::AngleAxisToRotationMatrix(pose.data(), R.data());
    across += std::abs(R(0, 0)) > std::abs(R(1, 0));
  }
  const bool stretch = solve_options.board_bend &&
                       std::min<int>(across, poses.size() - across) >= kEachWay;
  if (solve_options.board_bend && !stretch) {
    // There aren't enough captures each way.  Hold the stretch at 0.
    problem.SetManifold(bend_mm,
                        new ceres::SubsetManifold(4, std::vector<int>{3}));
  }
  // Hold the coefficients that the model doesn't have at 0.
  std::vector<int> unused;
  for (int i = Terms(model); i < kDistortionTerms; ++i) {
    unused.push_back(i);
  }
  if (!unused.empty()) {
    problem.SetManifold(distortion,
                        new ceres::SubsetManifold(kDistortionTerms, unused));
  }
  ceres::Solver::Options ceres_options = SolverOptions();
  ceres_options.num_threads = solve_options.threads;
  ceres::Solver::Summary summary;
  ceres::Solve(ceres_options, &problem, &summary);
  if (!summary.IsSolutionUsable()) {
    return aos::MakeError(absl::StrCat("The solve failed: ", summary.message));
  }

  IntrinsicsSolution solution;
  solution.lens.distortion_model = model;
  BoardBend bend{.mm = {bend_mm[0], bend_mm[1], bend_mm[2]},
                 .stretch_mm = std::nullopt};
  if (stretch) bend.stretch_mm = bend_mm[3];
  solution.bend = bend;
  solution.lens.camera_matrix =
      (cv::Mat_<double>(3, 3) << intrinsics[0], 0, intrinsics[2], 0,
       intrinsics[1], intrinsics[3], 0, 0, 1);
  // Return the same coefficients that OpenCV would.  It has all 14 for the
  // rational model, and the thin prism and tilt terms are 0.  They are a row or
  // a column, to match the guess.
  const int terms = model == calibration::DistortionModel::OPENCV_RATIONAL
                        ? 14
                        : Terms(model);
  cv::Mat out = cv::Mat::zeros(guess_dist.rows > 1 ? terms : 1,
                               guess_dist.rows > 1 ? 1 : terms, CV_64F);
  for (int i = 0; i < std::min(terms, kDistortionTerms); ++i) {
    out.at<double>(i) = distortion[i];
  }
  solution.lens.dist_coeffs = out;

  // Calculate the error of each corner, and the RMS for each capture and for
  // all of them.
  double total_squared = 0.0;
  for (size_t i = 0; i < captures.size(); ++i) {
    solution.rvecs.emplace_back(poses[i][0], poses[i][1], poses[i][2]);
    solution.tvecs.emplace_back(poses[i][3], poses[i][4], poses[i][5]);
    std::vector<cv::Point2f> residuals;
    double view_squared = 0.0;
    for (size_t j = 0; j < object_points[i].size(); ++j) {
      double u, v;
      Project(model, intrinsics, distortion, poses[i].data(),
              Bent(board, bend, ToEigen(object_points[i][j])), &u, &v);
      const cv::Point2f residual = captures[i].corners[j] - cv::Point2f(u, v);
      view_squared += residual.dot(residual);
      residuals.push_back(residual);
    }
    total_squared += view_squared;
    solution.per_view_errors.push_back(
        std::sqrt(view_squared / object_points[i].size()));
    solution.residuals.push_back(std::move(residuals));
  }
  // This is the RMS of the corners' distances, like OpenCV reports, and not of
  // their x and y errors separately.
  solution.reprojection_error = std::sqrt(total_squared / total_corners);
  ABSL_LOG_IF(INFO, solve_options.log)
      << "Solved from " << captures.size() << " captures in "
      << summary.iterations.size() << " iterations, "
      << summary.total_time_in_seconds << " s: reprojection error "
      << solution.reprojection_error << " px, the board "
      << BendDepthMm(board, bend) << " mm from flat";
  if (!(solution.reprojection_error <= kMaxReprojectionError)) {
    return aos::MakeError(absl::StrCat(
        "The reprojection error is ", solution.reprojection_error, " px, over ",
        kMaxReprojectionError, " px: some captures are probably wrong"));
  }
  return solution;
}

aos::Result<std::vector<CornerResidual>> ReprojectionResiduals(
    const calibration::BoardSpecT &board,
    const std::vector<CharucoCapture> &captures,
    const IntrinsicsSolution &solution) {
  const std::vector<cv::Point3f> board_corners = ChessboardCorners(board);
  double intrinsics[4] = {solution.lens.camera_matrix.at<double>(0, 0),
                          solution.lens.camera_matrix.at<double>(1, 1),
                          solution.lens.camera_matrix.at<double>(0, 2),
                          solution.lens.camera_matrix.at<double>(1, 2)};
  double distortion[kDistortionTerms] = {};
  for (int i = 0;
       i < std::min<int>(solution.lens.dist_coeffs.total(), kDistortionTerms);
       ++i) {
    distortion[i] = solution.lens.dist_coeffs.at<double>(i);
  }
  std::vector<CornerResidual> residuals;
  for (size_t i = 0; i < captures.size(); ++i) {
    aos::Result<std::vector<cv::Point3f>> points =
        ObjectPoints(board_corners, captures[i], i);
    if (!points.has_value()) {
      return aos::MakeError(points.error());
    }
    // Use the shape of the board from the solution.
    for (cv::Point3f &point : *points) {
      const Eigen::Vector3d bent = Bent(board, solution.bend, ToEigen(point));
      point = cv::Point3f(bent.x(), bent.y(), bent.z());
    }
    std::optional<std::array<double, 6>> pose =
        StartingPose(*points, captures[i], solution.lens);
    if (!pose.has_value()) {
      return aos::MakeError(
          absl::StrCat("Couldn't find the board's pose in capture ", i));
    }
    // Refine the pose by minimizing the reprojection error, with everything
    // else fixed.
    ceres::Problem problem;
    for (size_t j = 0; j < points->size(); ++j) {
      problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<PoseOnly, 2, 6>(new PoseOnly(
              solution.lens.distortion_model, intrinsics, distortion,
              ToEigen((*points)[j]), ToEigen(captures[i].corners[j]))),
          nullptr, pose->data());
    }
    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_QR;
    options.max_num_iterations = 100;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    if (!summary.IsSolutionUsable()) {
      return aos::MakeError(
          absl::StrCat("Couldn't fit the board's pose in capture ", i, ": ",
                       summary.message));
    }
    for (size_t j = 0; j < points->size(); ++j) {
      double u, v;
      Project(solution.lens.distortion_model, intrinsics, distortion,
              pose->data(), ToEigen((*points)[j]), &u, &v);
      residuals.push_back(
          {captures[i].corners[j], captures[i].corners[j] - cv::Point2f(u, v)});
    }
  }
  return residuals;
}

aos::Result<double> ReprojectionError(
    const calibration::BoardSpecT &board,
    const std::vector<CharucoCapture> &captures,
    const IntrinsicsSolution &solution) {
  // The caller decides which captures to use.  A model with too many terms can
  // fit the noise in the captures that it was solved from, which makes its
  // error look better than it should.  The noise in other captures is
  // different, so that doesn't help it there.
  aos::Result<std::vector<CornerResidual>> residuals =
      ReprojectionResiduals(board, captures, solution);
  if (!residuals.has_value()) {
    return aos::MakeError(residuals.error());
  }
  if (residuals->empty()) {
    return aos::MakeError("No captures to measure against");
  }
  double total_squared = 0.0;
  for (const CornerResidual &r : *residuals) {
    total_squared += r.residual.dot(r.residual);
  }
  return std::sqrt(total_squared / residuals->size());
}

}  // namespace frc::vision
