#include "frc/vision/calibration/lens_estimate.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <numbers>
#include <numeric>

#include "absl/log/absl_check.h"
#include "ceres/ceres.h"
#include "ceres/normal_prior.h"

#include "frc/orin/distortion.h"
#include "frc/vision/calibration/board_pose.h"
#include "frc/vision/calibration/projection.h"

// This follows Peng and Sturm, "Calibration Wizard: A Guidance System for
// Camera Calibration Based on Modelling Geometric and Corner Uncertainty"
// (2019), https://arxiv.org/abs/1811.03264.  A, B, U, V and W are named as they
// are there.
//
//   Information()      Section 2.2, the terms summed in U - W V^-1 W^T.
//   Gain()             Section 2.2, and section 2 of the supplement.
//   UncertaintyMap()   Section 4 of the supplement, equation 29.
//
// The idea is that the derivatives of the reprojection error say how well the
// views pin down the lens.  If a small change to the lens would move the
// corners a lot, we would see it, so we know the lens well.  If a change to the
// board's pose could hide it, we don't.
//
// This is different from the paper in a few ways:
//
// - Gain() is how much a view shrinks the uncertainty of the pixels, over a
//   grid on the image.  The paper shrinks the trace of the covariance of the
//   parameters.  It says that pixels would be better, but were too slow.
// - The initial guess is a prior, so this works from the first view.  The paper
//   starts from a calibration from a few views, usually 3.
// - Every corner is equally uncertain.  Section 3 of the paper makes corners
//   less certain when the board is tilted more.  Without that, it found that
//   the best pose can be too steep to detect.  So code that picks poses with
//   Gain() has to limit the tilt.
// - The lens is Kannala-Brandt.  The paper uses a pinhole with radial
//   distortion, but says that any model works.
//
// Solving for the board's bend is our addition.  The paper assumes that the
// board is flat.  Ours bends by about 0.3 mm.  When we ignored that, the lens
// was 0.7 to 1.7 pixels off in real sessions, and the predicted error was 0.2
// to 0.4.
//
// The bend is the same in every view, like the lens.  So it's four more
// parameters after the intrinsics, with a prior that says that the board is
// about flat.  Everything from the paper still works the same way, with a few
// more columns in A.  ViewError bends the board.  The uncertainty then includes
// how well we know the bend, and Gain() favors views that tell it apart from
// the lens.

namespace frc::vision {

namespace {

// The first 8 of the parameters.
using Intrinsics = Eigen::Matrix<double, 8, 1>;
using Parameters = LensEstimate::Parameters;
using Matrix = LensEstimate::Matrix;

// The camera matrix, as OpenCV takes it.
cv::Mat K(const Parameters &p) {
  return (cv::Mat_<double>(3, 3) << p[0], 0, p[2], 0, p[1], p[3], 0, 0, 1);
}

// The distortion coefficients k1 to k4, as OpenCV takes them.
cv::Mat D(const Parameters &p) {
  return (cv::Mat_<double>(4, 1) << p[4], p[5], p[6], p[7]);
}

// The camera matrix, as frc/orin/distortion.h takes it.
apriltag::CameraMatrix CameraMatrixOf(const Parameters &p) {
  return {.fx = p[0], .cx = p[2], .fy = p[1], .cy = p[3]};
}

// The board's bend and stretch.
BoardBend BendOf(const Parameters &p) {
  return BoardBend{.mm = {p[8], p[9], p[10]}, .stretch_mm = p[11]};
}

// How far each corner of one view is from its pixel, in standard deviations.
// It depends on the parameters, and on the view's pose: rvec, and then tvec.
//
// Ceres runs this on Jets to get the derivatives.  A Jet is a number and its
// derivatives.
struct ViewError {
  template <typename T>
  bool operator()(const T *parameters, const T *pose, T *residuals) const {
    // This is by column.
    T R[9];
    ceres::AngleAxisToRotationMatrix(pose, R);
    for (size_t i = 0; i < object.size(); ++i) {
      const Eigen::Vector3d flat = ToEigen(object[i]);
      T point[3] = {T(flat.x()), T(flat.y()), T(flat.z())};
      // The paper doesn't have this.
      Bend(&parameters[8], OnBoard(board, flat), point);
      T camera[3];
      for (int k = 0; k < 3; ++k) {
        camera[k] = R[k] * point[0] + R[3 + k] * point[1] +
                    R[6 + k] * point[2] + pose[3 + k];
      }
      T u, v;
      ProjectFromCamera(calibration::DistortionModel::KANNALA_BRANDT,
                        &parameters[0], &parameters[4], camera, &u, &v);
      residuals[2 * i] = (u - image[i].x) / sigma;
      residuals[2 * i + 1] = (v - image[i].y) / sigma;
    }
    return true;
  }

  // Returns this as a cost function for Ceres.  What it refers to has to
  // outlive that.
  static std::unique_ptr<ceres::CostFunction> Create(
      const calibration::BoardSpecT &board,
      const std::vector<cv::Point3f> &object,
      const std::vector<cv::Point2d> &image, double sigma) {
    return std::make_unique<
        ceres::AutoDiffCostFunction<ViewError, ceres::DYNAMIC, 12, 6>>(
        new ViewError{board, object, image, sigma}, 2 * object.size());
  }

  const calibration::BoardSpecT &board;
  const std::vector<cv::Point3f> &object;
  const std::vector<cv::Point2d> &image;
  const double sigma;
};

// Returns the intrinsics of `lens`, which has to be Kannala-Brandt.
Intrinsics IntrinsicsOf(const CameraLens &lens) {
  ABSL_CHECK(lens.distortion_model ==
             calibration::DistortionModel::KANNALA_BRANDT);
  const cv::Mat_<double> &k = lens.camera_matrix, &d = lens.dist_coeffs;
  Intrinsics intrinsics;
  intrinsics << k(0, 0), k(1, 1), k(0, 2), k(1, 2), d(0), d(1), d(2), d(3);
  return intrinsics;
}

}  // namespace

LensEstimate::LensEstimate(const calibration::BoardSpecT &board,
                           const CameraLens &guess, cv::Size image_size,
                           const Options &options)
    : board_(board), image_size_(image_size), options_(options) {
  // Guess that the board is flat.
  guess_ << IntrinsicsOf(guess), Eigen::Vector4d::Zero();
  // Treat the guess as a measurement of each parameter, with an independent
  // error.
  Parameters sigma;
  sigma << options_.focal_sigma * guess_[0], options_.focal_sigma * guess_[1],
      options_.center_sigma * image_size_.width,
      options_.center_sigma * image_size_.width,
      Eigen::Vector4d::Constant(options_.distortion_sigma),
      Eigen::Vector4d::Constant(options_.bend_sigma);
  prior_ = sigma.cwiseInverse().cwiseAbs2().asDiagonal();
  parameters_ = guess_;
  Update();
}

CameraLens LensEstimate::lens() const {
  return CameraLens{
      .camera_matrix = K(parameters_),
      .dist_coeffs = D(parameters_),
      .distortion_model = calibration::DistortionModel::KANNALA_BRANDT};
}

BoardBend LensEstimate::bend() const { return BendOf(parameters_); }

std::optional<Eigen::Vector3d> LensEstimate::Ray(
    const Eigen::Vector2d &pixel) const {
  const apriltag::CameraMatrix matrix = CameraMatrixOf(parameters_);
  double u = pixel.x(), v = pixel.y();
  if (!apriltag::UnDistort(
          &u, &v, matrix,
          apriltag::GetDistCoeffs(calibration::DistortionModel::KANNALA_BRANDT,
                                  &parameters_[4], 4))) {
    return std::nullopt;
  }
  return Eigen::Vector3d((u - matrix.cx) / matrix.fx,
                         (v - matrix.cy) / matrix.fy, 1)
      .normalized();
}

Eigen::Vector3d LensEstimate::RayOrEdge(const Eigen::Vector2d &pixel) const {
  const std::optional<Eigen::Vector3d> ray = Ray(pixel);
  if (ray.has_value()) return *ray;
  // This happens in the corners of the image, before there are enough views to
  // know the distortion there.  k1 to k4 matter more the farther a ray is from
  // the axis.  So almost 90 degrees makes the pixel very uncertain, which it
  // is.
  constexpr double kEdge = 89 * std::numbers::pi / 180;
  const Eigen::Vector2d out((pixel.x() - parameters_[2]) / parameters_[0],
                            (pixel.y() - parameters_[3]) / parameters_[1]);
  Eigen::Vector3d edge;
  edge << std::sin(kEdge) * out.normalized(), std::cos(kEdge);
  return edge;
}

std::optional<std::pair<cv::Vec3d, cv::Vec3d>> LensEstimate::Pose(
    const std::vector<cv::Point3f> &object,
    const std::vector<cv::Point2f> &image) const {
  // This is with a flat board.  The bend hardly changes the pose, and OpenCV
  // needs points that are either all on a plane or far from being on one.
  cv::Vec3d rvec, tvec;
  if (object.size() < 4 || !lens().SolvePnP(object, image, rvec, tvec) ||
      tvec[2] <= 0) {
    return std::nullopt;
  }
  return std::make_pair(rvec, tvec);
}

Matrix LensEstimate::Information(const Parameters &parameters,
                                 const std::vector<cv::Point3f> &object,
                                 const cv::Vec3d &rvec,
                                 const cv::Vec3d &tvec) const {
  // The view's Jacobian is [A B], for the parameters and the pose.  With the
  // weight w = 1 / corner_sigma^2 on each measurement, the information about
  // all 18 of them is
  //
  //   [ U   W ]    U = w A^T A
  //   [ W^T V ]    W = w A^T B
  //                V = w B^T B
  //
  // We don't know the pose, so part of what the view tells us goes into finding
  // it.  The Schur complement eliminates the pose, and leaves the information
  // about the parameters alone:
  //
  //   U - W V^-1 W^T
  //
  // This is one view's part of the sum in section 2.2 of the paper.
  //
  // ViewError already divides by corner_sigma, so A and B include the weight.
  const std::vector<cv::Point2d> image(object.size());
  const std::unique_ptr<ceres::CostFunction> error =
      ViewError::Create(board_, object, image, options_.corner_sigma);
  const int rows = error->num_residuals();
  const double pose[6] = {rvec[0], rvec[1], rvec[2], tvec[0], tvec[1], tvec[2]};
  const double *const blocks[2] = {parameters.data(), pose};
  Eigen::VectorXd residuals(rows);
  Eigen::Matrix<double, Eigen::Dynamic, 12, Eigen::RowMajor> A(rows, 12);
  Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::RowMajor> B(rows, 6);
  double *jacobians[2] = {A.data(), B.data()};
  ABSL_CHECK(error->Evaluate(blocks, residuals.data(), jacobians));
  const Matrix U = A.transpose() * A;
  const Eigen::Matrix<double, 12, 6> W = A.transpose() * B;
  const Eigen::Matrix<double, 6, 6> V = B.transpose() * B;
  return U - W * V.ldlt().solve(W.transpose());
}

double LensEstimate::Gain(const std::vector<cv::Point3f> &object,
                          const cv::Vec3d &rvec, const cv::Vec3d &tvec,
                          Objective objective) const {
  // Information from independent views adds, so this is what we would know with
  // the new view included.
  const Matrix information =
      information_ + Information(parameters_, object, rvec, tvec);
  double share = 1.0, before = mean_uncertainty_;
  switch (objective) {
    case Objective::kMean:
      break;
    case Objective::kWorst:
      share = options_.worst_share;
      before = worst_uncertainty_;
      break;
  }
  return 1.0 - Measure(information.inverse(), share) / before;
}

bool LensEstimate::Add(const std::vector<cv::Point3f> &object,
                       const std::vector<cv::Point2f> &image) {
  const std::optional<std::pair<cv::Vec3d, cv::Vec3d>> pose =
      Pose(object, image);
  if (!pose.has_value()) {
    return false;
  }
  views_.push_back(
      View{.object = object,
           .image = std::vector<cv::Point2d>(image.begin(), image.end()),
           .rvec = pose->first,
           .tvec = pose->second});
  Solve();
  return true;
}

void LensEstimate::Reset(
    const std::vector<
        std::pair<std::vector<cv::Point3f>, std::vector<cv::Point2f>>> &views,
    const CameraLens &seed) {
  views_.clear();
  parameters_ << IntrinsicsOf(seed), Eigen::Vector4d::Zero();
  for (const auto &[object, image] : views) {
    const std::optional<std::pair<cv::Vec3d, cv::Vec3d>> pose =
        Pose(object, image);
    if (!pose.has_value()) continue;
    views_.push_back(
        View{.object = object,
             .image = std::vector<cv::Point2d>(image.begin(), image.end()),
             .rvec = pose->first,
             .tvec = pose->second});
  }
  Solve();
}

void LensEstimate::Solve() {
  // Find the most likely parameters and poses.  That minimizes the squared
  // error of the parameters from the guess, and of each corner from its pixel,
  // each divided by its variance.
  std::vector<std::array<double, 6>> poses;
  for (const View &view : views_) {
    poses.push_back({view.rvec[0], view.rvec[1], view.rvec[2], view.tvec[0],
                     view.tvec[1], view.tvec[2]});
  }
  ceres::Problem problem;
  problem.AddResidualBlock(
      new ceres::NormalPrior(Matrix(prior_.cwiseSqrt()), guess_), nullptr,
      parameters_.data());
  for (size_t i = 0; i < views_.size(); ++i) {
    problem.AddResidualBlock(
        ViewError::Create(board_, views_[i].object, views_[i].image,
                          options_.corner_sigma)
            .release(),
        nullptr, parameters_.data(), poses[i].data());
  }
  ceres::Solver::Options options;
  // Every view adds a pose, but a pose only affects its own view.  This
  // eliminates them first, which leaves a 12x12 system.
  options.linear_solver_type = ceres::DENSE_SCHUR;
  // This almost always starts next to the answer, because only one view is new.
  // So take full steps from the start.  By default, Ceres holds the first ones
  // back, and then it needs more of them.
  options.initial_trust_region_radius = 1e8;
  options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  for (size_t i = 0; i < views_.size(); ++i) {
    views_[i].rvec = cv::Vec3d(poses[i][0], poses[i][1], poses[i][2]);
    views_[i].tvec = cv::Vec3d(poses[i][3], poses[i][4], poses[i][5]);
  }
  Update();
}

void LensEstimate::Update() {
  // Add up the information from the prior and from every view.  Its inverse is
  // the covariance.
  information_ = prior_;
  for (const View &view : views_) {
    information_ += Information(parameters_, view.object, view.rvec, view.tvec);
  }
  covariance_ = information_.inverse();

  // Find the ray through the center of each grid cell, and how the pixel it
  // lands on moves with the intrinsics.  Measure() turns that into an
  // uncertainty.
  using Jet = ceres::Jet<double, 8>;
  std::array<Jet, 8> intrinsics;
  for (int i = 0; i < 8; ++i) intrinsics[i] = Jet(parameters_[i], i);
  grid_jacobian_.resize(2 * options_.grid_x * options_.grid_y, 8);
  int row = 0;
  for (int y = 0; y < options_.grid_y; ++y) {
    for (int x = 0; x < options_.grid_x; ++x) {
      const Eigen::Vector3d ray =
          RayOrEdge({(x + 0.5) * image_size_.width / options_.grid_x,
                     (y + 0.5) * image_size_.height / options_.grid_y});
      Jet xd, yd;
      Distort(calibration::DistortionModel::KANNALA_BRANDT, &intrinsics[4],
              Jet(ray.x() / ray.z()), Jet(ray.y() / ray.z()), &xd, &yd);
      grid_jacobian_.row(row++) = (intrinsics[0] * xd + intrinsics[2]).v;
      grid_jacobian_.row(row++) = (intrinsics[1] * yd + intrinsics[3]).v;
    }
  }
  mean_uncertainty_ = Measure(covariance_, 1.0);
  worst_uncertainty_ = Measure(covariance_, options_.worst_share);
}

double LensEstimate::Measure(const Matrix &covariance, double share) const {
  // To first order, a change of dp in the intrinsics moves the pixel by J dp.
  // So the covariance of the pixel is J * covariance * J^T.  This is equation
  // 29 in the paper's supplement.  The trace of that is var(x) + var(y).
  //
  // The bend doesn't change where the lens puts a ray, so this only needs the
  // intrinsics' block of the covariance.  That already includes how much not
  // knowing the bend makes us unsure of them.
  const Eigen::Matrix<double, 8, 8> intrinsics =
      covariance.topLeftCorner<8, 8>();
  const int cells = grid_jacobian_.rows() / 2;
  std::vector<double> map(cells);
  for (int c = 0; c < cells; ++c) {
    const Eigen::Matrix<double, 2, 8> J = grid_jacobian_.middleRows<2>(2 * c);
    map[c] = std::sqrt((J * intrinsics * J.transpose()).trace());
  }
  // Average the largest `count` cells.
  const int count = std::clamp<int>(cells * share, 1, cells);
  std::nth_element(map.begin(), map.begin() + (count - 1), map.end(),
                   std::greater<double>());
  return std::accumulate(map.begin(), map.begin() + count, 0.0) / count;
}

std::vector<double> LensEstimate::UncertaintyMap() const {
  const Eigen::Matrix<double, 8, 8> intrinsics =
      covariance_.topLeftCorner<8, 8>();
  std::vector<double> map;
  for (int c = 0; c < grid_jacobian_.rows() / 2; ++c) {
    const Eigen::Matrix<double, 2, 8> J = grid_jacobian_.middleRows<2>(2 * c);
    map.push_back(std::sqrt((J * intrinsics * J.transpose()).trace()));
  }
  return map;
}

double LensEstimate::MeanUncertainty() const { return mean_uncertainty_; }

double LensEstimate::WorstUncertainty() const {
  return Measure(covariance_, 0.1);
}

double LensEstimate::Newness(const std::vector<cv::Point2f> &image) const {
  // Divide the image into a coarse grid.  A cell that n earlier views had a
  // corner in scores 1 / (1 + n).  The result is the mean score of the cells
  // that this view is in.
  //
  // The uncertainty can't tell us this.  The model is the same all the way
  // around the lens, so a view in one corner of the image makes the model just
  // as sure about the other corners.  Real lenses aren't perfectly symmetric,
  // so we want views everywhere.
  constexpr int kColumns = 8, kRows = 5;
  using Cells = std::array<bool, kColumns * kRows>;
  const auto cells = [&](const auto &points) {
    Cells in{};
    for (const auto &p : points) {
      const int x = std::floor(p.x / image_size_.width * kColumns);
      const int y = std::floor(p.y / image_size_.height * kRows);
      if (x >= 0 && x < kColumns && y >= 0 && y < kRows) {
        in[y * kColumns + x] = true;
      }
    }
    return in;
  };
  // How many views have been in each cell.
  std::array<int, kColumns * kRows> views{};
  for (const View &view : views_) {
    const Cells in = cells(view.image);
    for (size_t i = 0; i < in.size(); ++i) views[i] += in[i];
  }
  const Cells in = cells(image);
  double newness = 0;
  int count = 0;
  for (size_t i = 0; i < in.size(); ++i) {
    if (!in[i]) continue;
    newness += 1.0 / (1 + views[i]);
    ++count;
  }
  return count > 0 ? newness / count : 0;
}

LensEstimate::FieldOfView LensEstimate::FieldOfViewDeg() const {
  const double w = image_size_.width, h = image_size_.height;
  const double cx = parameters_[2], cy = parameters_[3];
  // Returns the angle between what two pixels see.
  const auto angle = [&](const Eigen::Vector2d &a, const Eigen::Vector2d &b) {
    return std::acos(std::clamp(RayOrEdge(a).dot(RayOrEdge(b)), -1.0, 1.0)) *
           180.0 / std::numbers::pi;
  };
  return {.horizontal_deg = angle({0, cy}, {w, cy}),
          .vertical_deg = angle({cx, 0}, {cx, h}),
          .diagonal_deg = angle({0, 0}, {w, h})};
}

}  // namespace frc::vision
