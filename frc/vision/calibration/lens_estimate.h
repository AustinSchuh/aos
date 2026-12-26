#ifndef FRC_VISION_CALIBRATION_LENS_ESTIMATE_H_
#define FRC_VISION_CALIBRATION_LENS_ESTIMATE_H_

#include <optional>
#include <utility>
#include <vector>

#include "Eigen/Dense"
#include "opencv2/core.hpp"

#include "frc/vision/calibration/intrinsics_solver.h"
#include "frc/vision/calibration_generated.h"
#include "frc/vision/util/vision_util_lib.h"

namespace frc::vision {

// Estimates a lens while it is being calibrated, and how accurate that estimate
// is.
//
// This finds the most likely Kannala-Brandt intrinsics, given the views of the
// board so far and an initial guess.  It also finds their covariance, which
// predicts how many pixels off the lens model may be in each part of the image.
// A new view of the board is worth capturing if it would shrink that
// uncertainty.
//
// The guess only has to be rough.  It acts as a prior, so there is an estimate
// and a covariance from the first view on, without an earlier calibration.
//
// This follows Peng and Sturm, "Calibration Wizard" (2019),
// https://arxiv.org/abs/1811.03264.  The .cc says which parts, and what is
// different.
//
// Real boards bend a little.  So this also solves for a BoardBend, like
// SolveIntrinsics does.
class LensEstimate {
 public:
  // fx, fy, cx, cy, k1, k2, k3 and k4, as in OpenCV's fisheye module, and then
  // BoardBend's three terms and its stretch.
  using Parameters = Eigen::Matrix<double, 12, 1>;
  using Matrix = Eigen::Matrix<double, 12, 12>;

  struct Options {
    // The standard deviation of a detected corner's x and of its y, in pixels.
    double corner_sigma = 0.25;
    // The standard deviations of the initial guess.  The focal length's is a
    // fraction of the focal length.  The center's is a fraction of the image's
    // width.  The last one applies to each of k1 to k4.
    double focal_sigma = 0.3;
    double center_sigma = 0.05;
    double distortion_sigma = 0.1;
    // The standard deviation of each of the bend's terms, and of the stretch,
    // in millimeters.  The guess is that the board is flat.
    double bend_sigma = 0.5;
    // The uncertainty is evaluated at the center of each cell of a grid over
    // the image.  This is the number of columns and rows.
    int grid_x = 24;
    int grid_y = 18;
    // The fraction of the grid's cells that Objective::kWorst averages over.
    //
    // The image's corners are only about a hundredth of it, so this has to be
    // small for them to matter.  With the worst tenth instead, poses anywhere
    // along the edges score about the same as poses in the corners.
    double worst_share = 0.03;
  };

  // Every view has to be of `board`.  `guess` has to be Kannala-Brandt.
  LensEstimate(const calibration::BoardSpecT &board, const CameraLens &guess,
               cv::Size image_size, const Options &options);
  LensEstimate(const calibration::BoardSpecT &board, const CameraLens &guess,
               cv::Size image_size)
      : LensEstimate(board, guess, image_size, Options{}) {}

  // Returns the estimated lens, which is always Kannala-Brandt.
  CameraLens lens() const;
  // Returns the estimated bend of the board.
  BoardBend bend() const;
  // Returns the direction that the lens sees at `pixel`, in the camera's frame.
  // It has a length of 1.  Returns nullopt if the lens doesn't see anything
  // there.
  std::optional<Eigen::Vector3d> Ray(const Eigen::Vector2d &pixel) const;
  const Parameters &parameters() const { return parameters_; }
  const Matrix &covariance() const { return covariance_; }
  cv::Size image_size() const { return image_size_; }
  const Options &options() const { return options_; }
  int views() const { return views_.size(); }

  // Finds the pose of a board whose `object` points, in meters, are at the
  // pixels `image`, using the estimated lens.  Returns the board to camera
  // (rvec, tvec), or nullopt if no pose in front of the camera fits.
  std::optional<std::pair<cv::Vec3d, cv::Vec3d>> Pose(
      const std::vector<cv::Point3f> &object,
      const std::vector<cv::Point2f> &image) const;

  // Which uncertainty a view should shrink.  kMean is the mean over the whole
  // image.  kWorst is the mean of the worst cells, as many as
  // Options::worst_share says.  That is usually several cells, so that one cell
  // in a corner which no board can reach doesn't decide everything.
  enum class Objective { kMean, kWorst };

  // Returns the fraction by which a view of `object` at the pose (rvec, tvec)
  // would shrink the uncertainty.  0 is no change, and 1 would remove all of
  // it.
  double Gain(const std::vector<cv::Point3f> &object, const cv::Vec3d &rvec,
              const cv::Vec3d &tvec,
              Objective objective = Objective::kMean) const;

  // Adds a view of the board points `object`, in meters, seen at the pixels
  // `image`, and solves again.  Returns false and adds nothing if the view's
  // pose can't be found.
  bool Add(const std::vector<cv::Point3f> &object,
           const std::vector<cv::Point2f> &image);
  // Replaces all of the views with `views`, and solves once.  Each view is the
  // board's points and their pixels, as in Add().  The solve starts from the
  // intrinsics in `seed`, which has to be Kannala-Brandt.  Views whose pose
  // can't be found are left out.
  void Reset(const std::vector<std::pair<std::vector<cv::Point3f>,
                                         std::vector<cv::Point2f>>> &views,
             const CameraLens &seed);

  // Returns the uncertainty in each cell of the grid, in pixels, row by row.
  // It is the standard deviation of where the lens model puts the ray through
  // the cell's center, with x and y combined: sqrt(var(x) + var(y)).
  std::vector<double> UncertaintyMap() const;
  // Returns the mean of UncertaintyMap().
  double MeanUncertainty() const;
  // Returns the mean of the worst tenth of UncertaintyMap().  This doesn't
  // depend on Options::worst_share.
  double WorstUncertainty() const;

  // Scores how much of a view is in parts of the image that earlier views
  // didn't cover.  `image` is the view's corners, in pixels.  Returns 1 if all
  // of it is in new places, and closer to 0 the more views have already been
  // there.
  double Newness(const std::vector<cv::Point2f> &image) const;

  // The angles that the image spans, in degrees, with distortion included.  The
  // horizontal and vertical ones are along the row and column through the
  // optical center (cx, cy).  The diagonal is from the top left corner to the
  // bottom right.
  struct FieldOfView {
    double horizontal_deg;
    double vertical_deg;
    double diagonal_deg;
  };

  FieldOfView FieldOfViewDeg() const;

 private:
  struct View {
    // Where the points would be on a flat board, in meters.
    std::vector<cv::Point3f> object;
    std::vector<cv::Point2d> image;
    cv::Vec3d rvec, tvec;
  };

  // Returns the information matrix, the inverse of the covariance, that one
  // view at (rvec, tvec) gives about the intrinsics.
  Matrix Information(const Parameters &parameters,
                     const std::vector<cv::Point3f> &object,
                     const cv::Vec3d &rvec, const cv::Vec3d &tvec) const;
  // The same as Ray, but where the lens doesn't see anything, this returns a
  // ray at the edge of what a lens can see.
  Eigen::Vector3d RayOrEdge(const Eigen::Vector2d &pixel) const;
  // Finds the most likely intrinsics and poses, starting from the current ones.
  void Solve();
  // Recomputes the covariance and grid_jacobian_ from the current intrinsics
  // and views.
  void Update();
  // Returns the mean uncertainty of the worst `share` of the grid's cells, in
  // pixels, if the intrinsics had this covariance.
  double Measure(const Matrix &covariance, double share) const;

  const calibration::BoardSpecT board_;
  const cv::Size image_size_;
  const Options options_;
  // The initial guess, and the inverse of its covariance.
  Parameters guess_;
  Matrix prior_;
  Parameters parameters_;
  Matrix information_;
  Matrix covariance_;
  // From Measure(), with all of the cells and with the worst ones.  Gain()
  // compares every pose to these.
  double mean_uncertainty_;
  double worst_uncertainty_;
  // How the pixel that each grid cell's ray lands on changes with the
  // intrinsics.  There are 2 rows per cell, x then y, and a column for each of
  // the intrinsics.
  Eigen::MatrixXd grid_jacobian_;
  std::vector<View> views_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_LENS_ESTIMATE_H_
