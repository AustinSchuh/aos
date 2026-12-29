#ifndef FRC_VISION_UTIL_CORNER_MATCHING_H_
#define FRC_VISION_UTIL_CORNER_MATCHING_H_

#include <array>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

#include "Eigen/Dense"
#include "opencv2/core.hpp"

#include "frc/orin/distortion.h"
#include "frc/vision/calibration_generated.h"
#include "frc/vision/util/charuco_board.h"
#include "frc/vision/util/vision_util_lib.h"

namespace frc::vision {

// Fits the homography that maps each point in `from` to the matching point in
// `to`, by linear least squares.  `from` should be a few units around the
// origin, like board squares; it isn't rescaled.
//
// Returns nullopt with fewer than 4 points, or if they are all on a line.
std::optional<cv::Matx33d> FitHomography(const std::vector<cv::Point2f> &from,
                                         const std::vector<cv::Point2f> &to);

// An inner corner's column and row on the board, from 0.
using CornerPlace = std::pair<int, int>;
// Where corners are in the image, in pixels.
using CornersByPlace = std::map<CornerPlace, cv::Point2f>;

// Fits a homography to the 5x5 patch of corners centered on `place`.  It maps
// board squares to image pixels, with `place` as the origin.  So (0, 0) maps to
// the corner at `place`, and (1, 0) maps to the next corner to its right.
//
// Lens distortion curves the board, so one homography can't fit all of it.  In
// a patch this small the curve is negligible, so this doesn't need to know the
// lens.
//
// Corners in the patch that aren't in `corners` are skipped.  `exclude_place`
// skips the center one too.  Use it to predict a corner from only its
// neighbors, to check where that corner was detected.
//
// Returns nullopt with fewer than 5 corners, or if they are all in one row or
// column.
std::optional<cv::Matx33d> FitLocalHomography(const CornersByPlace &corners,
                                              CornerPlace place,
                                              bool exclude_place);

// Where each pixel of an image would be without the lens's distortion.
//
// This takes a while to make, so make one for each lens, and share it between
// images.
//
// Some lens models fold over: past some angle from the optical axis, the image
// of a point moves back toward the middle.  This only uses angles before the
// fold, and less than 90 degrees.  Where a pixel doesn't see any of those, the
// place is NaN.
class UndistortedPixels {
 public:
  UndistortedPixels(const CameraLens &lens, cv::Size image_size);

  cv::Size image_size() const { return undistorted_.size(); }

  // Returns where `point`, a place in the image, would be.  Both are in pixels
  // from the upper left corner of the image.
  Eigen::Vector2d Undistort(const Eigen::Vector2d &point) const;

  // Returns where the middle of `pixel` would be, in pixels.
  Eigen::Vector2d At(cv::Point pixel) const;
  // Returns the derivative of At.  Its columns are how much At changes from one
  // pixel to the next, in x and in y.
  Eigen::Matrix2d Slope(cv::Point pixel) const;

 private:
  // Fills in shrink_, for an image of this size.
  void InvertRadius(cv::Size image_size);
  // Undistorts the points (x[i], y[i]) in place.  They're normalized: (0, 0) is
  // the optical axis, and 1 is a focal length.
  void Undistort(Eigen::ArrayXd *x, Eigen::ArrayXd *y) const;

  apriltag::CameraMatrix camera_matrix_;
  apriltag::DistCoeffs distortion_;
  // The distorted radius divided by the undistorted one.  Element i is for a
  // distorted radius of sqrt(i / shrink_per_square_).  It's NaN where no light
  // lands.
  Eigen::ArrayXd shrink_;
  double shrink_per_square_;
  cv::Mat_<cv::Vec2f> undistorted_;
};

// Locates a ChArUco board's inner corners by template matching.
//
// We know what the board looks like, so we can draw the patch around any
// corner.  To locate a corner, we warp its patch the way the camera sees it,
// and then slide the patch until it lines up with the image.
//
// The patch includes parts of the markers next to the corner, not just the
// edges of the squares.  That gives it more to line up when the squares are
// only a few pixels wide, and when part of the patch is outside the image.
//
// Pixel coordinates are measured from the upper left corner of the first pixel.
// See intrinsics in calibration.fbs.
class CornerMatcher {
 public:
  explicit CornerMatcher(const calibration::BoardSpecT &board);

  struct Match {
    cv::Point2f corner;
    // The correlation between the patch and the image.  1 is a perfect match.
    double likeness = 0;
  };

  // Locates corner `id` in `gray`, starting from the guess `at`.
  // `squares_to_image` is the homography around the corner, from
  // FitLocalHomography.  It is only used to warp the patch.  Where it puts the
  // corner is ignored.
  //
  // Returns nullopt if the patch doesn't match the image, or if it only matches
  // too far from `at`.
  std::optional<Match> Find(const cv::Mat &gray, int id, cv::Point2f at,
                            const cv::Matx33d &squares_to_image) const;

  // The same, once the lens is known.  This includes the lens's distortion when
  // it warps the patch, so the corner is more accurate.  It takes about 8 times
  // as long, because it uses a bigger patch.
  //
  // `squares_to_undistorted` is the homography to where the corners would be in
  // the image without the lens's distortion.  `pixels` has to be for images the
  // size of `gray`.
  std::optional<Match> Find(const cv::Mat &gray, int id, cv::Point2f at,
                            const cv::Matx33d &squares_to_undistorted,
                            const UndistortedPixels &pixels) const;

  // Improves the corners detected so far, and finds the ones that were missed.
  //
  // First, each corner in `detected` is located again with Find(), and dropped
  // if that fails.  Then this looks for the neighbors of those corners, then
  // for the neighbors of any it finds, until it finds no more.
  //
  // Returns all of the corners, sorted by id.
  CharucoCapture FindAll(const cv::Mat &gray,
                         const CharucoCapture &detected) const;

  // Locates each of `capture`'s corners again, once the lens is known.  Drops
  // the ones that it can't locate, and returns the rest in the same order.
  //
  // The lens in `pixels` only has to be close.  It sets the shape of what to
  // look for, and not where it is.
  CharucoCapture Refine(const cv::Mat &gray, const CharucoCapture &capture,
                        const UndistortedPixels &pixels) const;

  // Checks that the corners in `capture` have the right ids, by comparing the
  // markers between them to the image.  A checkerboard looks the same when it's
  // shifted by a square or two, so every corner can match with the wrong id.
  // The markers won't match then.
  //
  // Returns the 10th percentile of the markers' correlations.  1 is a perfect
  // match, and shifted ids give about 0.  Returns 0 if no marker has all four
  // of the corners around it.
  double MarkerLikeness(const cv::Mat &gray,
                        const CharucoCapture &capture) const;

 private:
  // How to fit the patch.  This is defined in the .cc.
  struct LocateOptions;
  // Locates corner `id` in `gray`, starting from the guess `at`.  The columns
  // of `sides` are the sides of a square there in the image, across and down,
  // in pixels.
  //
  // `map` says which point on the board each pixel of the patch sees.
  template <typename Map>
  std::optional<Match> Locate(const cv::Mat &gray, int id, cv::Point2f at,
                              const Eigen::Matrix2d &sides, const Map &map,
                              const LocateOptions &options) const;

  // The number of columns and rows of inner corners.
  int nx_, ny_;
  // A drawing of the board, kPrintPx pixels to a square.
  cv::Mat print_;
  // A blurred copy of print_, to match how blurry the image is.
  struct Blurred {
    // Set once `print` is made, which is the first time it's needed.
    std::once_flag once;
    // Three channels of floats: brightness, and its x and y gradients.
    cv::Mat print;
  };
  static constexpr int kBlurs = 8;
  // Returns the copy with the blur nearest to `sigma`, a standard deviation in
  // print_'s pixels.
  const cv::Mat &BlurredPrint(double sigma) const;
  std::unique_ptr<std::array<Blurred, kBlurs>> blurred_;
  // Half the width of a marker without its black border, in squares.
  double marker_reach_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_UTIL_CORNER_MATCHING_H_
