#ifndef FRC_VISION_CALIBRATION_SPLIT_CHECK_H_
#define FRC_VISION_CALIBRATION_SPLIT_CHECK_H_

#include <atomic>
#include <optional>
#include <vector>

#include "opencv2/core.hpp"

#include "frc/vision/calibration/intrinsics_solver.h"
#include "frc/vision/calibration_generated.h"

namespace frc::vision {

// How accurate a solve probably is, from CheckBySplitting.
//
// The errors in pixels are limits.  9 times in 10, the solve is less far off
// than this.  Its error is about two thirds of this on average.  With few
// captures, these can be up to twice too big.
//
// This can't show an error that every capture shares, like a marker that is the
// wrong size.
struct SplitCheck {
  // How many captures were split, and how many of the splits could be solved.
  int captures = 0;
  int splits = 0;
  // map_px divides the image into a grid of equal cells.  This is how many
  // cells there are across the image, and how many there are down it.
  int grid_x = 0;
  int grid_y = 0;
  // The error at the middle of each cell, in pixels.  Cell (x, y) is
  // map_px[y * grid_x + x], and cell (0, 0) is at the image's upper left.  The
  // error is 10 where the captures don't tell us what the lens does.
  std::vector<float> map_px;
  // The RMS error over all of the cells, in pixels.
  double mean_px = 0;
  // The RMS error over the tenth of the cells with the biggest errors.
  double worst_px = 0;
  // The standard deviations of the board's BendDepthMm and of its
  // BoardBend::stretch_mm.  stretch_sigma_mm is only set if every half could
  // solve for the stretch.
  double bend_sigma_mm = 0;
  std::optional<double> stretch_sigma_mm;
};

// The fewest captures that CheckBySplitting can use.
inline constexpr int kLeastToSplit = 20;

// Measures how accurate `solution` probably is.  `captures` are the ones that
// it was solved from, in images of `image_size`.
//
// This splits the captures into random halves, solves each half alone, and
// compares the two lenses.  It does that `splits` times.  Each solve uses the
// same lens model as `solution`, starts from it, and includes the board's bend.
//
// This takes about as long as 2 * `splits` solves, on one thread.  Set `cancel`
// from another thread to stop it early.
//
// Returns nullopt if it was canceled, if there are fewer than kLeastToSplit
// captures, or if too few of the splits could be solved.
std::optional<SplitCheck> CheckBySplitting(
    const calibration::BoardSpecT &board,
    const std::vector<CharucoCapture> &captures, cv::Size image_size,
    const IntrinsicsSolution &solution, int splits,
    const std::atomic<bool> &cancel);

// Returns how far apart two lenses are, in pixels, over an image of
// `image_size`.  The image is divided into cells, `grid_x` across and `grid_y`
// down, and the results are in the same order as SplitCheck::map_px.
//
// Each result is the distance from the middle of the cell to where `b` puts the
// ray that `a` sees there.  It's NaN if `a` doesn't see a ray there.
std::vector<double> LensDifference(const CameraLens &a, const CameraLens &b,
                                   cv::Size image_size, int grid_x, int grid_y);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_SPLIT_CHECK_H_
