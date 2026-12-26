#include "frc/vision/calibration/split_check.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <random>

#include "frc/orin/distortion.h"

namespace frc::vision {
namespace {

// The size of the grid for SplitCheck::map_px.
constexpr int kGridX = 24, kGridY = 16;
// How far apart to call two halves where they don't tell us what the lens does,
// in pixels.
constexpr double kUnknownPx = 20.0;
// The fewest splits that have to be solved to get a result.
constexpr int kLeastSplits = 4;

double RootMeanSquare(const std::vector<double> &values) {
  double sum = 0;
  for (const double v : values) sum += v * v;
  return std::sqrt(sum / values.size());
}

// Returns the 90th percentile of `values`.
double Likely(std::vector<double> values) {
  const size_t nth = std::ceil(0.9 * values.size()) - 1;
  std::nth_element(values.begin(), values.begin() + nth, values.end());
  return values[nth];
}

double StandardDeviation(const std::vector<double> &values) {
  const double mean =
      std::accumulate(values.begin(), values.end(), 0.0) / values.size();
  double sum = 0;
  for (const double v : values) sum += (v - mean) * (v - mean);
  return std::sqrt(sum / (values.size() - 1));
}

// Returns `lens`'s camera matrix, as frc/orin/distortion.h takes it.
apriltag::CameraMatrix GetCameraMatrix(const CameraLens &lens) {
  const cv::Mat &k = lens.camera_matrix;
  return {.fx = k.at<double>(0, 0),
          .cx = k.at<double>(0, 2),
          .fy = k.at<double>(1, 1),
          .cy = k.at<double>(1, 2)};
}

// Returns `lens`'s distortion, as frc/orin/distortion.h takes it.
apriltag::DistCoeffs GetDistCoeffs(const CameraLens &lens) {
  return apriltag::GetDistCoeffs(lens.distortion_model,
                                 lens.dist_coeffs.ptr<double>(),
                                 lens.dist_coeffs.total());
}

}  // namespace

std::vector<double> LensDifference(const CameraLens &a, const CameraLens &b,
                                   cv::Size image_size, int grid_x,
                                   int grid_y) {
  const apriltag::CameraMatrix matrix_a = GetCameraMatrix(a);
  const apriltag::CameraMatrix matrix_b = GetCameraMatrix(b);
  const apriltag::DistCoeffs distortion_a = GetDistCoeffs(a);
  const apriltag::DistCoeffs distortion_b = GetDistCoeffs(b);
  std::vector<double> apart;
  for (int y = 0; y < grid_y; ++y) {
    for (int x = 0; x < grid_x; ++x) {
      const double middle_u = (x + 0.5) * image_size.width / grid_x;
      const double middle_v = (y + 0.5) * image_size.height / grid_y;
      // Find the ray that `a` sees here, by undoing its distortion.
      //
      // Don't use OpenCV for this.  It doesn't say when a Kannala-Brandt lens
      // has no ray at a pixel, and can return one from somewhere else.
      double u = middle_u, v = middle_v;
      if (!apriltag::UnDistort(&u, &v, matrix_a, distortion_a)) {
        apart.push_back(std::numeric_limits<double>::quiet_NaN());
        continue;
      }
      // Find where `b` puts that ray.
      u = (u - matrix_a.cx) / matrix_a.fx * matrix_b.fx + matrix_b.cx;
      v = (v - matrix_a.cy) / matrix_a.fy * matrix_b.fy + matrix_b.cy;
      apriltag::ReDistort(&u, &v, matrix_b, distortion_b);
      apart.push_back(std::hypot(u - middle_u, v - middle_v));
    }
  }
  return apart;
}

std::optional<SplitCheck> CheckBySplitting(
    const calibration::BoardSpecT &board,
    const std::vector<CharucoCapture> &captures, cv::Size image_size,
    const IntrinsicsSolution &solution, int splits,
    const std::atomic<bool> &cancel) {
  // The reprojection error only shows how well a lens fits the corners that it
  // was solved from.  It doesn't show what the captures leave uncertain.
  // Comparing solves from different captures does.
  //
  // Say that a solve from all of the captures is off by sigma.  A solve's error
  // goes down with the square root of the number of captures, so each half is
  // off by sqrt(2) * sigma.  The halves don't share any captures, so their
  // errors are independent, and the difference between them is another sqrt(2)
  // times bigger:
  //
  //   difference = sqrt(2) * sqrt(2) * sigma = 2 * sigma
  //
  // So half of the difference tells us sigma.  With few captures, this comes
  // out too big, because half of them miss more of what all of them cover.
  if (static_cast<int>(captures.size()) < kLeastToSplit) return std::nullopt;
  SolveOptions options;
  options.model = solution.lens.distortion_model;
  options.threads = 1;
  options.log = false;
  SplitCheck check;
  check.captures = captures.size();
  check.grid_x = kGridX;
  check.grid_y = kGridY;
  // `cells` has the errors from each split, for each cell of the grid.  `means`
  // and `worsts` have the RMS errors of each split, over the whole grid and
  // over its worst tenth.  `bends` and `stretches` have one value for each
  // half.
  std::vector<std::vector<double>> cells(kGridX * kGridY);
  std::vector<double> means, worsts, bends, stretches;
  // Always use the same random splits, so that the result only changes when
  // there are new captures.
  std::mt19937 random(1);
  std::vector<int> order(captures.size());
  std::iota(order.begin(), order.end(), 0);
  for (int split = 0; split < splits; ++split) {
    std::shuffle(order.begin(), order.end(), random);
    std::vector<IntrinsicsSolution> halves;
    for (int half = 0; half < 2; ++half) {
      if (cancel) return std::nullopt;
      std::vector<CharucoCapture> some;
      for (size_t i = half; i < order.size(); i += 2) {
        some.push_back(captures[order[i]]);
      }
      aos::Result<IntrinsicsSolution> solved =
          SolveIntrinsics(board, some, image_size, solution.lens, options);
      if (solved.has_value()) halves.push_back(*std::move(solved));
    }
    if (halves.size() != 2) continue;
    std::vector<double> apart = LensDifference(halves[0].lens, halves[1].lens,
                                               image_size, kGridX, kGridY);
    // A half may have no ray here, or the two may be wildly different.  That
    // happens past where their captures reach.  All we can say is that we don't
    // know what the lens does there.
    for (double &d : apart) {
      d = std::isfinite(d) ? std::min(d, kUnknownPx) : kUnknownPx;
    }
    ++check.splits;
    // The difference is twice the error.  See the top of this function.
    for (double &d : apart) d /= 2;
    for (size_t i = 0; i < apart.size(); ++i) cells[i].push_back(apart[i]);
    means.push_back(RootMeanSquare(apart));
    std::sort(apart.begin(), apart.end(), std::greater<double>());
    apart.resize(apart.size() / 10);
    worsts.push_back(RootMeanSquare(apart));
    for (const IntrinsicsSolution &half : halves) {
      bends.push_back(BendDepthMm(board, half.bend));
      if (half.bend.stretch_mm.has_value()) {
        stretches.push_back(*half.bend.stretch_mm);
      }
    }
  }
  if (check.splits < kLeastSplits) return std::nullopt;
  for (std::vector<double> &cell : cells) {
    check.map_px.push_back(Likely(std::move(cell)));
  }
  check.mean_px = Likely(std::move(means));
  check.worst_px = Likely(std::move(worsts));
  // This is the spread of the halves themselves, and not of the difference
  // between two of them.  So it's only sqrt(2) times too big.
  check.bend_sigma_mm = StandardDeviation(bends) / std::sqrt(2);
  if (stretches.size() == bends.size()) {
    check.stretch_sigma_mm = StandardDeviation(stretches) / std::sqrt(2);
  }
  return check;
}

}  // namespace frc::vision
