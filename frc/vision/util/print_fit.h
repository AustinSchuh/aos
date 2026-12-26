#ifndef FRC_VISION_UTIL_PRINT_FIT_H_
#define FRC_VISION_UTIL_PRINT_FIT_H_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>

#include "Eigen/Dense"
#include "opencv2/core.hpp"

namespace frc::vision {

// What one image pixel should look like, from a drawing of what's printed
// there.
struct PrintSample {
  // The brightness, from 0 for black to 1 for white.
  double white;
  // How much `white` changes from one image pixel to the next, in x and y.
  double slope_x;
  double slope_y;
  // Which of the four squares around the corner the pixel is in, 0 to 3.
  int square;
  // How much the pixel counts in the fit, from 0 to 1.
  //
  // This must ramp down to 0 over the last pixel at the edge of the patch.
  // Otherwise, a tiny move can add or drop a whole column of pixels at once,
  // and the fit may never converge.
  double weight;
};

struct PrintFitOptions {
  // Give up if the corner moves farther than this from the start, in pixels.
  double farthest;
  // The lowest correlation between the drawing and the image to accept.  1 is a
  // perfect match.
  double least_likeness;
  // The fit has converged when a step is shorter than this, in pixels.
  double close = 0.01;
  // Give up after this many steps.
  int most_steps = 20;
  // Give up if white is less than this much brighter than black, in gray
  // levels.
  double least_contrast = 8.0;
};

struct PrintFit {
  // Where the corner is in the image, in pixels.
  cv::Point2d corner;
  // The correlation between the drawing and the image there.
  double likeness;
};

// Locates a corner in `gray`, a one channel image, by sliding a drawing of what
// surrounds the corner until it matches the image.
//
// The image is modeled as the drawing, with some lighting applied:
//
//   image(p) = contrast * drawing(p - corner) + black + gradient . (p - corner)
//
// This solves for the corner and the lighting (contrast, black and gradient)
// together, by weighted least squares.  The corner is the only nonlinear part,
// so it takes a few Gauss-Newton steps.
//
// The search begins at `start`, and uses the pixels within `half_width` and
// `half_height` of the corner.  `sample(pixel, d)` returns what the drawing
// looks like at the cv::Point `pixel`, or nullopt to ignore that pixel.  The
// Eigen::Vector2d `d` is how far the pixel's middle is from the corner, in
// pixels.
//
// Returns nullopt if the drawing doesn't match.
template <typename Sample>
std::optional<PrintFit> FitPrint(const cv::Mat &gray, cv::Point2d start,
                                 double half_width, double half_height,
                                 const PrintFitOptions &options,
                                 Sample &&sample) {
  // Each step solves for how far the corner is from the current estimate,
  // `move`. For a small move, the drawing changes in proportion to its slope:
  //
  //   drawing(p - corner - move) = drawing(p - corner) - move . slope
  //
  // Putting that into the model, each pixel gives one equation:
  //
  //   image = contrast * (white - move . slope) + black + gradient . (dx, dy)
  //
  // This is linear if contrast * move is solved for as one unknown.  So it's a
  // linear least squares problem, with 6 unknowns and one equation per pixel.
  // Afterwards, dividing by the contrast gives the move.
  //
  // The slope is only accurate near the current estimate, so this repeats from
  // the new one until the move is tiny.

  // The terms of each pixel's equation, and the unknown which each multiplies.
  enum {
    kSlopeX,  // -contrast * move.x
    kSlopeY,  // -contrast * move.y
    kWhite,   // contrast
    kOne,     // black
    kAcross,  // gradient.x * half_width
    kDown,    // gradient.y * half_height
    // The image is the other side of the equation.  Treating it as one more
    // term means that `sums` below holds both sides of the normal equations.
    kImage,
    kAll
  };
  constexpr int kTerms = kImage;
  cv::Point2d corner = start;
  for (int step = 0; step < options.most_steps; ++step) {
    // Find the pixels to use, the ones with their middles in the box around the
    // corner.
    const int left =
        std::max(0, static_cast<int>(std::ceil(corner.x - half_width - 0.5)));
    const int top =
        std::max(0, static_cast<int>(std::ceil(corner.y - half_height - 0.5)));
    const int right =
        std::min(gray.cols - 1,
                 static_cast<int>(std::floor(corner.x + half_width - 0.5)));
    const int bottom =
        std::min(gray.rows - 1,
                 static_cast<int>(std::floor(corner.y + half_height - 0.5)));
    // Add up the equations.  sums[i][j] is the weighted sum of term i times
    // term j, over all of the pixels.  It's symmetric, so only j >= i is filled
    // in.
    std::array<std::array<double, kAll>, kAll> sums{};
    // The total weight in each of the four squares, and in all of them.
    std::array<double, 4> squares{};
    double total = 0;
    for (int y = top; y <= bottom; ++y) {
      const uint8_t *row = gray.ptr<uint8_t>(y);
      // The middle of pixel (x, y) is at (x + 0.5, y + 0.5).
      const double dy = y + 0.5 - corner.y;
      for (int x = left; x <= right; ++x) {
        const double dx = x + 0.5 - corner.x;
        const std::optional<PrintSample> print =
            sample(cv::Point(x, y), Eigen::Vector2d(dx, dy));
        if (!print.has_value()) continue;
        const std::array<double, kAll> terms = {print->slope_x,
                                                print->slope_y,
                                                print->white,
                                                1.0,
                                                dx / half_width,
                                                dy / half_height,
                                                static_cast<double>(row[x])};
        for (int i = 0; i < kAll; ++i) {
          const double weighted = print->weight * terms[i];
          for (int j = i; j < kAll; ++j) sums[i][j] += weighted * terms[j];
        }
        squares[print->square] += print->weight;
        total += print->weight;
      }
    }
    // Some of all four squares has to be visible.  Otherwise the drawing could
    // slide along an edge and still match.
    constexpr double kFewest = 40;
    constexpr double kLeastOfASquare = 0.03;
    if (total < kFewest || *std::min_element(squares.begin(), squares.end()) <
                               kLeastOfASquare * total) {
      return std::nullopt;
    }
    // Solve the normal equations, A * fit = b, for the 6 unknowns.
    Eigen::Matrix<double, kTerms, kTerms> A;
    Eigen::Matrix<double, kTerms, 1> b;
    for (int i = 0; i < kTerms; ++i) {
      b[i] = sums[i][kImage];
      for (int j = 0; j < kTerms; ++j) {
        A(i, j) = sums[std::min(i, j)][std::max(i, j)];
      }
    }
    const Eigen::LLT<Eigen::Matrix<double, kTerms, kTerms>> solver(A);
    if (solver.info() != Eigen::Success) return std::nullopt;
    const Eigen::Matrix<double, kTerms, 1> fit = solver.solve(b);
    // Without enough contrast, there's nothing there.  If it's negative, then
    // the image is black where the drawing is white.
    const double contrast = fit[kWhite];
    if (!(contrast >= options.least_contrast)) return std::nullopt;
    // Move the corner.
    cv::Point2d move(-fit[kSlopeX] / contrast, -fit[kSlopeY] / contrast);
    const double length = cv::norm(move);
    // The slopes are only accurate for about a pixel, so limit the step.
    if (length > 1) move *= 1 / length;
    corner += move;
    if (cv::norm(corner - start) > options.farthest) return std::nullopt;
    if (length < options.close) {
      // It has converged.  Check how well the drawing matches the image, by
      // their weighted correlation.  That is their covariance, divided by both
      // of their standard deviations.
      const double white = sums[kWhite][kOne] / total;
      const double image = sums[kOne][kImage] / total;
      const double likeness =
          (sums[kWhite][kImage] / total - white * image) /
          std::sqrt(std::max(
              1e-9, (sums[kWhite][kWhite] / total - white * white) *
                        (sums[kImage][kImage] / total - image * image)));
      if (!(likeness >= options.least_likeness)) return std::nullopt;
      return PrintFit{.corner = corner, .likeness = likeness};
    }
  }
  return std::nullopt;
}

}  // namespace frc::vision

#endif  // FRC_VISION_UTIL_PRINT_FIT_H_
