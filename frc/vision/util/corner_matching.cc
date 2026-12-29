#include "frc/vision/util/corner_matching.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "Eigen/Dense"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "opencv2/imgproc.hpp"

#include "frc/orin/distortion.h"
#include "frc/vision/util/charuco_board.h"
#include "frc/vision/util/print_fit.h"

namespace frc::vision {
namespace {

// The resolution of the drawing of the board, in pixels to a square.  This
// makes each of a marker's bits a whole number of pixels, for most boards.
constexpr int kPrintPx = 56;
// How much the blurred copies of the drawing are blurred.  The first copy's
// standard deviation is kLeastBlur, in the drawing's pixels.  Each copy after
// it is kMoreBlur times as blurry.
constexpr double kLeastBlur = 0.75;
constexpr double kMoreBlur = 1.5;
// How far the patch reaches from the corner in each direction: kReach squares,
// but no more than kMostPx pixels.  It has to be big enough to contain plenty
// of edges, and small enough that lens distortion doesn't curve them.
constexpr double kReach = 0.75;
constexpr double kMostPx = 14.0;
// Roughly how much the lens and sensor blur the image, as a standard deviation
// in pixels.  This doesn't need to be exact.  Blur is the same in every
// direction, so getting it wrong doesn't move the corner.
constexpr double kBlurPx = 0.8;
// The lowest correlation which counts as a match.
constexpr double kLeastAlike = 0.85;
// How far a corner may be from the guess: kFarSquares of a square, plus kFarPx
// pixels.
constexpr double kFarSquares = 0.08;
constexpr double kFarPx = 1.0;
// The fit has converged when a step is shorter than this, in pixels.
constexpr double kClose = 0.01;
// The same, for when the lens is known.  The patch can be bigger then, because
// it's warped by the lens's distortion too.  Bigger than this fits the image
// better, but it doesn't make the lenses from two sessions agree any better.
constexpr double kLensMostPx = 40.0;
constexpr double kLensLeastAlike = 0.8;
constexpr double kLensFarPx = 1.5;
constexpr double kLensClose = 1e-3;

// HomographyMap and LensMap both say which point on the board each pixel around
// a corner sees.  CornerMatcher::Locate can use either one.
//
// We need both because the lens is solved from the corners, so we have to find
// the corners before we know the lens.  FindAll does that with HomographyMap,
// which ignores the lens's distortion.  So its patch has to be small.  Once the
// lens is known, Refine uses LensMap, which includes the distortion.
//
// Their methods take the same arguments, so that Locate can call either one.
// But HomographyMap only uses `d`, and LensMap::Slope only uses `pixel`.

// Maps pixels to the board by a homography.
class HomographyMap {
 public:
  // `to_squares` maps offsets from the corner, in pixels, to squares.  It has
  // to map (0, 0) to (0, 0).
  explicit HomographyMap(const Eigen::Matrix3d &to_squares)
      : linear_(to_squares.topLeftCorner<2, 2>() / to_squares(2, 2)),
        perspective_(to_squares.bottomLeftCorner<1, 2>() / to_squares(2, 2)) {}

  // Returns which point on the board is seen at `pixel`.  `d` is the vector
  // from the corner to the middle of the pixel, in pixels.
  //
  // The result is measured on the board, from the corner.  x is to the right,
  // y is down, and 1 is the width of a square.  So the corner is at (0, 0), and
  // the next corner to its right is at (1, 0).
  Eigen::Vector2d PointOnBoard(cv::Point /*pixel*/,
                               const Eigen::Vector2d &d) const {
    return linear_ * d / (perspective_.dot(d) + 1);
  }

  // Returns the derivative of PointOnBoard.  The first column is how much the
  // result changes from a pixel to the one on its right.  The second is how
  // much it changes to the one below.
  Eigen::Matrix2d Slope(cv::Point pixel, const Eigen::Vector2d &d) const {
    // This is the quotient rule.
    return (linear_ - PointOnBoard(pixel, d) * perspective_) /
           (perspective_.dot(d) + 1);
  }

 private:
  const Eigen::Matrix2d linear_;
  const Eigen::RowVector2d perspective_;
};

// Converts a matrix from OpenCV to Eigen.
Eigen::Matrix3d ToEigen(const cv::Matx33d &m) {
  return Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(m.val);
}

// The same as HomographyMap, but through a lens.
class LensMap {
 public:
  // `to_squares` maps undistorted pixels to the board, in squares.  `corner` is
  // about where the corner is in the image.
  LensMap(const UndistortedPixels &pixels, const Eigen::Matrix3d &to_squares,
          cv::Point2f corner)
      : pixels_(pixels), to_squares_(to_squares), start_(corner.x, corner.y) {
    // Don't use CameraLens::Undistort here.  It isn't as accurate for OpenCV's
    // models, and any difference from `pixels` moves the corner.
    const Eigen::Vector2d u = pixels.Undistort(start_);
    start_squares_ = Board(u);
    start_slope_ = BoardSlope(u) * pixels.Slope(cv::Point(corner.x, corner.y));
  }

  // Returns the slope at the corner.
  const Eigen::Matrix2d &start_slope() const { return start_slope_; }

  // The same as HomographyMap::PointOnBoard.
  Eigen::Vector2d PointOnBoard(cv::Point pixel,
                               const Eigen::Vector2d &d) const {
    // Find what is seen at the pixel, and what is seen at the corner.  The
    // result is the difference.
    //
    // Each step of the fit moves the corner, so get where it is now from `d`.
    // It's never more than a pixel or two from where it started, so use the
    // slope to estimate how far that moved it on the board.
    const Eigen::Vector2d corner =
        Eigen::Vector2d(pixel.x + 0.5, pixel.y + 0.5) - d;
    return Board(pixels_.At(pixel)) - start_squares_ -
           start_slope_ * (corner - start_);
  }

  // The same as HomographyMap::Slope.
  Eigen::Matrix2d Slope(cv::Point pixel, const Eigen::Vector2d & /*d*/) const {
    // This is the chain rule: the pixel's undistorted place changes from one
    // pixel to the next, and the point on the board changes with that.
    return BoardSlope(pixels_.At(pixel)) * pixels_.Slope(pixel);
  }

 private:
  // Returns the point on the board that is seen at `undistorted`, in squares.
  Eigen::Vector2d Board(const Eigen::Vector2d &undistorted) const {
    return (to_squares_ * undistorted.homogeneous()).hnormalized();
  }
  // Returns the derivative of Board.
  Eigen::Matrix2d BoardSlope(const Eigen::Vector2d &undistorted) const {
    const Eigen::Vector3d p = to_squares_ * undistorted.homogeneous();
    // This is the quotient rule.
    return (to_squares_.topLeftCorner<2, 2>() -
            p.hnormalized() * to_squares_.bottomLeftCorner<1, 2>()) /
           p.z();
  }

  const UndistortedPixels &pixels_;
  const Eigen::Matrix3d to_squares_;
  // Where the corner was at the start of the fit, in the image and on the
  // board, and the slope there.
  const Eigen::Vector2d start_;
  Eigen::Vector2d start_squares_;
  Eigen::Matrix2d start_slope_;
};

}  // namespace

struct CornerMatcher::LocateOptions {
  // The farthest that the patch reaches from the corner, in pixels.
  double most_px;
  // How far the corner may be from the guess: this much of a square, plus this
  // many pixels.
  double far_squares;
  double far_px;
  // The lowest correlation which counts as a match.
  double least_likeness;
  // The fit has converged when a step is shorter than this, in pixels.
  double close;
};

std::optional<cv::Matx33d> FitHomography(const std::vector<cv::Point2f> &from,
                                         const std::vector<cv::Point2f> &to) {
  if (from.size() < 4 || from.size() != to.size()) return std::nullopt;
  // This stops at the linear solution.  cv::findHomography goes on to minimize
  // the error in pixels, which takes 100 times as long and only moves a corner
  // by hundredths of a pixel.
  //
  // Center and scale `to`, which keeps the equations well conditioned.
  cv::Point2d middle(0, 0);
  for (const cv::Point2f &p : to) middle += cv::Point2d(p);
  middle *= 1.0 / to.size();
  double spread = 0;
  for (const cv::Point2f &p : to) spread += cv::norm(cv::Point2d(p) - middle);
  spread /= to.size();
  if (!(spread > 1e-6)) return std::nullopt;
  Eigen::Matrix<double, 8, 8> A = Eigen::Matrix<double, 8, 8>::Zero();
  Eigen::Matrix<double, 8, 1> b = Eigen::Matrix<double, 8, 1>::Zero();
  for (size_t k = 0; k < from.size(); ++k) {
    const double x = from[k].x, y = from[k].y;
    const double u = (to[k].x - middle.x) / spread;
    const double v = (to[k].y - middle.y) / spread;
    Eigen::Matrix<double, 2, 8> row;
    row << x, y, 1, 0, 0, 0, -u * x, -u * y, 0, 0, 0, x, y, 1, -v * x, -v * y;
    A.noalias() += row.transpose() * row;
    b.noalias() += row.transpose() * Eigen::Vector2d(u, v);
  }
  const Eigen::LDLT<Eigen::Matrix<double, 8, 8>> solver(A);
  // If the points are all on a line, there is more than one solution.
  if (solver.info() != Eigen::Success ||
      !(solver.vectorD().minCoeff() > 1e-9 * solver.vectorD().maxCoeff())) {
    return std::nullopt;
  }
  const Eigen::Matrix<double, 8, 1> h = solver.solve(b);
  if (!h.allFinite()) return std::nullopt;
  const cv::Matx33d H(h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], 1);
  return cv::Matx33d(spread, 0, middle.x, 0, spread, middle.y, 0, 0, 1) * H;
}

std::optional<cv::Matx33d> FitLocalHomography(const CornersByPlace &corners,
                                              CornerPlace place,
                                              bool exclude_place) {
  std::vector<cv::Point2f> from, to;
  std::array<bool, 5> columns{}, rows{};
  for (int dj = -2; dj <= 2; ++dj) {
    for (int di = -2; di <= 2; ++di) {
      if (exclude_place && di == 0 && dj == 0) continue;
      const auto it = corners.find({place.first + di, place.second + dj});
      if (it == corners.end()) continue;
      from.emplace_back(di, dj);
      to.push_back(it->second);
      columns[di + 2] = rows[dj + 2] = true;
    }
  }
  if (from.size() < 5 || std::count(columns.begin(), columns.end(), true) < 2 ||
      std::count(rows.begin(), rows.end(), true) < 2) {
    return std::nullopt;
  }
  return FitHomography(from, to);
}

UndistortedPixels::UndistortedPixels(const CameraLens &lens,
                                     cv::Size image_size)
    : undistorted_(image_size) {
  // These convert to double if `lens` has floats.
  const cv::Mat_<double> K = lens.camera_matrix, d = lens.dist_coeffs;
  camera_matrix_ = {.fx = K(0, 0), .cx = K(0, 2), .fy = K(1, 1), .cy = K(1, 2)};
  distortion_ = apriltag::GetDistCoeffs(lens.distortion_model, d.ptr<double>(),
                                        d.total());
  InvertRadius(image_size);

  // Locating corners reads the same pixels again and again: in each step of a
  // fit, for corners next to each other, and in every image.  So undistort
  // every pixel in the image once here, and look it up after that.
  const double fx = camera_matrix_.fx, cx = camera_matrix_.cx;
  const double fy = camera_matrix_.fy, cy = camera_matrix_.cy;
  const Eigen::ArrayXd across =
      (Eigen::ArrayXd::LinSpaced(image_size.width, 0.5,
                                 image_size.width - 0.5) -
       cx) /
      fx;
  Eigen::ArrayXd x, y;
  for (int row = 0; row < image_size.height; ++row) {
    x = across;
    y.setConstant(image_size.width, (row + 0.5 - cy) / fy);
    Undistort(&x, &y);
    Eigen::Map<Eigen::Array2Xf> out(undistorted_[row]->val, 2,
                                    image_size.width);
    out.row(0) = (x * fx + cx).cast<float>();
    out.row(1) = (y * fy + cy).cast<float>();
  }
}

void UndistortedPixels::InvertRadius(cv::Size image_size) {
  // Returns the distorted radius of a ray at the angle `theta` from the axis.
  const auto distort = [this](double theta) {
    switch (distortion_.model) {
      case calibration::DistortionModel::KANNALA_BRANDT:
        return apriltag::KannalaBrandtThetaD(distortion_, theta);
      case calibration::DistortionModel::OPENCV:
      case calibration::DistortionModel::OPENCV_RATIONAL: {
        const double r = std::tan(theta);
        return r * apriltag::RadialModel(distortion_).Factor(r * r);
      }
    }
    ABSL_LOG(FATAL) << "Unknown distortion model "
                    << static_cast<int>(distortion_.model);
  };

  // The table is linear in the square of the radius, so that reading it doesn't
  // take a square root.  Between elements, linear interpolation is off by less
  // than 1e-5 pixels, unless the lens folds.  The table goes a little past the
  // farthest corner of the image, because the tangential terms can move a point
  // outward.
  constexpr int kSize = 8192;
  const double fx = camera_matrix_.fx, cx = camera_matrix_.cx;
  const double fy = camera_matrix_.fy, cy = camera_matrix_.cy;
  const double farthest =
      1.05 * std::hypot(std::max(cx, image_size.width - cx) / fx,
                        std::max(cy, image_size.height - cy) / fy);
  shrink_per_square_ = (kSize - 1) / (farthest * farthest);
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  shrink_.setConstant(kSize, kNaN);
  // Nothing is distorted at the axis.
  shrink_[0] = 1;

  // Walk outward from the axis in small steps, for as long as the distorted
  // radius keeps growing.  When it stops growing, that's the fold.  Going past
  // it could find a second, wrong angle for the same radius.
  constexpr double kStep = 1e-3;
  double low = 0, high = 0, reached = 0;
  for (int i = 1; i < kSize - 1; ++i) {
    const double radius = std::sqrt(i / shrink_per_square_);
    while (reached < radius) {
      const double next = distort(high + kStep);
      if (!(next > reached) || high + kStep >= M_PI / 2) {
        // Right before the fold, the table changes too fast to interpolate.
        // Drop the last few elements, which cover a pixel or two.
        shrink_.segment(std::max(0, i - 12), std::min(12, i)) = kNaN;
        return;
      }
      low = high;
      high += kStep;
      reached = next;
    }
    // The angle is between `low` and `high`.  Bisect to find it.  Newton's
    // method would take fewer steps, but it can jump over the fold.
    double below = low, above = high;
    while (above - below > 1e-10) {
      const double middle = (below + above) / 2;
      (distort(middle) < radius ? below : above) = middle;
    }
    shrink_[i] = radius / std::tan(above);
  }
}

void UndistortedPixels::Undistort(Eigen::ArrayXd *x, Eigen::ArrayXd *y) const {
  // Without the tangential terms, distortion only scales the point by a
  // function of its radius, and shrink_ has that.  Kannala-Brandt doesn't have
  // those terms, so it's done in one pass.
  //
  // OpenCV's models do.  They are tiny, but where they move the point depends
  // on the undistorted point.  So each pass uses the last one's answer to
  // remove them.  For the lenses we have, that makes the error at least 20
  // times smaller each time, and 4 passes get it below 1e-4 pixels.
  const bool tangential = distortion_.p1 != 0 || distortion_.p2 != 0;
  const int passes = tangential ? 4 : 1;
  const Eigen::ArrayXd distorted_x = *x, distorted_y = *y;
  Eigen::ArrayXd at(x->size()), shrink(x->size());
  for (int pass = 0; pass < passes; ++pass) {
    if (pass > 0) {
      for (Eigen::Index i = 0; i < x->size(); ++i) {
        double dx, dy;
        apriltag::TangentialShift(distortion_, (*x)[i], (*y)[i], &dx, &dy);
        (*x)[i] = distorted_x[i] - dx;
        (*y)[i] = distorted_y[i] - dy;
      }
    }
    at = (x->square() + y->square()) * shrink_per_square_;
    // Looking up the table is the only part of this which isn't vectorized.
    const double last = shrink_.size() - 2;
    for (Eigen::Index i = 0; i < x->size(); ++i) {
      // In this order, std::min returns `last` for NaN.  The table is NaN after
      // `last`, so the result is NaN again.
      const double where = std::min(last, at[i]);
      const int before = static_cast<int>(where);
      shrink[i] = shrink_[before] +
                  (where - before) * (shrink_[before + 1] - shrink_[before]);
    }
    shrink = shrink.inverse();
    *x *= shrink;
    *y *= shrink;
  }
}

Eigen::Vector2d UndistortedPixels::Undistort(
    const Eigen::Vector2d &point) const {
  const double fx = camera_matrix_.fx, cx = camera_matrix_.cx;
  const double fy = camera_matrix_.fy, cy = camera_matrix_.cy;
  Eigen::ArrayXd x = Eigen::ArrayXd::Constant(1, (point.x() - cx) / fx);
  Eigen::ArrayXd y = Eigen::ArrayXd::Constant(1, (point.y() - cy) / fy);
  Undistort(&x, &y);
  return {x[0] * fx + cx, y[0] * fy + cy};
}

Eigen::Vector2d UndistortedPixels::At(cv::Point pixel) const {
  const cv::Vec2f &at = undistorted_(pixel);
  return {at[0], at[1]};
}

Eigen::Matrix2d UndistortedPixels::Slope(cv::Point pixel) const {
  // Use half the difference between the pixels on both sides.  At the edges of
  // the image, use the slope one pixel in.
  const int x = std::clamp(pixel.x, 1, undistorted_.cols - 2);
  const int y = std::clamp(pixel.y, 1, undistorted_.rows - 2);
  Eigen::Matrix2d slope;
  slope << At({x + 1, y}) - At({x - 1, y}), At({x, y + 1}) - At({x, y - 1});
  return slope / 2;
}

CornerMatcher::CornerMatcher(const calibration::BoardSpecT &board)
    : nx_(board.squares_x - 1),
      ny_(board.squares_y - 1),
      print_(DrawBoard(board, kPrintPx)),
      blurred_(std::make_unique<std::array<Blurred, kBlurs>>()) {
  const int bits = BoardDictionary(board)->markerSize;
  marker_reach_ =
      board.marker_length / board.square_length / 2 * bits / (bits + 2);
}

const cv::Mat &CornerMatcher::BlurredPrint(double sigma) const {
  const int level = std::clamp<int>(
      std::lround(std::log(sigma / kLeastBlur) / std::log(kMoreBlur)), 0,
      kBlurs - 1);
  Blurred &blurred = (*blurred_)[level];
  std::call_once(blurred.once, [&]() {
    cv::Mat print, across, down;
    print_.convertTo(print, CV_32F, 1.0 / 255);
    cv::GaussianBlur(print, print, cv::Size(0, 0),
                     kLeastBlur * std::pow(kMoreBlur, level));
    cv::Sobel(print, across, CV_32F, 1, 0, 1, 0.5);
    cv::Sobel(print, down, CV_32F, 0, 1, 1, 0.5);
    cv::merge(std::vector<cv::Mat>{print, across, down}, blurred.print);
  });
  return blurred.print;
}

template <typename Map>
std::optional<CornerMatcher::Match> CornerMatcher::Locate(
    const cv::Mat &gray, int id, cv::Point2f at, const Eigen::Matrix2d &sides,
    const Map &map, const LocateOptions &options) const {
  const double across_px = sides.col(0).norm(), down_px = sides.col(1).norm();
  const double shorter = std::min(across_px, down_px);
  const double longer = std::max(across_px, down_px);
  // The area of a square in the image, in pixels.
  const double area = std::abs(sides.determinant());
  if (!(shorter >= 5) || !(area > 0.2 * shorter * longer)) {
    return std::nullopt;
  }
  const double reach = std::min(kReach, options.most_px / longer);
  // Half the size of the box around the patch in the image, in pixels.
  const Eigen::Vector2d box = reach * sides.cwiseAbs().rowwise().sum();

  // Use the drawing which is about as blurry as the image.  It's blurred flat,
  // which isn't quite what the camera sees when the board is tilted.  But the
  // blur is still symmetric, so it doesn't move the corner.
  const cv::Mat &print = BlurredPrint(kBlurPx * kPrintPx / std::sqrt(area));
  const double corner_x = (id % nx_ + 1) * kPrintPx - 0.5;
  const double corner_y = (id / nx_ + 1) * kPrintPx - 0.5;

  // Returns what `pixel` should look like, `d` from the corner.
  const auto sample =
      [&](cv::Point pixel,
          const Eigen::Vector2d &d) -> std::optional<PrintSample> {
    const Eigen::Vector2d squares = map.PointOnBoard(pixel, d);
    // The distance to the edge of the patch, in image pixels.
    const double inside = std::min((reach - std::abs(squares.x())) * across_px,
                                   (reach - std::abs(squares.y())) * down_px);
    if (!(inside > 0)) return std::nullopt;
    // The matching point in the drawing.
    const double px = corner_x + squares.x() * kPrintPx;
    const double py = corner_y + squares.y() * kPrintPx;
    const int x = static_cast<int>(px), y = static_cast<int>(py);
    if (!(px >= 0 && py >= 0 && x + 1 < print.cols && y + 1 < print.rows)) {
      return std::nullopt;
    }
    // Interpolate between the drawing's 4 nearest pixels.
    const float fx = px - x, fy = py - y;
    const cv::Vec3f *top = print.ptr<cv::Vec3f>(y) + x;
    const cv::Vec3f *bottom = print.ptr<cv::Vec3f>(y + 1) + x;
    const cv::Vec3f there = (1 - fy) * ((1 - fx) * top[0] + fx * top[1]) +
                            fy * ((1 - fx) * bottom[0] + fx * bottom[1]);
    // there[1] and there[2] are the drawing's gradients, per pixel of the
    // drawing.  The chain rule turns them into gradients per pixel of the
    // image: multiply by how much the place on the board changes from one to
    // the next.
    const Eigen::RowVector2d slope =
        Eigen::RowVector2d(there[1], there[2]) * kPrintPx * map.Slope(pixel, d);
    return PrintSample{.white = there[0],
                       .slope_x = slope.x(),
                       .slope_y = slope.y(),
                       .square = (squares.x() > 0) + 2 * (squares.y() > 0),
                       .weight = std::min(1.0, inside)};
  };
  const std::optional<PrintFit> fit =
      FitPrint(gray, at, box.x(), box.y(),
               {.farthest = options.far_squares * shorter + options.far_px,
                .least_likeness = options.least_likeness,
                .close = options.close},
               sample);
  if (!fit.has_value()) return std::nullopt;
  return Match{.corner = fit->corner, .likeness = fit->likeness};
}

std::optional<CornerMatcher::Match> CornerMatcher::Find(
    const cv::Mat &gray, int id, cv::Point2f at,
    const cv::Matx33d &squares_to_image) const {
  if (std::abs(squares_to_image(2, 2)) < 1e-9) return std::nullopt;
  // Remove the translation, so that (0, 0) maps to (0, 0).
  Eigen::Matrix3d H = ToEigen(squares_to_image) / squares_to_image(2, 2);
  const Eigen::Vector2d there = H.topRightCorner<2, 1>();
  H.topRows<2>() -= there * H.row(2);
  return Locate(gray, id, at, H.topLeftCorner<2, 2>(),
                HomographyMap(H.inverse()),
                {.most_px = kMostPx,
                 .far_squares = kFarSquares,
                 .far_px = kFarPx,
                 .least_likeness = kLeastAlike,
                 .close = kClose});
}

std::optional<CornerMatcher::Match> CornerMatcher::Find(
    const cv::Mat &gray, int id, cv::Point2f at,
    const cv::Matx33d &squares_to_undistorted,
    const UndistortedPixels &pixels) const {
  ABSL_CHECK(gray.size() == pixels.image_size());
  const Eigen::Matrix3d H = ToEigen(squares_to_undistorted);
  if (std::abs(H(2, 2)) < 1e-9 || std::abs(H.determinant()) < 1e-12) {
    return std::nullopt;
  }
  const LensMap map(pixels, H.inverse(), at);
  // The slope is how many squares a pixel is.  Its inverse is how many pixels a
  // square is, so its columns are the square's sides.
  return Locate(gray, id, at, map.start_slope().inverse(), map,
                {.most_px = kLensMostPx,
                 .far_squares = 0,
                 .far_px = kLensFarPx,
                 .least_likeness = kLensLeastAlike,
                 .close = kLensClose});
}

CharucoCapture CornerMatcher::FindAll(const cv::Mat &gray,
                                      const CharucoCapture &detected) const {
  // `known` holds every corner found so far.  It starts with the detected
  // corners, and then grows outward by one square in each round.
  //
  // Each round predicts where to look from all of `known`, including the
  // corners that the last round found.  So a prediction is never more than a
  // square past a corner that was found.
  //
  // The errors in the predictions don't add up from round to round.  A
  // prediction is only where Find() starts.  What goes into `known` is where
  // Find() located the corner in the image.
  CornersByPlace known;
  for (size_t k = 0; k < detected.ids.size(); ++k) {
    const int id = detected.ids[k];
    known[{id % nx_, id / nx_}] = detected.corners[k];
  }
  // Looks for the corner at each of `places`, and returns the ones it finds.
  // These run in parallel, so they all use `known` as it is now, and not the
  // corners that the others find.
  const auto find = [&](const std::set<CornerPlace> &places) {
    const std::vector<CornerPlace> all(places.begin(), places.end());
    std::vector<std::optional<cv::Point2f>> found(all.size());
    cv::parallel_for_(cv::Range(0, all.size()), [&](const cv::Range &range) {
      for (int k = range.start; k < range.end; ++k) {
        const std::optional<cv::Matx33d> by =
            FitLocalHomography(known, all[k], /*exclude_place=*/false);
        if (!by.has_value()) continue;
        const cv::Point2f there((*by)(0, 2) / (*by)(2, 2),
                                (*by)(1, 2) / (*by)(2, 2));
        // Start from where it was detected, if it was, or where its neighbors
        // say it should be.
        const auto it = known.find(all[k]);
        const std::optional<Match> match =
            Find(gray, all[k].second * nx_ + all[k].first,
                 it != known.end() ? it->second : there, *by);
        if (match.has_value()) found[k] = match->corner;
      }
    });
    CornersByPlace result;
    for (size_t k = 0; k < all.size(); ++k) {
      if (found[k].has_value()) result[all[k]] = *found[k];
    }
    return result;
  };
  // Locate the detected corners again, and drop the ones that don't match the
  // image.  The rounds below build on these.
  std::set<CornerPlace> places;
  for (const auto &[place, p] : known) places.insert(place);
  known = find(places);
  // In each round, look at the places next to the corners that the last round
  // found.  If a place failed before, but there is a new corner next to it,
  // this tries it again.  Stop when a round doesn't find anything.
  CornersByPlace added = known;
  while (!added.empty()) {
    places.clear();
    for (const auto &[place, p] : added) {
      for (int dj = -1; dj <= 1; ++dj) {
        for (int di = -1; di <= 1; ++di) {
          const CornerPlace beside(place.first + di, place.second + dj);
          if (beside.first >= 0 && beside.second >= 0 && beside.first < nx_ &&
              beside.second < ny_ && !known.contains(beside)) {
            places.insert(beside);
          }
        }
      }
    }
    added = find(places);
    known.insert(added.begin(), added.end());
  }
  std::map<int, cv::Point2f> in_order;
  for (const auto &[place, p] : known) {
    in_order[place.second * nx_ + place.first] = p;
  }
  CharucoCapture result;
  for (const auto &[id, p] : in_order) {
    result.ids.push_back(id);
    result.corners.push_back(p);
  }
  return result;
}

CharucoCapture CornerMatcher::Refine(const cv::Mat &gray,
                                     const CharucoCapture &capture,
                                     const UndistortedPixels &pixels) const {
  // Find compares the pixels around a corner to a drawing of the board.  So for
  // each pixel, it has to know which point on the board is seen there.  It gets
  // that in two steps:
  //
  //   pixel in the image -> pixel without distortion -> point on the board
  //
  // The first step only depends on the lens, and `pixels` does it.  The second
  // depends on where the board is in this image, and a homography does it.  We
  // fit that here, to the corners that we already have.

  // Undistort the corners, and index them by their column and row on the board.
  CornersByPlace known;
  for (size_t k = 0; k < capture.ids.size(); ++k) {
    const cv::Point2f &corner = capture.corners[k];
    const Eigen::Vector2d undistorted =
        pixels.Undistort(Eigen::Vector2d(corner.x, corner.y));
    known[{capture.ids[k] % nx_, capture.ids[k] / nx_}] =
        cv::Point2f(undistorted.x(), undistorted.y());
  }
  CharucoCapture result;
  for (size_t k = 0; k < capture.ids.size(); ++k) {
    const int id = capture.ids[k];
    // Fit the homography to the undistorted corners near this one.  This only
    // uses the 5x5 corners centered on it, because the real board bends a
    // little.  A piece that small is close to flat, so a homography fits it.
    // Each corner gets its own, which has the tilt of its piece of the board.
    //
    // The corners are a little off, which is why we're locating them again.
    // That hardly matters here.  Find only uses the homography for the board's
    // size, rotation and tilt, and not for where the corner is.
    const std::optional<cv::Matx33d> by = FitLocalHomography(
        known, {id % nx_, id / nx_}, /*exclude_place=*/false);
    if (!by.has_value()) continue;
    // Locate the corner in the image, starting from where it was.  Drop it if
    // it can't be found.
    const std::optional<Match> match =
        Find(gray, id, capture.corners[k], *by, pixels);
    if (!match.has_value()) continue;
    result.ids.push_back(id);
    result.corners.push_back(match->corner);
  }
  return result;
}

double CornerMatcher::MarkerLikeness(const cv::Mat &gray,
                                     const CharucoCapture &capture) const {
  std::map<int, cv::Point2f> at;
  for (size_t k = 0; k < capture.ids.size(); ++k) {
    at[capture.ids[k]] = capture.corners[k];
  }
  std::vector<double> alike;
  for (const auto &[id, p] : at) {
    if (id % nx_ == nx_ - 1) continue;
    const auto right = at.find(id + 1), below = at.find(id + nx_),
               across = at.find(id + nx_ + 1);
    if (right == at.end() || below == at.end() || across == at.end()) continue;
    const std::optional<cv::Matx33d> H = FitHomography(
        {{-0.5f, -0.5f}, {0.5f, -0.5f}, {-0.5f, 0.5f}, {0.5f, 0.5f}},
        {p, right->second, below->second, across->second});
    if (!H.has_value()) continue;
    // Compare a grid of points inside the marker, without its black border,
    // which is the same for every marker.  This keeps the sums it takes to get
    // the correlation between the image and the drawing.
    //
    // The middle of this square in the drawing.
    const double x0 = (id % nx_ + 1.5) * kPrintPx - 0.5;
    const double y0 = (id / nx_ + 1.5) * kPrintPx - 0.5;
    constexpr int kSamples = 10;
    double n = 0, a = 0, b = 0, aa = 0, bb = 0, ab = 0;
    for (int j = 0; j < kSamples; ++j) {
      for (int i = 0; i < kSamples; ++i) {
        const double u = ((i + 0.5) / kSamples * 2 - 1) * marker_reach_;
        const double v = ((j + 0.5) / kSamples * 2 - 1) * marker_reach_;
        const cv::Vec3d q = *H * cv::Vec3d(u, v, 1);
        const int x = std::floor(q[0] / q[2]), y = std::floor(q[1] / q[2]);
        if (x < 0 || y < 0 || x >= gray.cols || y >= gray.rows) continue;
        const double seen = gray.at<uint8_t>(y, x);
        const double printed = print_.at<uint8_t>(
            std::lround(y0 + v * kPrintPx), std::lround(x0 + u * kPrintPx));
        ++n;
        a += seen;
        b += printed;
        aa += seen * seen;
        bb += printed * printed;
        ab += seen * printed;
      }
    }
    // Too much of this square is outside the image.
    if (n < 0.7 * kSamples * kSamples) continue;
    const double va = aa / n - a * a / n / n, vb = bb / n - b * b / n / n;
    // This square is solid black, with no marker in it.
    if (vb < 1) continue;
    alike.push_back((ab / n - a * b / n / n) /
                    std::sqrt(std::max(1.0, va) * vb));
  }
  if (alike.empty()) return 0;
  const auto nth = alike.begin() + alike.size() / 10;
  std::nth_element(alike.begin(), nth, alike.end());
  return *nth;
}

}  // namespace frc::vision
