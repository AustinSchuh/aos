#include "frc/vision/util/corner_matching.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "Eigen/Dense"
#include "opencv2/imgproc.hpp"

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

// Says which point on the board each pixel around a corner sees, by a
// homography.
class HomographyMap {
 public:
  // `to_squares` maps offsets from the corner, in pixels, to squares.  It has
  // to map (0, 0) to (0, 0).
  explicit HomographyMap(const Eigen::Matrix3d &to_squares)
      : linear_(to_squares.topLeftCorner<2, 2>() / to_squares(2, 2)),
        perspective_(to_squares.bottomLeftCorner<1, 2>() / to_squares(2, 2)) {}

  // Returns the point that the pixel at `d` from the corner sees, in squares
  // from the corner.
  Eigen::Vector2d Squares(const Eigen::Vector2d &d) const {
    return linear_ * d / (perspective_.dot(d) + 1);
  }

  // Returns the derivative of Squares.  Its columns are how much the point
  // moves from one pixel to the next, in x and in y.
  Eigen::Matrix2d Slope(const Eigen::Vector2d &d) const {
    // This is the quotient rule.
    return (linear_ - Squares(d) * perspective_) / (perspective_.dot(d) + 1);
  }

 private:
  const Eigen::Matrix2d linear_;
  const Eigen::RowVector2d perspective_;
};

// Converts a matrix from OpenCV to Eigen.
Eigen::Matrix3d ToEigen(const cv::Matx33d &m) {
  return Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(m.val);
}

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

  // Returns what the image should look like (dx, dy) pixels from the corner.
  const auto sample = [&](double dx, double dy) -> std::optional<PrintSample> {
    const Eigen::Vector2d d(dx, dy);
    const Eigen::Vector2d squares = map.Squares(d);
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
    // image: multiply by how much the place on the board changes with dx and
    // dy.
    const Eigen::RowVector2d slope =
        Eigen::RowVector2d(there[1], there[2]) * kPrintPx * map.Slope(d);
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
