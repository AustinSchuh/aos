#include "frc/vision/calibration/charuco_detector.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>

#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"

#include "frc/vision/util/corner_refinement.h"

namespace frc::vision {
namespace {

// The grey level of `image` around `p`, averaged over a `size` square;
// nullopt off the image.
std::optional<double> Grey(const cv::Mat &gray, cv::Point2f p, int size) {
  const int half = size / 2 + 1;
  if (p.x < half || p.y < half || p.x > gray.cols - 1 - half ||
      p.y > gray.rows - 1 - half) {
    return std::nullopt;
  }
  cv::Mat patch;
  cv::getRectSubPix(gray, cv::Size(size, size), p, patch, CV_32F);
  return cv::mean(patch)[0];
}

}  // namespace

void GrowCharucoCorners(const cv::Ptr<cv::aruco::CharucoBoard> &board,
                        const cv::Mat &image, std::vector<int> &ids,
                        std::vector<cv::Point2f> &corners) {
  const cv::Size squares = board->getChessboardSize();
  const int nx = squares.width - 1, ny = squares.height - 1;
  if (corners.size() < 4) return;
  cv::Mat gray;
  if (image.channels() == 1) {
    gray = image;
  } else {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  }
  // Where each inner corner is, by its place on the board's grid of them:
  // corner (i, j) has id j * nx + i.
  std::map<std::pair<int, int>, cv::Point2f> known;
  for (size_t k = 0; k < ids.size(); ++k) {
    known[{ids[k] % nx, ids[k] / nx}] = corners[k];
  }
  const double margin =
      (1.0 - board->getMarkerLength() / board->getSquareLength()) / 2.0;
  // Which of a corner's two diagonals of squares is the black one alternates
  // corner to corner; which way it starts is found from the corners known.
  // +1: the squares up-left and down-right of (i, j) are black when i + j is
  // even.
  int parity_votes = 0;
  const auto black_diagonal = [&](const cv::Mat &H, int i, int j,
                                  int parity) -> std::optional<bool> {
    // The middles of the four squares around the corner: two solid black, two
    // white with a marker, which is grey on average over a third of a square
    // (a few of its bits).
    std::array<double, 4> g;
    // In the grid's coordinates, where corner (i, j) is at (i, j): up-left,
    // down-right, up-right, down-left.
    const std::array<cv::Point2d, 4> at = {
        cv::Point2d(i - 0.5, j - 0.5), cv::Point2d(i + 0.5, j + 0.5),
        cv::Point2d(i + 0.5, j - 0.5), cv::Point2d(i - 0.5, j + 0.5)};
    std::vector<cv::Point2d> in(at.begin(), at.end()), out;
    in.push_back(cv::Point2d(i, j));
    in.push_back(cv::Point2d(i + 1, j + 1));
    cv::perspectiveTransform(in, out, H);
    const int size = std::max(
        3, static_cast<int>(0.35 * cv::norm(out[5] - out[4]) / std::sqrt(2.0)));
    for (int k = 0; k < 4; ++k) {
      const std::optional<double> v = Grey(gray, out[k], size);
      if (!v.has_value()) return std::nullopt;
      g[k] = *v;
    }
    // Up-left and down-right against the other two: the black pair alike,
    // and both darker than both of the others (whose markers may differ).
    const auto pair = [&](int k0, int k1) {
      return std::pair(std::min(g[k0], g[k1]), std::max(g[k0], g[k1]));
    };
    const auto [a_low, a_high] = pair(0, 1);
    const auto [b_low, b_high] = pair(2, 3);
    std::optional<bool> first_black;
    if (b_low - a_high >= 20 && a_high - a_low < 0.5 * (b_low - a_low)) {
      first_black = true;
    } else if (a_low - b_high >= 20 && b_high - b_low < 0.5 * (a_low - b_low)) {
      first_black = false;
    }
    if (!first_black.has_value()) return std::nullopt;
    if (parity == 0) return *first_black;
    return *first_black == (((i + j) % 2 == 0) == (parity > 0));
  };

  // The corners to try: those next to one known, then only those next to
  // one just found (the rest have the neighbours they had).
  std::set<std::pair<int, int>> frontier;
  const auto add_neighbours = [&](std::pair<int, int> ij) {
    for (const auto &[di, dj] :
         {std::pair(1, 0), std::pair(-1, 0), std::pair(0, 1), std::pair(0, -1)}) {
      const int i = ij.first + di, j = ij.second + dj;
      if (i >= 0 && j >= 0 && i < nx && j < ny && !known.count({i, j})) {
        frontier.insert({i, j});
      }
    }
  };
  for (const auto &[ij, p] : known) add_neighbours(ij);

  struct Candidate {
    std::pair<int, int> ij;
    cv::Mat H;
    cv::Point2f predicted;
    double square;
  };
  for (int pass = 0; pass < 2 * (nx + ny); ++pass) {
    std::vector<std::pair<std::pair<int, int>, cv::Point2f>> added;
    std::vector<Candidate> candidates;
    for (const auto &[i, j] : pass == 0 ? std::set<std::pair<int, int>>{}
                                        : frontier) {
      {
        if (known.count({i, j})) continue;
        // The known corners around it, within two squares.
        std::vector<cv::Point2f> from, to;
        bool beside = false;
        for (int dj = -2; dj <= 2; ++dj) {
          for (int di = -2; di <= 2; ++di) {
            const auto it = known.find({i + di, j + dj});
            if (it == known.end()) continue;
            from.emplace_back(i + di, j + dj);
            to.push_back(it->second);
            if (std::abs(di) + std::abs(dj) == 1) beside = true;
          }
        }
        if (!beside || from.size() < 5) continue;
        // Not all in a line.
        float min_x = from[0].x, max_x = min_x, min_y = from[0].y, max_y = min_y;
        for (const cv::Point2f &f : from) {
          min_x = std::min(min_x, f.x);
          max_x = std::max(max_x, f.x);
          min_y = std::min(min_y, f.y);
          max_y = std::max(max_y, f.y);
        }
        if (max_x - min_x < 1 || max_y - min_y < 1) continue;
        const cv::Mat H = cv::findHomography(from, to, 0);
        if (H.empty()) continue;
        std::vector<cv::Point2d> grid = {
            {static_cast<double>(i), static_cast<double>(j)},
            {i + 1.0, static_cast<double>(j)},
            {static_cast<double>(i), j + 1.0}};
        std::vector<cv::Point2d> image_points;
        cv::perspectiveTransform(grid, image_points, H);
        const cv::Point2f predicted(image_points[0]);
        const double square =
            std::min(cv::norm(image_points[1] - image_points[0]),
                     cv::norm(image_points[2] - image_points[0]));
        // Too small to find a corner in, or too near the edge.
        if (!(square >= 6) || predicted.x < square ||
            predicted.y < square || predicted.x > gray.cols - 1 - square ||
            predicted.y > gray.rows - 1 - square) {
          continue;
        }
        candidates.push_back(
            Candidate{.ij = {i, j}, .H = H, .predicted = predicted,
                      .square = square});
      }
    }
    // Each to the checker corner, staying inside the white margin around the
    // markers, as RefineCharucoCorners does: all at once, since it blurs the
    // image first.
    if (!candidates.empty()) {
      std::vector<cv::Point2f> refined;
      std::vector<double> sizes;
      for (const Candidate &c : candidates) {
        refined.push_back(c.predicted);
        sizes.push_back(c.square);
      }
      std::nth_element(sizes.begin(), sizes.begin() + sizes.size() / 2,
                       sizes.end());
      SaddlePointOptions options;
      options.half_window = std::clamp(
          static_cast<int>(sizes[sizes.size() / 2] * margin * 0.9), 2, 8);
      options.blur_sigma = std::clamp(0.45 * options.half_window, 0.8, 2.0);
      RefineSaddlePoints(gray, refined, options);
      for (size_t k = 0; k < candidates.size(); ++k) {
        const Candidate &c = candidates[k];
        // A marker's corner is 0.18 of a square away; a checker corner found
        // stays close to where the grid says.
        if (cv::norm(refined[k] - c.predicted) > 0.12 * c.square) continue;
        // And it is one: black squares on the diagonal the board says.
        const std::optional<bool> ok = black_diagonal(
            c.H, c.ij.first, c.ij.second, parity_votes > 0 ? 1 : -1);
        if (!ok.has_value() || !*ok) continue;
        added.push_back({c.ij, refined[k]});
      }
    }
    // The parity, from the corners known, once.
    if (pass == 0) {
      int votes = 0;
      for (const auto &[ij, p] : known) {
        std::vector<cv::Point2f> from, to;
        for (int dj = -1; dj <= 1; ++dj) {
          for (int di = -1; di <= 1; ++di) {
            const auto it = known.find({ij.first + di, ij.second + dj});
            if (it == known.end()) continue;
            from.emplace_back(ij.first + di, ij.second + dj);
            to.push_back(it->second);
          }
        }
        if (from.size() < 6) continue;
        const cv::Mat H = cv::findHomography(from, to, 0);
        if (H.empty()) continue;
        const std::optional<bool> first_black =
            black_diagonal(H, ij.first, ij.second, 0);
        if (!first_black.has_value()) continue;
        // Up-left and down-right black with i + j even: +1.
        votes += (*first_black == ((ij.first + ij.second) % 2 == 0)) ? 1 : -1;
      }
      if (votes == 0) return;
      parity_votes = votes;
      continue;  // Now grow, knowing it.
    }
    if (added.empty()) break;
    frontier.clear();
    for (const auto &[ij, p] : added) known[ij] = p;
    for (const auto &[ij, p] : added) add_neighbours(ij);
  }
  ids.clear();
  corners.clear();
  for (const auto &[ij, p] : known) {
    ids.push_back(ij.second * nx + ij.first);
    corners.push_back(p);
  }
  // In id order, as interpolateCornersCharuco gives them.
  std::vector<size_t> order(ids.size());
  for (size_t k = 0; k < order.size(); ++k) order[k] = k;
  std::sort(order.begin(), order.end(),
            [&](size_t a, size_t b) { return ids[a] < ids[b]; });
  std::vector<int> sorted_ids;
  std::vector<cv::Point2f> sorted_corners;
  for (size_t k : order) {
    sorted_ids.push_back(ids[k]);
    sorted_corners.push_back(corners[k]);
  }
  ids = std::move(sorted_ids);
  corners = std::move(sorted_corners);
}

CharucoDetection DetectCharuco(const cv::Ptr<cv::aruco::CharucoBoard> &board,
                               const cv::Mat &image, const CameraLens &lens,
                               int min_corners) {
  CharucoDetection detection;
  std::vector<int> marker_ids;
  std::vector<std::vector<cv::Point2f>> marker_corners;
  cv::Ptr<cv::aruco::DetectorParameters> parameters =
      cv::makePtr<cv::aruco::DetectorParameters>();
  parameters->cornerRefinementMethod = cv::aruco::CORNER_REFINE_CONTOUR;
  // For small, dim markers, as in a wide lens's corners: smaller than OpenCV
  // looks for by default (3% of the image's larger side, around the marker),
  // a little bent by the lens, and thresholded at more window sizes.
  parameters->minMarkerPerimeterRate = 0.01;
  parameters->polygonalApproxAccuracyRate = 0.05;
  parameters->adaptiveThreshWinSizeStep = 4;
#if CV_VERSION_MINOR >= 9
  const cv::Ptr<cv::aruco::Dictionary> dictionary =
      cv::makePtr<cv::aruco::Dictionary>(board->getDictionary());
#else
  const cv::Ptr<cv::aruco::Dictionary> dictionary = board->dictionary;
#endif
  std::vector<std::vector<cv::Point2f>> rejected;
  cv::aruco::detectMarkers(image, dictionary, marker_corners, marker_ids,
                           parameters, rejected);
  // The markers found and the board's layout say where the rest are: look
  // again among the candidates rejected there.  In a wide lens's corners this
  // finds most of a board that alone gives a few markers.
  if (!marker_ids.empty()) {
    cv::aruco::refineDetectedMarkers(image, board, marker_corners, marker_ids,
                                     rejected);
  }
  detection.markers = marker_ids.size();
  if (marker_ids.empty()) {
    return detection;
  }

  cv::aruco::interpolateCornersCharuco(marker_corners, marker_ids, image, board,
                                       detection.corners, detection.ids);
  // Where the markers are too small or blurred to read, their squares' corners
  // may still be plain: find them from their neighbours.
  GrowCharucoCorners(board, image, detection.ids, detection.corners);
  if (static_cast<int>(detection.ids.size()) < min_corners) {
    return detection;
  }
  RefineCharucoCorners(board, image, detection.corners);

  std::vector<cv::Point2f> calibrated_corners;
  std::vector<int> calibrated_ids;
  if (lens.kannala_brandt) {
    // OpenCV's ChArUco functions take only its pinhole models: fit the pose to
    // the refined corners, undistorted.
    calibrated_corners = lens.Undistort(detection.corners);
    calibrated_ids = detection.ids;
  } else {
    cv::aruco::interpolateCornersCharuco(
        marker_corners, marker_ids, image, board, calibrated_corners,
        calibrated_ids, lens.camera_matrix, lens.dist_coeffs);
  }
  if (static_cast<int>(calibrated_ids.size()) < min_corners) {
    return detection;
  }
  detection.pose_valid = cv::aruco::estimatePoseCharucoBoard(
      calibrated_corners, calibrated_ids, board, lens.camera_matrix,
      lens.PinholeDistCoeffs(), detection.rvec, detection.tvec);
  return detection;
}

}  // namespace frc::vision
