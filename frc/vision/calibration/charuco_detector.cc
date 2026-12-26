#include "frc/vision/calibration/charuco_detector.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>

#include "absl/log/absl_log.h"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"
#include "opencv2/video/tracking.hpp"

#include "frc/vision/util/charuco_board.h"

namespace frc::vision {

LightAround LightAt(const cv::Mat &gray, cv::Point2f at, double square) {
  // The patch around a corner has both the board's white and its black in it.
  // So take the 90th percentile of the patch's gray levels as white, and the
  // 10th as black.  Those aren't affected by a few stray pixels, like the
  // minimum and maximum would be.  Then compare how far apart they are.
  const int half = std::max(3, static_cast<int>(std::lround(square)));
  const cv::Rect box = cv::Rect(cvFloor(at.x) - half, cvFloor(at.y) - half,
                                2 * half + 1, 2 * half + 1) &
                       cv::Rect(0, 0, gray.cols, gray.rows);
  if (box.empty()) return LightAround::kFair;
  // Only look at every `step`th pixel.  That's plenty when the squares are big.
  const int step = std::max(1, half / 10);
  std::vector<uint8_t> levels;
  for (int y = box.y; y < box.y + box.height; y += step) {
    const uint8_t *row = gray.ptr<uint8_t>(y);
    for (int x = box.x; x < box.x + box.width; x += step) {
      levels.push_back(row[x]);
    }
  }
  // Returns the gray level that `part` of the pixels are at or below.  For
  // example, 0.9 gives the 90th percentile.  This doesn't need all of the
  // levels sorted.  nth_element puts only the one at `nth` where sorting would.
  const auto level = [&](double part) -> int {
    const auto nth =
        levels.begin() + static_cast<int>(part * (levels.size() - 1));
    std::nth_element(levels.begin(), nth, levels.end());
    return *nth;
  };
  const int white = level(0.9), black = level(0.1);
  if (white - black >= kDimRange) return LightAround::kFair;
  // The board's black is only this bright when light is reflecting off of it.
  constexpr int kGlareBlack = 128;
  return black >= kGlareBlack ? LightAround::kGlare : LightAround::kDim;
}

namespace {

// Estimates where the board's inner corners are, from the markers that were
// read in the image.  The estimates are good to about a pixel.
//
// `markers` has the four corners of each marker in `marker_ids`, as OpenCV
// found them.  A corner is left out if fewer than two of the markers around it
// were read.
CharucoCapture CornersByMarkers(
    const calibration::BoardSpecT &board, const std::vector<int> &marker_ids,
    const std::vector<std::vector<cv::Point2f>> &markers) {
  // For each inner corner, fit a homography from the board to the image, H,
  // using the outlines of the markers around that corner.  The board's
  // coordinates are in squares, with the inner corner at (0, 0).  So the
  // corner's place in the image is H * (0, 0, 1), which is H's last column.
  std::map<int, std::array<cv::Point3f, 4>> on_board;
  for (const BoardMarker &marker : BoardMarkers(board)) {
    on_board[marker.id] = marker.corners;
  }
  // The farthest that a marker's middle can be from the corner in x or y, in
  // squares.  This reaches three squares in each direction.  The lens curves
  // the board, so a homography only fits a small part of it.
  constexpr float kNear = 2.6f;
  const float square = board.square_length;
  const std::vector<cv::Point3f> all = ChessboardCorners(board);
  CharucoCapture capture;
  for (size_t id = 0; id < all.size(); ++id) {
    std::vector<cv::Point2f> from, to;
    for (size_t i = 0; i < marker_ids.size(); ++i) {
      const auto it = on_board.find(marker_ids[i]);
      if (it == on_board.end()) continue;
      const cv::Point3f away =
          (0.5f * (it->second[0] + it->second[2]) - all[id]) / square;
      if (std::max(std::abs(away.x), std::abs(away.y)) > kNear) continue;
      for (int c = 0; c < 4; ++c) {
        const cv::Point3f p = (it->second[c] - all[id]) / square;
        from.emplace_back(p.x, p.y);
        // OpenCV puts the middle of the first pixel at (0, 0).  We put it at
        // (0.5, 0.5).
        to.push_back(markers[i][c] + cv::Point2f(0.5f, 0.5f));
      }
    }
    if (from.size() < 8) continue;
    const std::optional<cv::Matx33d> H = FitHomography(from, to);
    if (!H.has_value()) continue;
    capture.ids.push_back(id);
    capture.corners.emplace_back((*H)(0, 2) / (*H)(2, 2),
                                 (*H)(1, 2) / (*H)(2, 2));
  }
  return capture;
}

// Returns `capture` without the corners that aren't where the corners around
// them say they should be.  On a dim board, noise can look like a corner.
CharucoCapture DropOutOfLine(const calibration::BoardSpecT &board,
                             const CharucoCapture &capture) {
  // Predict each corner from only the corners around it, and compare that to
  // where it was found.  A bad corner also spoils the predictions for the
  // corners around it.  So this only removes the worst one, checks the ones
  // around it again, and repeats until they are all close enough.
  const int nx = board.squares_x - 1;
  CornersByPlace known;
  for (size_t k = 0; k < capture.ids.size(); ++k) {
    known[{capture.ids[k] % nx, capture.ids[k] / nx}] = capture.corners[k];
  }
  // Returns how far the corner at `place` is from its prediction, divided by
  // how far off it's allowed to be.  The limit is 1 pixel, or a twentieth of a
  // square if that's bigger.
  //
  // Returns infinity if there are too few corners around it to predict it.  It
  // can't be checked, so it gets removed.
  const auto off = [&](CornerPlace place) {
    const std::optional<cv::Matx33d> H =
        FitLocalHomography(known, place, /*exclude_place=*/true);
    if (!H.has_value()) return std::numeric_limits<double>::infinity();
    // Where this corner should be, and the corners to its right and below it.
    std::vector<cv::Point2f> at;
    cv::perspectiveTransform(std::vector<cv::Point2f>{{0, 0}, {1, 0}, {0, 1}},
                             at, *H);
    const double square =
        std::min(cv::norm(at[1] - at[0]), cv::norm(at[2] - at[0]));
    return cv::norm(at[0] - known[place]) / std::max(1.0, 0.05 * square);
  };
  std::map<CornerPlace, double> offs;
  for (const auto &[place, p] : known) offs[place] = off(place);
  while (!offs.empty()) {
    const auto worst = std::max_element(
        offs.begin(), offs.end(),
        [](const auto &a, const auto &b) { return a.second < b.second; });
    if (worst->second <= 1.0) break;
    const CornerPlace gone = worst->first;
    known.erase(gone);
    offs.erase(worst);
    // Check the corners that used it for their predictions again.
    // FitLocalHomography looks up to 2 corners away.
    for (auto &[place, value] : offs) {
      if (std::abs(place.first - gone.first) <= 2 &&
          std::abs(place.second - gone.second) <= 2) {
        value = off(place);
      }
    }
  }
  CharucoCapture kept;
  for (size_t k = 0; k < capture.ids.size(); ++k) {
    const int id = capture.ids[k];
    if (!known.contains({id % nx, id / nx})) continue;
    kept.ids.push_back(id);
    kept.corners.push_back(capture.corners[k]);
  }
  return kept;
}

// Returns the size of the board's squares in the image, in pixels.  This is the
// median distance between corners that are next to each other in a row.
// `across` is how many corners a full row has.  Returns 0 if no corners are
// next to each other.
double SquarePx(const CharucoCapture &capture, int across) {
  std::map<int, cv::Point2f> at;
  for (size_t k = 0; k < capture.ids.size(); ++k) {
    at[capture.ids[k]] = capture.corners[k];
  }
  std::vector<double> sides;
  for (const auto &[id, p] : at) {
    const auto next = at.find(id + 1);
    if (id % across != across - 1 && next != at.end()) {
      sides.push_back(cv::norm(next->second - p));
    }
  }
  if (sides.empty()) return 0;
  std::nth_element(sides.begin(), sides.begin() + sides.size() / 2,
                   sides.end());
  return sides[sides.size() / 2];
}

// Finds the board's pose from `detection`'s corners, and checks how the board
// is lit.  Stores both in `detection`.  Does nothing if there are fewer than
// `min_corners` corners.
void FindPose(const calibration::BoardSpecT &board, const cv::Mat &gray,
              const CameraLens &lens, int min_corners,
              CharucoDetection *detection) {
  if (static_cast<int>(detection->capture.ids.size()) < min_corners) return;
  const std::vector<cv::Point3f> all = ChessboardCorners(board);
  std::vector<cv::Point3f> object;
  for (const int id : detection->capture.ids) object.push_back(all[id]);
  CharucoDetection::Pose pose;
  if (!lens.SolvePnP(object, detection->capture.corners, pose.rvec,
                     pose.tvec) ||
      pose.tvec[2] <= 0) {
    return;
  }
  detection->pose = pose;
  // Check the light at every corner that the pose puts in the image, even if it
  // wasn't found.  Skip the corners within a square of the image's edge,
  // because part of what's around them is outside of the image.
  const double square = SquarePx(detection->capture, board.squares_x - 1);
  const cv::Rect2d in(square, square, gray.cols - 2 * square,
                      gray.rows - 2 * square);
  for (const cv::Point2f &p : lens.Project(all, pose.rvec, pose.tvec)) {
    if (!in.contains(cv::Point2d(p))) continue;
    switch (LightAt(gray, p, square)) {
      case LightAround::kFair:
        break;
      case LightAround::kDim:
        detection->dim.push_back(p);
        break;
      case LightAround::kGlare:
        ++detection->glare;
        break;
    }
  }
}

CharucoDetection Detect(const calibration::BoardSpecT &board,
                        const cv::Mat &gray, const CameraLens &lens,
                        int min_corners, const CornerMatcher &matcher) {
  // This has four steps:
  //
  // 1. Read the markers.
  // 2. Estimate where the inner corners are, from the markers' outlines.
  // 3. Locate each corner precisely with CornerMatcher.  It also finds the
  //    corners that don't have any markers which were read near them.
  // 4. Find the board's pose, and check the light.
  const cv::Ptr<cv::aruco::DetectorParameters> parameters =
      cv::makePtr<cv::aruco::DetectorParameters>();
  parameters->cornerRefinementMethod = cv::aruco::CORNER_REFINE_CONTOUR;
  // OpenCV's defaults miss small, dim markers, like the ones in the corners of
  // a wide lens's image.  Allow smaller markers.  The default is a perimeter of
  // at least 3% of the image's larger side.  Also allow the lens to bend their
  // sides a little, and threshold the image with more window sizes.
  parameters->minMarkerPerimeterRate = 0.01;
  parameters->polygonalApproxAccuracyRate = 0.05;
  parameters->adaptiveThreshWinSizeStep = 4;
  std::vector<int> marker_ids;
  std::vector<std::vector<cv::Point2f>> markers, rejected;
  cv::aruco::detectMarkers(gray, BoardDictionary(board), markers, marker_ids,
                           parameters, rejected);
  if (marker_ids.empty()) return CharucoDetection();
  // The markers that were read and the board's layout say where the other
  // markers are.  Look there again, in the candidates that OpenCV rejected.  In
  // the corners of a wide lens's image, this finds most of a board that only
  // had a few markers read.
  cv::aruco::refineDetectedMarkers(gray, MakeCharucoBoard(board), markers,
                                   marker_ids, rejected);

  CharucoDetection detection;
  detection.capture = CornersByMarkers(board, marker_ids, markers);
  detection.capture = DropOutOfLine(board, detection.capture);
  // Do this twice.  CornerMatcher gets the shape of the patch around each
  // corner from the corners beside it.  In the first pass, those are only the
  // rough estimates from the markers.
  for (int pass = 0; pass < 2; ++pass) {
    detection.capture = matcher.FindAll(gray, detection.capture);
    detection.capture = DropOutOfLine(board, detection.capture);
  }
  FindPose(board, gray, lens, min_corners, &detection);
  return detection;
}

}  // namespace

CharucoDetection DetectCharuco(const calibration::BoardSpecT &board,
                               const cv::Mat &gray, const CameraLens &lens,
                               int min_corners, const CornerMatcher *matcher) {
  // OpenCV throws on some frames.  For example, its contour refinement asserts
  // when a side of a marker has only one contour point.  Skip that frame,
  // instead of crashing and losing every capture in the session.
  try {
    if (matcher != nullptr) {
      return Detect(board, gray, lens, min_corners, *matcher);
    }
    return Detect(board, gray, lens, min_corners, CornerMatcher(board));
  } catch (const cv::Exception &e) {
    ABSL_LOG(WARNING) << "Skipped a frame OpenCV can't look for a board in: "
                      << e.what();
    return CharucoDetection();
  }
}

namespace {
// Returns the largest distance between one of `detection`'s corners and where
// its pose puts that corner, in pixels.  It has to have a pose.
double FarthestFromPose(const calibration::BoardSpecT &board,
                        const CameraLens &lens,
                        const CharucoDetection &detection) {
  const std::vector<cv::Point2f> there = lens.Project(
      ChessboardCorners(board), detection.pose->rvec, detection.pose->tvec);
  double farthest = 0;
  for (size_t k = 0; k < detection.capture.ids.size(); ++k) {
    farthest = std::max(farthest, cv::norm(there[detection.capture.ids[k]] -
                                           detection.capture.corners[k]));
  }
  return farthest;
}
}  // namespace

CharucoFollower::CharucoFollower(const calibration::BoardSpecT &board)
    : board_(board), matcher_(board) {}

CharucoDetection CharucoFollower::Look(const cv::Mat &gray,
                                       const CameraLens &lens,
                                       int min_corners) {
  std::optional<CharucoDetection> found;
  if (gray.size() == before_.size()) {
    try {
      found = Follow(gray, lens, min_corners);
    } catch (const cv::Exception &e) {
      ABSL_LOG(WARNING) << "Lost the board: " << e.what();
    }
  }
  followed_ = found.has_value();
  if (!found.has_value()) {
    // This is much slower than following the board, because it has to read the
    // markers.
    found = DetectCharuco(board_, gray, lens, min_corners, &matcher_);
  }
  last_ = *found;
  gray.copyTo(before_);
  return *std::move(found);
}

void CharucoFollower::Forget() {
  last_ = CharucoDetection();
  before_ = cv::Mat();
}

std::optional<CharucoDetection> CharucoFollower::Follow(const cv::Mat &gray,
                                                        const CameraLens &lens,
                                                        int min_corners) const {
  // First, find roughly how far the whole board moved, by template matching.
  // Then FollowMoved() tracks each corner, starting from there.
  //
  // Tracking the corners alone isn't enough.  A checkerboard looks the same
  // when it's shifted, so the corners can land on ones a square or two short of
  // where they should be.
  if (static_cast<int>(last_.capture.corners.size()) < min_corners) {
    return std::nullopt;
  }
  // The farthest that the board can move from one frame to the next, in pixels.
  constexpr int kFarthest = 120;
  const cv::Rect around = cv::boundingRect(last_.capture.corners);
  const cv::Rect region =
      cv::Rect(around.x - kFarthest, around.y - kFarthest,
               around.width + 2 * kFarthest, around.height + 2 * kFarthest) &
      cv::Rect(0, 0, gray.cols, gray.rows);
  // Shrink both frames by this much for the template matching, since it only
  // has to be roughly right.
  constexpr double kSmaller = 4;
  const cv::Rect small_board = around & cv::Rect(0, 0, gray.cols, gray.rows);
  cv::Mat small, small_before;
  cv::resize(gray(region), small, cv::Size(), 1 / kSmaller, 1 / kSmaller,
             cv::INTER_AREA);
  cv::resize(before_(region), small_before, small.size(), 0, 0, cv::INTER_AREA);
  // The template is the part of the last frame that has the board in it.
  const cv::Rect patch =
      cv::Rect((small_board.x - region.x) / kSmaller,
               (small_board.y - region.y) / kSmaller,
               std::max<int>(4, small_board.width / kSmaller),
               std::max<int>(4, small_board.height / kSmaller)) &
      cv::Rect(0, 0, small.cols, small.rows);
  cv::Mat alike;
  cv::matchTemplate(small, small_before(patch), alike, cv::TM_CCOEFF_NORMED);
  cv::Point best;
  cv::minMaxLoc(alike, nullptr, nullptr, nullptr, &best);
  // The board moved by the distance from where the template was to where it
  // matches best.
  const cv::Point2f moved = cv::Point2f(best - patch.tl()) * kSmaller;
  std::optional<CharucoDetection> found =
      FollowMoved(gray, lens, min_corners, region, moved);
  if (!found.has_value() && moved != cv::Point2f(0, 0)) {
    // The template matching may have been wrong.  Try again, starting from
    // where the corners were in the last frame.
    found = FollowMoved(gray, lens, min_corners, region, cv::Point2f(0, 0));
  }
  return found;
}

std::optional<CharucoDetection> CharucoFollower::FollowMoved(
    const cv::Mat &gray, const CameraLens &lens, int min_corners,
    const cv::Rect &region, cv::Point2f moved) const {
  // Track each corner with optical flow, and locate it precisely with
  // CornerMatcher.  Then check that they are still the right corners.
  //
  // `origin` converts between the image and `region`.  The half a pixel is
  // because OpenCV puts the middle of the first pixel at (0, 0), and we put it
  // at (0.5, 0.5).
  const cv::Point2f origin = cv::Point2f(region.tl()) + cv::Point2f(0.5f, 0.5f);
  std::vector<cv::Point2f> from, to;
  for (const cv::Point2f &p : last_.capture.corners) {
    from.push_back(p - origin);
    to.push_back(from.back() + moved);
  }
  std::vector<uint8_t> tracked;
  std::vector<float> errors;
  cv::calcOpticalFlowPyrLK(
      before_(region), gray(region), from, to, tracked, errors,
      cv::Size(21, 21), 2,
      cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 15,
                       0.05),
      cv::OPTFLOW_USE_INITIAL_FLOW);
  CharucoDetection detection;
  for (size_t k = 0; k < to.size(); ++k) {
    if (!tracked[k]) continue;
    detection.capture.ids.push_back(last_.capture.ids[k]);
    detection.capture.corners.push_back(to[k] + origin);
  }
  detection.capture = DropOutOfLine(board_, detection.capture);
  detection.capture = matcher_.FindAll(gray, detection.capture);
  detection.capture = DropOutOfLine(board_, detection.capture);
  // Give up if many of the corners were lost, or if the markers between them
  // don't match the image.  Then the board has been covered or has left, or the
  // corners have all slipped onto their neighbors.
  constexpr double kLeastKept = 0.75;
  constexpr double kLeastMarkerLikeness = 0.4;
  if (static_cast<int>(detection.capture.ids.size()) < min_corners ||
      detection.capture.ids.size() < kLeastKept * last_.capture.ids.size() ||
      matcher_.MarkerLikeness(gray, detection.capture) < kLeastMarkerLikeness) {
    return std::nullopt;
  }
  // Some of the corners could still have slipped onto their neighbors.  Then
  // they don't all fit one flat board.  A corner that slipped is a square or
  // more off, but it also pulls the pose towards itself, so the limit is only a
  // quarter of a square.
  //
  // When the lens isn't known well yet, good corners can be this far from the
  // pose too.  That's safe.  Look() just has to use DetectCharuco, which takes
  // longer.
  FindPose(board_, gray, lens, min_corners, &detection);
  if (!detection.pose.has_value() ||
      FarthestFromPose(board_, lens, detection) >
          0.25 * SquarePx(detection.capture, board_.squares_x - 1)) {
    return std::nullopt;
  }
  return detection;
}

}  // namespace frc::vision
