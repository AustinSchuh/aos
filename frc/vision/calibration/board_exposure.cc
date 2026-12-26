#include "frc/vision/calibration/board_exposure.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "opencv2/imgproc.hpp"

#include "frc/vision/calibration/tuning.h"

namespace frc::vision {
namespace {

// The limits on the shutter time.  A longer shutter is less noisy than more
// gain, so use it first, up to kShutterFirstUs.  The board is hard to track
// past that, because it smears as it moves.  Only go up to kMostShutterUs once
// the gain is at its limit.
constexpr double kShutterFirstUs = 8000;
constexpr double kMostShutterUs = 16000;
constexpr double kLeastShutterUs = 200;
// The lowest analog gain.
constexpr double kLeastGain = 1.0;
// White that is at least this bright may be clipped.  Then we can't tell how
// bright it really is.
constexpr double kClipped = 250.0;
// Ignore changes smaller than this ratio.
constexpr double kLeastChange = 1.25;
// How long it takes for a change to show up in the frames.
constexpr std::chrono::milliseconds kSettle{700};
// How long to wait without a board before returning to the saved exposure.
constexpr std::chrono::seconds kForget{3};

}  // namespace

const double kMostBoardGain = tuning::AnalogGainOfCode(63);

std::optional<double> BoardWhite(const cv::Mat &gray,
                                 const std::vector<cv::Point2f> &corners) {
  // Use the area between the corners, and divide it into patches.  Find how
  // bright the white is in each patch, and then take the 60th percentile of the
  // patches.
  //
  // That leaves out the brightest two fifths of them, where a light may be
  // glaring off the board.  Exposing for the glare would make the rest too dark
  // to read.
  if (corners.size() < 6) return std::nullopt;
  std::vector<cv::Point2f> hull;
  cv::convexHull(corners, hull);
  std::vector<cv::Point> around(hull.begin(), hull.end());
  const cv::Rect box =
      cv::boundingRect(around) & cv::Rect(0, 0, gray.cols, gray.rows);
  if (box.area() < 100) return std::nullopt;
  // Mask off everything outside of the corners.
  for (cv::Point &p : around) p -= box.tl();
  cv::Mat inside(box.size(), CV_8U, cv::Scalar(0));
  cv::fillConvexPoly(inside, around, cv::Scalar(255));
  // How many patches there are across and down.
  constexpr int kAcross = 6, kDown = 4;
  struct Patch {
    std::array<int, 256> counts{};
    int total = 0;
  };
  std::vector<Patch> patches(kAcross * kDown);
  // Make a histogram of each patch, using every other pixel in each direction.
  for (int y = 0; y < box.height; y += 2) {
    const uint8_t *row = gray.ptr<uint8_t>(box.y + y) + box.x;
    const uint8_t *in = inside.ptr<uint8_t>(y);
    for (int x = 0; x < box.width; x += 2) {
      if (in[x] == 0) continue;
      Patch &patch =
          patches[y * kDown / box.height * kAcross + x * kAcross / box.width];
      ++patch.counts[row[x]];
      ++patch.total;
    }
  }
  std::vector<int> whites;
  for (const Patch &patch : patches) {
    // Skip patches that are less than a third on the board.  The board can be
    // tilted, so it doesn't fill its bounding box.
    if (patch.total < 25 ||
        patch.total * 4 * kAcross * kDown * 3 < box.area()) {
      continue;
    }
    // A patch's white is its 90th percentile.  Every patch has at least that
    // much white in it, from the edges of the white squares and from the
    // markers.
    int above = 0, level = 255;
    for (; level > 0; --level) {
      above += patch.counts[level];
      if (above * 10 >= patch.total) break;
    }
    whites.push_back(level);
  }
  if (whites.empty()) return std::nullopt;
  const auto white = whites.begin() + (whites.size() - 1) * 6 / 10;
  std::nth_element(whites.begin(), white, whites.end());
  return *white;
}

Exposure ExposureForWhite(const Exposure &now, double white, double most_gain) {
  // Find how much more light we need, as a ratio.  The image is sRGB encoded,
  // so decode the brightness to get something proportional to the light.  If
  // the white is clipped, we can't tell how bright it is, so use a fixed ratio.
  const double times =
      white >= kClipped
          ? 0.4
          : std::clamp(tuning::SrgbDecode(kBoardWhite / 255) /
                           std::max(1e-3, tuning::SrgbDecode(white / 255)),
                       0.25, 4.0);
  // The light is proportional to shutter * gain.  Reach it with the shutter
  // first, then the gain, and then an even longer shutter.
  const double light = now.shutter_us * now.gain * times;
  Exposure next;
  next.shutter_us =
      std::clamp(light / kLeastGain, kLeastShutterUs, kShutterFirstUs);
  next.gain = std::clamp(light / next.shutter_us, kLeastGain, most_gain);
  next.shutter_us =
      std::clamp(light / next.gain, kLeastShutterUs, kMostShutterUs);
  return next;
}

std::optional<Exposure> BoardExposure::Look(
    aos::monotonic_clock::time_point time, std::optional<double> white) {
  if (white.has_value()) seen_at_ = time;
  // Wait for the last change to show up in the frames.
  if (set_at_ != aos::monotonic_clock::min_time && time < set_at_ + kSettle) {
    return std::nullopt;
  }
  const auto light = [](const Exposure &e) { return e.shutter_us * e.gain; };
  if (!white.has_value()) {
    // Without a board, return to the saved exposure, but not until it's been
    // gone for a while.
    const bool gone =
        seen_at_ == aos::monotonic_clock::min_time || time > seen_at_ + kForget;
    return gone && light(now_) != light(saved_) ? std::optional(saved_)
                                                : std::nullopt;
  }
  const Exposure next = ExposureForWhite(now_, *white, most_gain_);
  const double change = light(next) / light(now_);
  return change > kLeastChange || change < 1 / kLeastChange
             ? std::optional(next)
             : std::nullopt;
}

}  // namespace frc::vision
