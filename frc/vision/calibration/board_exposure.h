#ifndef FRC_VISION_CALIBRATION_BOARD_EXPOSURE_H_
#define FRC_VISION_CALIBRATION_BOARD_EXPOSURE_H_

#include <optional>
#include <vector>

#include "opencv2/core.hpp"

#include "aos/time/time.h"

namespace frc::vision {

// A camera's shutter time, in microseconds, and its gain, where 1 is no gain.
struct Exposure {
  double shutter_us;
  double gain;
};

// Returns how bright the white parts of a board are in `gray`, from 0 to 255.
// `corners` are the inner corners that were detected, in pixels.  Glare on part
// of the board is ignored.  Returns nullopt with fewer than 6 corners, or if
// the area between them is too small to measure.
std::optional<double> BoardWhite(const cv::Mat &gray,
                                 const std::vector<cv::Point2f> &corners);

// The highest gain that a KAYETON camera has.
extern const double kMostBoardGain;

// Returns the exposure that should bring the board's white from `white`, seen
// at the exposure `now`, to kBoardWhite.  The gain will be between 1 and
// `most_gain`.
Exposure ExposureForWhite(const Exposure &now, double white,
                          double most_gain = kMostBoardGain);

// How bright the board's white should be in an 8 bit, sRGB encoded image.  This
// is bright, but far enough from 255 that it doesn't clip.
inline constexpr double kBoardWhite = 200.0;

// Adjusts a camera's exposure while it is being calibrated, so that the board
// stays well lit.
//
// The board can be only a quarter as bright as what the robot's exposure is set
// up for.  It gets darker when it's tilted away from the lights, or when it's
// close to the camera and blocks them.  Its corners would then be lost in the
// noise.
class BoardExposure {
 public:
  // Starts from the exposure `saved`, and returns to it when there is no board.
  // Set `most_gain` to 1 to only adjust the shutter.
  explicit BoardExposure(const Exposure &saved,
                         double most_gain = kMostBoardGain)
      : saved_(saved), most_gain_(most_gain), now_(saved) {}

  // Call this for each frame.  `time` is when it was taken, and `white` is from
  // BoardWhite(), or nullopt if there isn't a board.  Returns a new exposure if
  // it should change.  Call Set() once that has been sent to the camera.
  std::optional<Exposure> Look(aos::monotonic_clock::time_point time,
                               std::optional<double> white);
  void Set(aos::monotonic_clock::time_point time, const Exposure &exposure) {
    now_ = exposure;
    set_at_ = time;
  }
  // Returns the current exposure.
  const Exposure &now() const { return now_; }

 private:
  const Exposure saved_;
  const double most_gain_;
  Exposure now_;
  // When the exposure was last changed, and when a board was last seen.
  aos::monotonic_clock::time_point set_at_ = aos::monotonic_clock::min_time;
  aos::monotonic_clock::time_point seen_at_ = aos::monotonic_clock::min_time;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_BOARD_EXPOSURE_H_
