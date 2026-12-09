#ifndef FRC_VISION_FIELD_SIDE_EXPOSURE_ADJUSTER_LIB_H_
#define FRC_VISION_FIELD_SIDE_EXPOSURE_ADJUSTER_LIB_H_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "aos/events/event_loop.h"
#include "frc/input/joystick_state_generated.h"
#include "frc/vision/camera_settings_generated.h"

namespace frc::vision {

// Sends every camera the same exposure and gain.
//
// The settings are sent to camera_reader as a CameraStreamSettings on each
// /cameraN channel, once a second and when the page changes them.
//
// The web page sets the exposure and gain by sending a CameraStreamSettings on
// /camera_settings.  They are saved, so they last across restarts and deploys.
// If none is saved, the exposure is the one for our alliance.  If the alliance
// isn't known either, nothing is sent, and the cameras keep the settings from
// the constants.
class ExposureAdjuster {
 public:
  struct Options {
    // Where the settings are saved, as JSON.  If empty, they aren't saved.
    std::string settings_file;
    // The exposure for each alliance, in units of 100 microseconds.
    uint32_t red_exposure;
    uint32_t blue_exposure;
  };

  ExposureAdjuster(aos::EventLoop *event_loop, Options options);

  // The saved exposure, in units of 100 microseconds, and gain.  nullopt if
  // there is none.
  std::optional<uint32_t> exposure_100us() const { return exposure_100us_; }
  std::optional<uint32_t> gain() const { return gain_; }

 private:
  void Load();
  void Save();
  void Send();

  aos::EventLoop *const event_loop_;
  const Options options_;
  aos::Fetcher<JoystickState> joystick_state_fetcher_;
  // A sender for each /cameraN channel in the config.
  std::vector<aos::Sender<CameraStreamSettings>> senders_;
  std::optional<uint32_t> exposure_100us_;
  std::optional<uint32_t> gain_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_FIELD_SIDE_EXPOSURE_ADJUSTER_LIB_H_
