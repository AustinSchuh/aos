#ifndef FRC_VISION_FIELD_SIDE_EXPOSURE_ADJUSTER_LIB_H_
#define FRC_VISION_FIELD_SIDE_EXPOSURE_ADJUSTER_LIB_H_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "aos/events/event_loop.h"
#include "frc/input/joystick_state_generated.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_settings_generated.h"

namespace frc::vision {

// Sends every camera its settings, with the same exposure and gain for all of
// them.
//
// The settings are sent to camera_reader as a CameraStreamSettings on each
// /cameraN channel, once a second and when the page changes them.  They are the
// camera's settings from the constants, with the exposure and gain merged over
// them.
//
// The web page sets the exposure and gain by sending a CameraStreamSettings on
// /camera_settings.  They are saved, so they last across restarts and deploys.
// If none is saved, the exposure is the one for our alliance.  If the alliance
// isn't known, or for the gain, it's the one in the constants'
// default_camera_stream_settings.  Sending an empty message forgets the saved
// ones.
//
// While anything is saved, this also writes www_file for robot_server to serve.
// It has the robot's settings from the constants, with the saved exposure and
// gain merged over them.  It's meant to be checked in as
// frc/vision/constants/camera_settings_<team>-<robot>.json.
class ExposureAdjuster {
 public:
  struct Options {
    // Where the settings are saved, as JSON.  If empty, they aren't saved.
    std::string settings_file;
    // The exposure for each alliance, in units of 100 microseconds.
    uint32_t red_exposure;
    uint32_t blue_exposure;
    // Where to write the robot's settings to check in, while any are saved.  If
    // empty, they aren't written.
    std::string www_file = "";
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
  // Writes www_file, or removes it if nothing is saved.
  void WriteWwwFile();
  // Returns the default settings from the constants, or nullptr if there are
  // none yet.
  const CameraStreamSettings *Defaults();

  aos::EventLoop *const event_loop_;
  const Options options_;
  aos::Fetcher<JoystickState> joystick_state_fetcher_;
  aos::Fetcher<CameraConstants> constants_fetcher_;
  // What was last written to www_file, so that it's only written when it
  // changes.
  std::optional<std::string> www_contents_;
  // A sender for each /cameraN channel in the config.
  std::vector<aos::Sender<CameraStreamSettings>> senders_;
  // The camera number for each of senders_.
  std::vector<int> camera_numbers_;
  std::optional<uint32_t> exposure_100us_;
  std::optional<uint32_t> gain_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_FIELD_SIDE_EXPOSURE_ADJUSTER_LIB_H_
