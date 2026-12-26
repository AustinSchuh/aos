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
// camera's settings from the constants, with the saved settings merged over
// them, and then the exposure and gain.
//
// The web page sets the exposure and gain by sending a CameraStreamSettings on
// /camera_settings.  They are saved, so they last across restarts and deploys.
// If none is saved, the exposure is the one for our alliance.  If the alliance
// isn't known, or for the gain, it's the one in the constants'
// default_camera_stream_settings.
//
// KAYETON cameras have their own shutter_us and analog_gain, which override the
// exposure and gain.  The page can set those too.  Sending a message with none
// of the four set forgets the saved ones.
//
// The saved settings are SavedCameraSettings JSON in settings_file.  The
// Exposure tab (calibration_server) also saves the settings it tunes there,
// while this isn't running.
//
// While anything is saved, this also writes files to check in, which
// robot_server serves.  www_file has the robot's settings, for
// frc/vision/constants/camera_settings_<team>-<robot>.json.  www_cameras_file
// has each camera's own, for the robot's camera_stream_settings.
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
    // Where to write each camera's own settings, in the same way.
    std::string www_cameras_file = "";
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
  // Writes www_file and www_cameras_file if they changed.  Removes them if
  // there is nothing to put in them.
  void WriteWwwFiles();
  // Writes `contents` to `path`, or removes the file if `contents` is empty.
  // `written` is what the file already has, and is updated.  Does nothing if
  // that's the same.
  void WriteWwwFile(const std::string &path,
                    std::optional<std::string> *written,
                    const std::string &contents);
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
  std::optional<std::string> www_cameras_contents_;
  // Everything which is saved, including the exposure and gain.
  std::optional<aos::FlatbufferDetachedBuffer<SavedCameraSettings>> saved_;
  // A sender for each /cameraN channel in the config.
  std::vector<aos::Sender<CameraStreamSettings>> senders_;
  // The camera number for each of senders_.
  std::vector<int> camera_numbers_;
  std::optional<uint32_t> exposure_100us_;
  std::optional<uint32_t> gain_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_FIELD_SIDE_EXPOSURE_ADJUSTER_LIB_H_
