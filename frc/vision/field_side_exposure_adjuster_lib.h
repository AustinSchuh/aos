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

// Keeps every camera's exposure and gain: sends them on each /cameraN
// CameraStreamSettings channel, which camera_reader follows, once a second.
// camera_reader takes each message as all of its settings, so each is that
// camera's settings from the constants whole (frc::vision::StreamSettingsFor),
// with the exposure and gain over them.
//
// One exposure and gain hold for every camera.  The page sets them with a
// CameraStreamSettings on /camera_settings; they're saved to a file, so they
// hold across restarts and deploys, and sent at once.  Until any are saved,
// the exposure is the alliance's, while the driver station says which, and
// otherwise the constants' (default_camera_stream_settings in /constants), as
// is the gain.  An empty CameraStreamSettings on /camera_settings forgets the
// saved exposure and gain, going back to the constants'.
//
// The file is SavedCameraSettings JSON, which the Exposure tab (calibration_server)
// also saves the robot's and each camera's tuning in, while this isn't
// running: what's in it goes over the constants, for every camera and each
// one.  The older file, of just the exposure and gain, still reads.
//
// While anything is saved, the robot's settings are also written whole, the
// constants' with the saved over them, to www_file, and each camera's to
// www_cameras_file, for robot_server to serve: to check in as the robot's
// frc/vision/constants/camera_settings_<team>-<robot>.json and its
// camera_stream_settings.
class ExposureAdjuster {
 public:
  struct Options {
    // Where the settings are saved, as CameraStreamSettings JSON.
    std::string settings_file;
    uint32_t red_exposure;
    uint32_t blue_exposure;
    // Where the robot's whole settings are written while any are saved, for
    // robot_server to serve; empty for nowhere.
    std::string www_file = "";
    // Where each camera's are, the same way.
    std::string www_cameras_file = "";
  };

  ExposureAdjuster(aos::EventLoop *event_loop, Options options);

  // What's saved; nullopt when nothing is.
  std::optional<uint32_t> exposure_100us() const { return exposure_100us_; }
  std::optional<uint32_t> gain() const { return gain_; }

 private:
  void Load();
  void Save();
  void Send();
  // Writes www_file and www_cameras_file, or removes them when nothing is
  // saved.
  void WriteWwwFiles();
  // Writes `contents` to `path` unless that's what `written` says it holds,
  // or removes it if `contents` is empty.
  void WriteWwwFile(const std::string &path,
                    std::optional<std::string> *written,
                    const std::string &contents);
  // The constants' default settings, if they've come.
  const CameraStreamSettings *Defaults();

  aos::EventLoop *const event_loop_;
  const Options options_;
  aos::Fetcher<JoystickState> joystick_state_fetcher_;
  aos::Fetcher<CameraConstants> constants_fetcher_;
  // What www_file holds, so it's only written when that changes.
  std::optional<std::string> www_contents_;
  std::optional<std::string> www_cameras_contents_;
  // What's saved, the exposure and gain included.
  std::optional<aos::FlatbufferDetachedBuffer<SavedCameraSettings>> saved_;
  // Every camera's, as the configuration has them: /camera0, /camera1, ...
  std::vector<aos::Sender<CameraStreamSettings>> senders_;
  // The camera each of senders_ is for.
  std::vector<int> camera_numbers_;
  std::optional<uint32_t> exposure_100us_;
  std::optional<uint32_t> gain_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_FIELD_SIDE_EXPOSURE_ADJUSTER_LIB_H_
