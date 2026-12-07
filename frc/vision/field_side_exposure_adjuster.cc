// Keeps every camera's exposure and gain; see ExposureAdjuster.

#include "absl/flags/flag.h"

#include "aos/events/shm_event_loop.h"
#include "aos/init.h"
#include "frc/vision/field_side_exposure_adjuster_lib.h"

ABSL_FLAG(std::string, config, "aos_config.json",
          "Path to the config file to use.");
ABSL_FLAG(uint32_t, red_exposure, 15,
          "Exposure on red, until one is saved, in 100 us units.");
ABSL_FLAG(uint32_t, blue_exposure, 20,
          "Exposure on blue, until one is saved, in 100 us units.");
ABSL_FLAG(std::string, settings_file, "/home/pi/camera_settings.json",
          "Where the exposure and gain the page sets, and what the Exposure tab "
          "saves, are kept: SavedCameraSettings JSON.");
ABSL_FLAG(std::string, www_file, "www/camera_settings/camera_settings.json",
          "Where the robot's whole camera settings are written, while any "
          "are saved, for robot_server to serve and to check in.");
ABSL_FLAG(std::string, www_cameras_file,
          "www/camera_settings/camera_stream_settings.json",
          "Where each camera's own settings are written, while any are "
          "saved, for robot_server to serve and to check in.");

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);
  aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));
  aos::ShmEventLoop event_loop(&config.message());
  frc::vision::ExposureAdjuster adjuster(
      &event_loop, {.settings_file = absl::GetFlag(FLAGS_settings_file),
                    .red_exposure = absl::GetFlag(FLAGS_red_exposure),
                    .blue_exposure = absl::GetFlag(FLAGS_blue_exposure),
                    .www_file = absl::GetFlag(FLAGS_www_file),
                    .www_cameras_file = absl::GetFlag(FLAGS_www_cameras_file)});
  event_loop.Run();
}
