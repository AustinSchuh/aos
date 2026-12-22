// Sends the robot's CameraConstants on /constants, once.
//
// These are from the robot's entry in constants.json.  If it doesn't have one
// yet, this sends the settings for the model of camera which is plugged in,
// without any calibrations.  That's enough to stream video.  See
// frc/vision/setup/robot_constants.h.

#include <chrono>
#include <thread>

#include "absl/flags/flag.h"
#include "absl/log/absl_log.h"

#include "aos/configuration.h"
#include "aos/events/shm_event_loop.h"
#include "aos/init.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/network/team_number.h"
#include "aos/util/file.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_constants_list_generated.h"
#include "frc/vision/setup/robot_constants.h"

ABSL_FLAG(std::string, config, "aos_config.json", "Path to the AOS config.");
ABSL_FLAG(std::string, constants_path, "constants.json",
          "Path to the constant file");
ABSL_FLAG(std::string, robotname_file, "robotname",
          "The robot's name, unless one is saved in --setup_file.");
ABSL_FLAG(std::string, setup_file, "/home/pi/robot_setup.json",
          "What was saved from the page's Settings tab: RobotSetup JSON.");
ABSL_FLAG(std::vector<std::string>, devices,
          std::vector<std::string>({"/dev/videoa", "/dev/videob", "/dev/videoc",
                                    "/dev/videod"}),
          "The cameras' devices, by camera number, as camera_reader has them.");
ABSL_FLAG(int32_t, camera_wait_ms, 5000,
          "Without an entry in the constants, how long to wait for a camera "
          "to be found, since it may still be starting.");

namespace frc::vision {
namespace {

// Returns the model of each camera, once there is at least one, or after
// --camera_wait_ms.
std::vector<std::optional<CameraModel>> WaitForCameras() {
  const aos::monotonic_clock::time_point deadline =
      aos::monotonic_clock::now() +
      std::chrono::milliseconds(absl::GetFlag(FLAGS_camera_wait_ms));
  while (true) {
    std::vector<std::optional<CameraModel>> cameras =
        DetectCameras(absl::GetFlag(FLAGS_devices));
    for (const std::optional<CameraModel> &camera : cameras) {
      if (camera.has_value()) {
        return cameras;
      }
    }
    if (aos::monotonic_clock::now() > deadline) {
      return cameras;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}

int Main() {
  const auto config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));
  aos::ShmEventLoop event_loop(&config.message());

  const auto list = aos::JsonFileToFlatbuffer<CameraConstantsList>(
      absl::GetFlag(FLAGS_constants_path));
  const auto saved = ReadRobotSetup(absl::GetFlag(FLAGS_setup_file));
  const RobotSetup *const setup =
      saved.has_value() ? &saved->message() : nullptr;
  const uint32_t team = aos::network::GetTeamNumber();
  const RobotName name = ChooseRobotName(
      setup,
      aos::util::MaybeReadFileToString(absl::GetFlag(FLAGS_robotname_file)));

  CameraModel model = CameraModel::UNKNOWN;
  if (FindRobot(list.message(), team, name.name) != nullptr) {
    ABSL_LOG(INFO) << "This is team " << team << "'s \"" << name.name << "\"";
  } else {
    model = ChooseCameraModel(WaitForCameras(), setup);
    ABSL_LOG(WARNING) << "No constants for team " << team << "'s \""
                      << name.name << "\": running "
                      << EnumNameCameraModel(model)
                      << " cameras without calibrations.  Set the robot up on "
                         "the vision page's Settings tab.";
  }

  aos::Sender<CameraConstants> sender =
      event_loop.MakeSender<CameraConstants>("/constants");
  sender.CheckOk(
      sender.Send(ConstantsForRobot(list.message(), team, name.name, model)));
  return 0;
}

}  // namespace
}  // namespace frc::vision

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);
  return frc::vision::Main();
}
