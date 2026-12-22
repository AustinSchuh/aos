// Sets up the robot from the web page's Settings tab.  See RobotSetupServer.

#include "absl/flags/flag.h"

#include "aos/configuration.h"
#include "aos/events/shm_event_loop.h"
#include "aos/init.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/network/team_number.h"
#include "aos/util/file.h"
#include "frc/vision/setup/robot_setup_lib.h"

ABSL_FLAG(std::string, config, "aos_config.json", "Path to the AOS config.");
ABSL_FLAG(std::string, constants_path, "constants.json",
          "Path to the constant file");
ABSL_FLAG(std::string, robotname_file, "robotname",
          "The robot's name, unless one is saved in --setup_file.");
ABSL_FLAG(std::string, setup_file, "/home/pi/robot_setup.json",
          "Where what the page sets is saved: RobotSetup JSON.");
ABSL_FLAG(std::vector<std::string>, devices,
          std::vector<std::string>({"/dev/videoa", "/dev/videob", "/dev/videoc",
                                    "/dev/videod"}),
          "The cameras' devices, by camera number, as camera_reader has them.");
ABSL_FLAG(std::vector<std::string>, constants_users, {},
          "The programs to restart with new constants.");

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);
  const auto config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));
  aos::ShmEventLoop event_loop(&config.message());
  frc::vision::RobotSetupServer server(
      &event_loop,
      aos::JsonFileToFlatbuffer<frc::vision::CameraConstantsList>(
          absl::GetFlag(FLAGS_constants_path)),
      {.setup_file = absl::GetFlag(FLAGS_setup_file),
       .robotname = aos::util::MaybeReadFileToString(
           absl::GetFlag(FLAGS_robotname_file)),
       .team = aos::network::GetTeamNumber(),
       .detect_cameras =
           []() {
             return frc::vision::DetectCameras(absl::GetFlag(FLAGS_devices));
           },
       .constants_users = absl::GetFlag(FLAGS_constants_users)});
  event_loop.Run();
  return 0;
}
