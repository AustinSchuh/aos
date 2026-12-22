#include "absl/flags/flag.h"

#include "aos/events/shm_event_loop.h"
#include "aos/init.h"
#include "frc/constants/constants_sender_lib.h"
#include "frc/vision/field_map/localizer.h"
#include "frc/vision/require_realtime.h"
#include "frc/vision/setup/wait_for_calibrations.h"

ABSL_FLAG(std::string, config, "aos_config.json",
          "Path to the config file to use.");

int main(int argc, char *argv[]) {
  aos::InitGoogle(&argc, &argv);

  aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));

  if (!frc::vision::WaitForCalibrations(
          &config.message(), {0, 1, 2, 3},
          frc::vision::CalibrationNeeds::kPosition)) {
    return 0;
  }
  frc::constants::WaitForConstants<frc::vision::TargetMap>(&config.message());

  aos::ShmEventLoop event_loop(&config.message());
  frc::vision::swerve_localizer::Localizer localizer(&event_loop);
  // The config sets the realtime priority.  It should be below the IMU
  // reader's.
  frc::vision::RequireRealtime(&event_loop);

  event_loop.Run();

  return 0;
}
