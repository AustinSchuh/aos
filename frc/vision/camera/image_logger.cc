#include <sys/resource.h>
#include <sys/time.h>

#include "absl/flags/declare.h"
#include "absl/flags/flag.h"
#include "absl/flags/usage.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"

#include "aos/configuration.h"
#include "aos/events/shm_event_loop.h"
#include "aos/init.h"
#include "aos/logging/log_namer.h"
#include "frc/vision/camera/image_logger_lib.h"

// The base name for log files
constexpr char kLogBaseName[] = "image_log";

// Declare the logging_folder flag which is defined in aos/logging/log_namer.cc
ABSL_DECLARE_FLAG(std::string, logging_folder);

ABSL_FLAG(std::string, config, "aos_config.json", "Config file to use.");
ABSL_FLAG(double, rotate_every, 0.0,
          "If set, rotate the logger after this many seconds");
ABSL_DECLARE_FLAG(int32_t, flush_size);
ABSL_FLAG(double, disabled_time, 5.0,
          "Continue logging if disabled for this amount of time or less");
ABSL_FLAG(bool, direct, false,
          "If true, write using O_DIRECT and write 512 byte aligned blocks "
          "whenever possible.");
ABSL_FLAG(bool, always_log, false,
          "If true, ignore the disabled signal and log all the time.");

int main(int argc, char *argv[]) {
  absl::SetProgramUsageMessage(
      "This program provides a simple logger binary that logs all SHMEM data "
      "directly to a file specified at the command line when the robot is "
      "enabled and for a bit of time after.");
  aos::InitGoogle(&argc, &argv);

  aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));

  aos::ShmEventLoop event_loop(&config.message());

  ABSL_LOG(INFO)
      << "Starting image_logger; will wait on joystick enabled to start "
         "logging";
  event_loop.OnRun([]() {
    errno = 0;
    setpriority(PRIO_PROCESS, 0, -20);
    ABSL_PCHECK(errno == 0) << ": Renicing to -20 failed.";
  });

  {
    frc::vision::ImageLogger logger(
        &event_loop,
        {.rotate_every = absl::GetFlag(FLAGS_rotate_every),
         .disabled_time = absl::GetFlag(FLAGS_disabled_time),
         .direct = absl::GetFlag(FLAGS_direct),
         .always_log = absl::GetFlag(FLAGS_always_log),
         .next_log_name =
             []() { return aos::logging::MaybeGetLogName(kLogBaseName); },
         .on_rename =
             [](const std::string &target) {
               // MaybeGetLogName sets --logging_folder to where logs are.
               aos::logging::UpdateCurrentSymlink(
                   absl::GetFlag(FLAGS_logging_folder), kLogBaseName, target);
             }});
    event_loop.Run();
    // Closes the log, if starter stopped this while logging.
  }

  ABSL_LOG(INFO) << "Shutting down";

  return 0;
}
