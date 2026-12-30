#ifndef FRC_VISION_CAMERA_IMAGE_LOGGER_LIB_H_
#define FRC_VISION_CAMERA_IMAGE_LOGGER_LIB_H_

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

#include "aos/events/event_loop.h"
#include "aos/events/logging/log_writer.h"
#include "aos/util/filesystem_generated.h"
#include "frc/input/joystick_state_generated.h"

namespace frc::vision {

// The name of a log, which gets better once the match is known.
struct LogName {
  std::string MakeName() const;
  void Reset(std::string new_log_name);
  // Returns true if the name may have changed.
  bool Update(const frc::JoystickState &joystick_state);

  std::string log_name;
  int match_number = -1;
  int replay_number = -1;
  frc::MatchType match_type = frc::MatchType::kNone;
  std::string event_name;
};

// Logs everything while the robot is enabled and for a bit of time after, if
// there's enough disk space, and says which logs it starts and finishes (see
// frc/logs/log_ledger.h).  image_logger is this on the robot; it's a library to
// be tested, and simulated, too.
class ImageLogger {
 public:
  struct Options {
    // If not 0, rotate the logger after this many seconds.
    double rotate_every = 0.0;
    // Continue logging if disabled for this many seconds or less.
    double disabled_time = 5.0;
    // Write using O_DIRECT.
    bool direct = false;
    // Ignore the disabled signal and log all the time.
    bool always_log = false;
    // Names a new log: its folder, or nullopt if there's nowhere to log yet.
    std::function<std::optional<std::string>()> next_log_name;
    // Called with the name of the log's folder, without its path, when it's
    // renamed for its match.
    std::function<void(const std::string &)> on_rename;
  };

  ImageLogger(aos::EventLoop *event_loop, Options options);
  ImageLogger(const ImageLogger &) = delete;
  ImageLogger &operator=(const ImageLogger &) = delete;
  // Closes the log, if there is one.
  ~ImageLogger();

  bool logging() const { return logging_; }

 private:
  void HandleJoystickState(const frc::JoystickState &joystick_state);
  void StopLogging();

  aos::EventLoop *const event_loop_;
  const Options options_;
  aos::Fetcher<aos::util::FilesystemStatus> filesystem_status_;

  bool logging_ = false;
  bool enabled_ = false;
  aos::monotonic_clock::time_point last_disable_time_ =
      aos::monotonic_clock::min_time;
  aos::monotonic_clock::time_point last_rotation_time_;
  aos::monotonic_clock::time_point start_time_;
  // The last known in this log.
  frc::Alliance alliance_ = frc::Alliance::kInvalid;
  aos::logger::Logger logger_;

  LogName log_name_accumulator_;
  aos::logger::MultiNodeFilesLogNamer *current_log_namer_ = nullptr;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CAMERA_IMAGE_LOGGER_LIB_H_
