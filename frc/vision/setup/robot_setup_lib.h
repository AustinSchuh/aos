#ifndef FRC_VISION_SETUP_ROBOT_SETUP_LIB_H_
#define FRC_VISION_SETUP_ROBOT_SETUP_LIB_H_

#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "aos/events/event_loop.h"
#include "aos/flatbuffers.h"
#include "aos/starter/starter_generated.h"
#include "aos/starter/starter_rpc_generated.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_constants_list_generated.h"
#include "frc/vision/setup/robot_constants.h"
#include "frc/vision/setup/robot_setup_generated.h"
#include "frc/vision/setup/robot_setup_status_generated.h"

namespace frc::vision {

// Returns whether `name` is a valid robot name.  It must have 1 to 32
// characters, which can be letters, digits, - and _.
bool IsRobotName(std::string_view name);

// Lets the web page name the robot and choose its camera model.
//
// This sends a RobotSetupStatus on /robot_setup once a second.  When it gets a
// RobotSetup on /robot_setup, it saves it to setup_file, which lasts across
// restarts and deploys.  Then it restarts the programs which use the constants.
//
// Programs can't take new constants while they are running (see
// ConstantsFetcher).  So this stops the ones which are running, runs
// vision_constants_sender to send the new constants, and then starts them
// again.
class RobotSetupServer {
 public:
  struct Options {
    // Where the setup is saved, as RobotSetup JSON.
    std::string setup_file;
    // The contents of the robotname file, if there is one.
    std::optional<std::string> robotname;
    uint32_t team;
    // Returns the model of each camera which is plugged in, by camera number.
    std::function<std::vector<std::optional<CameraModel>>()> detect_cameras;
    // The names of the program which sends the constants, and of those which
    // use them.
    std::string constants_sender = "vision_constants_sender";
    std::vector<std::string> constants_users;
  };

  RobotSetupServer(aos::EventLoop *event_loop,
                   aos::FlatbufferDetachedBuffer<CameraConstantsList> constants,
                   Options options);

 private:
  enum class State {
    kIdle,
    // Waiting for the programs which use the constants to stop.
    kStopping,
    // Waiting for the new constants to be sent.
    kSending,
  };

  void HandleSetup(const RobotSetup &setup);
  // Advances to the next state, once what this state is waiting for has
  // happened.
  void Poll();
  void SendStatus();
  void Command(aos::starter::Command command, std::string_view name);
  // Returns whether starterd reports that `name` is stopped, or doesn't know
  // about it.  Returns false if there is no status from starterd yet.
  bool Stopped(std::string_view name);
  const RobotSetup *saved() const {
    return saved_.has_value() ? &saved_->message() : nullptr;
  }

  aos::EventLoop *const event_loop_;
  const aos::FlatbufferDetachedBuffer<CameraConstantsList> constants_;
  const Options options_;
  aos::Sender<RobotSetupStatus> status_sender_;
  aos::Sender<aos::starter::StarterRpc> starter_sender_;
  aos::Fetcher<aos::starter::Status> starter_fetcher_;
  aos::Fetcher<CameraConstants> constants_fetcher_;
  aos::TimerHandler *poll_timer_;

  std::optional<aos::FlatbufferDetachedBuffer<RobotSetup>> saved_;
  std::string error_;
  State state_ = State::kIdle;
  // The programs which were stopped, and need to be started again.
  std::vector<std::string> stopped_;
  aos::monotonic_clock::time_point state_start_ =
      aos::monotonic_clock::min_time;
};

}  // namespace frc::vision

#endif  // FRC_VISION_SETUP_ROBOT_SETUP_LIB_H_
