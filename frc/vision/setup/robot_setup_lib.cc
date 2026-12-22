#include "frc/vision/setup/robot_setup_lib.h"

#include <algorithm>
#include <chrono>

#include "absl/log/absl_log.h"
#include "absl/strings/ascii.h"
#include "absl/strings/str_cat.h"

#include "aos/configuration.h"
#include "aos/flatbuffer_merge.h"

namespace frc::vision {
namespace {

constexpr std::chrono::milliseconds kPollPeriod(100);
// How long to wait for the programs to stop, and for the new constants.  The
// constants can take a while, because vision_constants_sender waits for a
// camera.
constexpr std::chrono::seconds kStopTimeout(10);
constexpr std::chrono::seconds kConstantsTimeout(20);
constexpr size_t kMaxNameLength = 32;

}  // namespace

bool IsRobotName(std::string_view name) {
  return !name.empty() && name.size() <= kMaxNameLength &&
         std::all_of(name.begin(), name.end(), [](char c) {
           return absl::ascii_isalnum(static_cast<unsigned char>(c)) ||
                  c == '-' || c == '_';
         });
}

RobotSetupServer::RobotSetupServer(
    aos::EventLoop *event_loop,
    aos::FlatbufferDetachedBuffer<CameraConstantsList> constants,
    Options options)
    : event_loop_(event_loop),
      constants_(std::move(constants)),
      options_(std::move(options)),
      status_sender_(event_loop->MakeSender<RobotSetupStatus>("/robot_setup")),
      starter_sender_(event_loop->MakeSender<aos::starter::StarterRpc>("/aos")),
      starter_fetcher_(event_loop->MakeFetcher<aos::starter::Status>("/aos")),
      constants_fetcher_(
          event_loop->MakeFetcher<CameraConstants>("/constants")),
      saved_(ReadRobotSetup(options_.setup_file)) {
  event_loop->MakeWatcher(
      "/robot_setup", [this](const RobotSetup &setup) { HandleSetup(setup); });
  poll_timer_ = event_loop->AddTimer([this]() { Poll(); });
  poll_timer_->set_name("restart");
  aos::TimerHandler *const status_timer =
      event_loop->AddTimer([this]() { SendStatus(); });
  status_timer->set_name("status");
  event_loop->OnRun([this, status_timer]() {
    status_timer->Schedule(event_loop_->monotonic_now(),
                           std::chrono::seconds(1));
  });
}

void RobotSetupServer::HandleSetup(const RobotSetup &setup) {
  if (state_ != State::kIdle) {
    // The page shows that it's restarting, and doesn't send another until it's
    // done.
    ABSL_LOG(WARNING) << "Ignoring a setup while restarting for the last";
    return;
  }
  if (!setup.has_robot_name() ||
      !IsRobotName(setup.robot_name()->string_view())) {
    error_ = absl::StrCat("A robot's name is up to ", kMaxNameLength,
                          " letters, digits, - and _");
    SendStatus();
    return;
  }
  if (!WriteRobotSetup(options_.setup_file, setup)) {
    error_ = absl::StrCat("Couldn't write ", options_.setup_file);
    ABSL_LOG(ERROR) << error_;
    SendStatus();
    return;
  }
  saved_ = aos::CopyFlatBuffer(&setup);
  error_.clear();
  ABSL_LOG(INFO) << "Set up as \"" << setup.robot_name()->string_view()
                 << "\"; restarting";

  // Only stop the programs which aren't already stopped, so that the others
  // stay off.
  stopped_.clear();
  starter_fetcher_.Fetch();
  for (const std::string &name : options_.constants_users) {
    if (starter_fetcher_.get() != nullptr && !Stopped(name)) {
      stopped_.push_back(name);
      Command(aos::starter::Command::STOP, name);
    }
  }
  state_ = State::kStopping;
  state_start_ = event_loop_->monotonic_now();
  poll_timer_->Schedule(state_start_ + kPollPeriod, kPollPeriod);
  SendStatus();
}

void RobotSetupServer::Poll() {
  const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
  switch (state_) {
    case State::kIdle:
      return;
    case State::kStopping: {
      starter_fetcher_.Fetch();
      const bool stopped = std::all_of(
          stopped_.begin(), stopped_.end(),
          [this](const std::string &name) { return Stopped(name); });
      if (!stopped && now < state_start_ + kStopTimeout) {
        return;
      }
      // /constants can only hold one message per channel storage duration.  If
      // another setup was sent right after the last one, wait for that long.
      // Otherwise, vision_constants_sender would crash when it sends.
      constants_fetcher_.Fetch();
      if (constants_fetcher_.get() != nullptr &&
          now <= constants_fetcher_.context().monotonic_event_time +
                     aos::configuration::ChannelStorageDuration(
                         event_loop_->configuration(),
                         constants_fetcher_.channel()) +
                     kPollPeriod) {
        return;
      }
      Command(aos::starter::Command::RESTART, options_.constants_sender);
      state_ = State::kSending;
      state_start_ = now;
      return;
    }
    case State::kSending: {
      constants_fetcher_.Fetch();
      const bool sent =
          constants_fetcher_.get() != nullptr &&
          constants_fetcher_.context().monotonic_event_time >= state_start_;
      if (!sent && now < state_start_ + kConstantsTimeout) {
        return;
      }
      if (!sent) {
        error_ = absl::StrCat(options_.constants_sender,
                              " didn't send the constants; see its log");
        ABSL_LOG(ERROR) << error_;
      }
      // Start the programs even if the constants weren't sent, so that the
      // robot isn't left without them.
      for (const std::string &name : stopped_) {
        Command(aos::starter::Command::START, name);
      }
      stopped_.clear();
      state_ = State::kIdle;
      poll_timer_->Disable();
      SendStatus();
      return;
    }
  }
}

bool RobotSetupServer::Stopped(std::string_view name) {
  if (starter_fetcher_.get() == nullptr || !starter_fetcher_->has_statuses()) {
    return false;
  }
  for (const aos::starter::ApplicationStatus *status :
       *starter_fetcher_->statuses()) {
    if (status->has_name() && status->name()->string_view() == name) {
      return status->state() == aos::starter::State::STOPPED;
    }
  }
  // This robot doesn't have this program.
  return true;
}

void RobotSetupServer::Command(aos::starter::Command command,
                               std::string_view name) {
  auto builder = starter_sender_.MakeBuilder();
  const auto name_offset = builder.fbb()->CreateString(name);
  aos::starter::StarterRpc::Builder rpc =
      builder.MakeBuilder<aos::starter::StarterRpc>();
  rpc.add_command(command);
  rpc.add_name(name_offset);
  builder.CheckOk(builder.Send(rpc.Finish()));
}

void RobotSetupServer::SendStatus() {
  const std::vector<std::optional<CameraModel>> detected =
      options_.detect_cameras();
  const RobotName name = ChooseRobotName(saved(), options_.robotname);
  const TeamAndCameraConstants *const robot =
      FindRobot(constants_.message(), options_.team, name.name);
  const std::string_view node =
      event_loop_->node() == nullptr
          ? std::string_view()
          : event_loop_->node()->name()->string_view();

  auto builder = status_sender_.MakeBuilder();
  std::vector<flatbuffers::Offset<CameraSetup>> cameras;
  for (size_t i = 0; i < detected.size(); ++i) {
    const calibration::CameraCalibration *const calibration =
        robot == nullptr ? nullptr : FindCalibration(*robot->data(), node, i);
    CameraSetup::Builder camera = builder.MakeBuilder<CameraSetup>();
    camera.add_camera_number(i);
    camera.add_connected(detected[i].has_value());
    camera.add_model(detected[i].value_or(CameraModel::UNKNOWN));
    camera.add_has_calibration(calibration != nullptr);
    camera.add_has_position(calibration != nullptr &&
                            HasPosition(*calibration));
    cameras.push_back(camera.Finish());
  }
  const auto cameras_offset = builder.fbb()->CreateVector(cameras);
  const auto name_offset = builder.fbb()->CreateString(name.name);
  const auto error_offset = builder.fbb()->CreateString(error_);
  RobotSetupStatus::Builder status = builder.MakeBuilder<RobotSetupStatus>();
  status.add_team(options_.team);
  status.add_robot_name(name_offset);
  status.add_name_source(name.source);
  status.add_committed(robot != nullptr);
  status.add_camera_model(ChooseCameraModel(detected, saved()));
  status.add_cameras(cameras_offset);
  status.add_restarting(state_ != State::kIdle);
  status.add_error(error_offset);
  builder.CheckOk(builder.Send(status.Finish()));
}

}  // namespace frc::vision
