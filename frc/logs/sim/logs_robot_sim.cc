// A robot that logs, simulated, for trying the log page and logs_server without
// one.  On a Mac or Linux:
//
//   bazel run -c opt //frc/logs/sim:logs_robot_sim
//
// then open https://localhost:8443/logs.html (the certificate is a test one, so
// the browser warns), and type commands: "help" lists them.
//
// Runs, on one SimulatedEventLoopFactory in real time, with the vision robot's
// configuration:
//   - robot_server, with its arguments from the configuration, over HTTPS;
//   - image_logger (frc/vision/camera/image_logger_lib.h), writing real logs;
// and in place of the hardware:
//   - the driver station: JoystickState, as the commands say;
//   - two cameras, sending frames that don't compress, so logs have some size;
//   - starter, saying whether image_logger is running, and the battery;
//   - the disk's free space, as image_logger is told it.
//
// It keeps its logs in --dir, so stopping it and starting it again is the robot
// rebooting, and "power off" is losing power.

#include <unistd.h>

#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/ascii.h"
#include "absl/strings/numbers.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"
#include "absl/strings/str_join.h"
#include "absl/strings/str_split.h"
#include "absl/time/clock.h"
#include "absl/time/time.h"

#include "aos/configuration.h"
#include "aos/events/simulated_event_loop.h"
#include "aos/events/tokio_simulation.h"
#include "aos/flatbuffer_merge.h"
#include "aos/init.h"
#include "aos/logging/log_message_generated.h"
#include "aos/starter/starter_generated.h"
#include "aos/util/filesystem_generated.h"
#include "frc/input/joystick_state_generated.h"
#include "frc/input/robot_state_generated.h"
#include "frc/logs/log_manager.h"
#include "frc/vision/camera/image_logger_lib.h"
#include "frc/vision/vision_generated.h"

ABSL_FLAG(std::string, config, "frc/vision/aos_config.json",
          "The robot's AOS configuration.");
ABSL_FLAG(std::string, dir, "",
          "Where the robot keeps its logs.  logs_robot_sim in the temporary "
          "folder by default.");
ABSL_FLAG(uint16_t, https_port, 8443, "robot_server's HTTPS port.");
ABSL_FLAG(uint16_t, http_port, 8081, "robot_server's HTTP port.");
ABSL_FLAG(double, camera_rate, 5.0,
          "Camera frames a second, 2 MB each; 0 for none.");
ABSL_FLAG(double, min_free_gib, 1.0,
          "robot_server's --logs-min-free-bytes, in GiB.  The robot's 55 is "
          "more than many laptops have.  A huge one tries running out.");
ABSL_FLAG(std::string, tls_testdata, "aos/network/robot_server/testdata",
          "Test certificates: one for localhost, and the CA it's from.");
ABSL_FLAG(std::string, log_manager, "frc/logs/log_manager", "log_manager.");
ABSL_FLAG(std::string, data_dir, "frc/logs/www", "The pages.");

extern "C" {
// From frc/vision/server/lib.rs, the robot_server that the vision robot runs.
bool vision_server_add_to_simulation_with_flags(
    aos_tokio_simulation_t *simulation, aos_event_loop_t *event_loop,
    const uint8_t *config, size_t config_size, int argc, const char **argv);
}

namespace frc::logs {
namespace {

namespace fs = std::filesystem;

constexpr char kHelp[] = R"(Commands:
  enable            the robot is enabled, in teleop
  auto              it's enabled, in auto
  disable
  match <number>    it's on the field for this qualification match; 0 for none
  logger stop       stops image_logger, as starter does
  logger start
  disk full         image_logger is told there's too little space to log
  disk ok
  camera stop       camera 1 stops sending
  camera start
  brownout          the robot browns out for half a second
  error             a program logs an error
  crash             a program logs a fatal error
  power off         stops at once, as losing power does; run it again to reboot
  status
  quit)";

// Lines typed, read on their own thread, since reading blocks.
class Commands {
 public:
  Commands() {
    std::thread([this]() {
      std::string line;
      while (std::getline(std::cin, line)) {
        std::unique_lock lock(mutex_);
        lines_.push_back(line);
      }
    }).detach();
  }

  std::vector<std::string> Take() {
    std::unique_lock lock(mutex_);
    return std::exchange(lines_, {});
  }

 private:
  std::mutex mutex_;
  std::vector<std::string> lines_;
};

// image_logger, as an application of the simulation, so it can be stopped.
class LoggerApplication {
 public:
  LoggerApplication(aos::EventLoop *event_loop, fs::path log_dir)
      : logger_(
            event_loop,
            {.rotate_every = 5.0,
             .disabled_time = 10.0,
             .next_log_name =
                 [log_dir]() {
                   // As aos/logging/log_namer.h names them,
                   // which is only for Linux.
                   const auto logs = ListLogs(log_dir.string());
                   const std::string name = absl::StrCat(
                       "image_log-",
                       absl::StrFormat("%03d",
                                       logs.empty() ? 0 : logs[0].index + 1),
                       "_",
                       absl::FormatTime("%Y-%m-%d_%H-%M-%S", absl::Now(),
                                        absl::LocalTimeZone()));
                   Link(log_dir, name + "/");
                   return std::optional((log_dir / name).string());
                 },
             .on_rename =
                 [log_dir](const std::string &name) { Link(log_dir, name); }}) {
  }

  bool logging() const { return logger_.logging(); }

 private:
  static void Link(const fs::path &log_dir, const std::string &target) {
    const fs::path link = log_dir / "image_log-current";
    std::error_code ec;
    fs::remove(link, ec);
    fs::create_directory_symlink(target, link, ec);
  }

  frc::vision::ImageLogger logger_;
};

class SimulatedRobot {
 public:
  SimulatedRobot(aos::SimulatedEventLoopFactory *factory,
                 aos::EventLoop *event_loop, const aos::Node *node,
                 fs::path log_dir)
      : factory_(factory),
        event_loop_(event_loop),
        node_(node),
        log_dir_(std::move(log_dir)),
        joystick_sender_(event_loop->MakeSender<frc::JoystickState>("/frc")),
        filesystem_sender_(
            event_loop->MakeSender<aos::util::FilesystemStatus>("/aos")),
        starter_sender_(event_loop->MakeSender<aos::starter::Status>("/aos")),
        robot_state_sender_(event_loop->MakeSender<frc::RobotState>("/frc")),
        log_sender_(
            event_loop->MakeSender<aos::logging::LogMessageFbs>("/aos")),
        camera_senders_{
            event_loop->MakeSender<frc::vision::CameraImage>("/camera0"),
            event_loop->MakeSender<frc::vision::CameraImage>("/camera1")} {
    std::mt19937 random(971);
    noise_.resize(kRows * kCols);
    for (uint8_t &pixel : noise_) pixel = random();
    StartLogger();
    event_loop->AddPhasedLoop(
        [this](int) {
          for (const std::string &line : commands_.Take()) Handle(line);
          SendJoystickState();
          SendRobotState();
        },
        std::chrono::milliseconds(20));
    event_loop->AddPhasedLoop(
        [this](int) {
          SendFilesystemStatus();
          SendStarterStatus();
        },
        std::chrono::seconds(1));
    if (const double rate = absl::GetFlag(FLAGS_camera_rate); rate > 0) {
      event_loop->AddPhasedLoop(
          [this](int) {
            SendImage(&camera_senders_[0]);
            if (camera_1_) SendImage(&camera_senders_[1]);
          },
          std::chrono::nanoseconds(static_cast<int64_t>(1e9 / rate)));
    }
  }

 private:
  static constexpr int kRows = 1304, kCols = 1600;

  void StartLogger() {
    logger_ = factory_->GetNodeEventLoopFactory(node_)
                  ->AlwaysStart<LoggerApplication>("image_logger", log_dir_);
  }

  void Handle(std::string_view line) {
    const std::string command =
        absl::StrJoin(absl::StrSplit(absl::AsciiStrToLower(line), ' ',
                                     absl::SkipWhitespace()),
                      " ");
    const std::vector<std::string_view> words = absl::StrSplit(command, ' ');
    int match;
    if (command.empty()) {
      return;
    } else if (command == "enable" || command == "auto" ||
               command == "disable") {
      enabled_ = command != "disable";
      autonomous_ = command == "auto";
    } else if (words.size() == 2 && words[0] == "match" &&
               absl::SimpleAtoi(words[1], &match) && match >= 0) {
      match_ = match;
    } else if (command == "logger stop" || command == "logger start") {
      // The simulation is running, so this needs its leave.
      factory_->AllowApplicationCreationDuring([&]() {
        if (command == "logger stop" && logger_ != nullptr) {
          factory_->GetNodeEventLoopFactory(node_)->Stop(logger_);
          logger_ = nullptr;
        } else if (command == "logger start" && logger_ == nullptr) {
          StartLogger();
        }
      });
    } else if (command == "disk full" || command == "disk ok") {
      // image_logger hears within a second; the channel allows one a second.
      disk_full_ = command == "disk full";
    } else if (command == "camera stop" || command == "camera start") {
      camera_1_ = command == "camera start";
    } else if (command == "brownout") {
      brownout_until_ =
          event_loop_->monotonic_now() + std::chrono::milliseconds(500);
    } else if (command == "error") {
      SendLogMessage(aos::logging::Level::kERROR, "Lost the CAN bus");
    } else if (command == "crash") {
      SendLogMessage(aos::logging::Level::kFATAL, "Check failed: x == y");
    } else if (command == "power off") {
      std::cout << "Power off" << std::endl;
      _exit(0);
    } else if (command == "quit") {
      // Closes the log, as starter does at shutdown.
      factory_->Exit();
    } else if (command != "status") {
      std::cout << kHelp << std::endl;
      return;
    }
    std::cout << (!enabled_     ? "Disabled"
                  : autonomous_ ? "Enabled in auto"
                                : "Enabled")
              << ", "
              << (match_ > 0 ? absl::StrCat("match ", match_) : "no match")
              << ", logger " << (logger_ != nullptr ? "running" : "stopped")
              << ", disk " << (disk_full_ ? "full" : "ok") << ", camera 1 "
              << (camera_1_ ? "on" : "off") << std::endl;
  }

  void SendJoystickState() {
    auto builder = joystick_sender_.MakeBuilder();
    const auto event_name = builder.fbb()->CreateString("sim");
    frc::JoystickState::Builder state(*builder.fbb());
    state.add_enabled(enabled_);
    state.add_autonomous(autonomous_);
    state.add_alliance(frc::Alliance::kBlue);
    if (match_ > 0) {
      state.add_match_type(frc::MatchType::kQualification);
      state.add_match_number(match_);
      state.add_replay_number(1);
      state.add_event_name(event_name);
      state.add_fms_attached(true);
    }
    builder.CheckOk(builder.Send(state.Finish()));
  }

  // Working the robot pulls the battery down.
  void SendRobotState() {
    const bool browned_out = event_loop_->monotonic_now() < brownout_until_;
    auto builder = robot_state_sender_.MakeBuilder();
    frc::RobotState::Builder state(*builder.fbb());
    state.add_browned_out(browned_out);
    const double seconds = aos::time::DurationInSeconds(
        event_loop_->monotonic_now().time_since_epoch());
    state.add_voltage_battery(browned_out ? 6.2
                              : enabled_  ? 11.2 + 0.8 * std::sin(3.0 * seconds)
                                          : 12.6);
    builder.CheckOk(builder.Send(state.Finish()));
  }

  void SendLogMessage(aos::logging::Level level, std::string_view text) {
    auto builder = log_sender_.MakeBuilder();
    const auto message = builder.fbb()->CreateString(text);
    const auto name = builder.fbb()->CreateString("superstructure");
    aos::logging::LogMessageFbs::Builder log(*builder.fbb());
    log.add_message(message);
    log.add_name(name);
    log.add_level(level);
    builder.CheckOk(builder.Send(log.Finish()));
  }

  void SendStarterStatus() {
    auto builder = starter_sender_.MakeBuilder();
    const auto name = builder.fbb()->CreateString("image_logger");
    aos::starter::ApplicationStatus::Builder app(*builder.fbb());
    app.add_name(name);
    app.add_state(logger_ != nullptr ? aos::starter::State::RUNNING
                                     : aos::starter::State::STOPPED);
    const auto apps = builder.fbb()->CreateVector(
        std::vector<flatbuffers::Offset<aos::starter::ApplicationStatus>>{
            app.Finish()});
    aos::starter::Status::Builder status(*builder.fbb());
    status.add_statuses(apps);
    builder.CheckOk(builder.Send(status.Finish()));
  }

  void SendFilesystemStatus() {
    auto builder = filesystem_sender_.MakeBuilder();
    const auto path = builder.fbb()->CreateString("/");
    aos::util::Filesystem::Builder filesystem(*builder.fbb());
    filesystem.add_path(path);
    filesystem.add_free_space((disk_full_ ? 40ull : 400ull) << 30);
    const auto list = builder.fbb()->CreateVector(
        std::vector<flatbuffers::Offset<aos::util::Filesystem>>{
            filesystem.Finish()});
    aos::util::FilesystemStatus::Builder status(*builder.fbb());
    status.add_filesystems(list);
    builder.CheckOk(builder.Send(status.Finish()));
  }

  void SendImage(aos::Sender<frc::vision::CameraImage> *sender) {
    auto builder = sender->MakeBuilder();
    const auto data = builder.fbb()->CreateVector(noise_.data(), noise_.size());
    frc::vision::CameraImage::Builder image(*builder.fbb());
    image.add_rows(kRows);
    image.add_cols(kCols);
    image.add_format(frc::vision::ImageFormat::MONO8);
    image.add_data(data);
    image.add_monotonic_timestamp_ns(
        event_loop_->monotonic_now().time_since_epoch().count());
    builder.CheckOk(builder.Send(image.Finish()));
  }

  aos::SimulatedEventLoopFactory *const factory_;
  aos::EventLoop *const event_loop_;
  const aos::Node *const node_;
  const fs::path log_dir_;
  aos::Sender<frc::JoystickState> joystick_sender_;
  aos::Sender<aos::util::FilesystemStatus> filesystem_sender_;
  aos::Sender<aos::starter::Status> starter_sender_;
  aos::Sender<frc::RobotState> robot_state_sender_;
  aos::Sender<aos::logging::LogMessageFbs> log_sender_;
  std::array<aos::Sender<frc::vision::CameraImage>, 2> camera_senders_;
  std::vector<uint8_t> noise_;
  Commands commands_;

  // Running unless it's been stopped, owned by the simulation.
  LoggerApplication *logger_ = nullptr;
  bool enabled_ = false;
  bool autonomous_ = false;
  bool camera_1_ = true;
  aos::monotonic_clock::time_point brownout_until_ =
      aos::monotonic_clock::min_time;
  int match_ = 0;
  bool disk_full_ = false;
};

// robot_server's arguments in the configuration, with this simulation's ports
// and folders.
std::vector<std::string> RobotServerArgs(const aos::Configuration *config,
                                         const fs::path &log_dir,
                                         const fs::path &tls_dir) {
  std::vector<std::string> args = {"robot_server"};
  for (const aos::Application *application : *config->applications()) {
    if (application->name()->string_view() == "robot_server" &&
        application->has_args()) {
      for (const flatbuffers::String *arg : *application->args()) {
        if (!arg->string_view().starts_with("--logs-dir=")) {
          args.push_back(arg->str());
        }
      }
    }
  }
  args.push_back(absl::StrCat("--logs-dir=", log_dir.string()));
  args.push_back(
      absl::StrCat("--log-manager=",
                   fs::absolute(absl::GetFlag(FLAGS_log_manager)).string()));
  args.push_back(absl::StrCat(
      "--logs-min-free-bytes=",
      static_cast<uint64_t>(absl::GetFlag(FLAGS_min_free_gib) * (1ull << 30))));
  args.push_back(
      absl::StrCat("--https-port=", absl::GetFlag(FLAGS_https_port)));
  args.push_back(absl::StrCat("--http-port=", absl::GetFlag(FLAGS_http_port)));
  args.push_back(absl::StrCat("--data-dir=", absl::GetFlag(FLAGS_data_dir)));
  args.push_back(absl::StrCat("--tls-dir=", tls_dir.string()));
  return args;
}

int Main() {
  const fs::path dir = absl::GetFlag(FLAGS_dir).empty()
                           ? fs::temp_directory_path() / "logs_robot_sim"
                           : fs::path(absl::GetFlag(FLAGS_dir));
  const fs::path log_dir = dir / "logs", tls_dir = dir / "tls";
  fs::create_directories(log_dir);
  fs::create_directories(tls_dir);
  for (const auto &[from, to] :
       {std::pair("server-a-chain.crt", "server-chain.crt"),
        std::pair("server-a.key", "server.key"),
        std::pair("ca.crt", "ca.crt")}) {
    // Without copying the mode, which can be read-only.
    std::ifstream in(fs::path(absl::GetFlag(FLAGS_tls_testdata)) / from,
                     std::ios::binary);
    std::ofstream out(tls_dir / to, std::ios::binary);
    out << in.rdbuf();
    ABSL_CHECK(in && out) << ": Can't copy " << from;
  }

  const aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));
  aos::SimulatedEventLoopFactory factory(&config.message());
  factory.SetRealtimeReplayRate(1.0);
  const aos::Node *node =
      aos::configuration::GetNode(&config.message(), "orin");
  factory.GetNodeEventLoopFactory(node)->SetRealtimeOffset(
      aos::monotonic_clock::epoch(), aos::realtime_clock::now());

  std::unique_ptr<aos::EventLoop> robot_loop =
      factory.MakeEventLoop("simulated_robot", node);
  SimulatedRobot robot(&factory, robot_loop.get(), node, log_dir);

  aos::TokioSimulation simulation(&factory);
  std::unique_ptr<aos::EventLoop> server_loop =
      factory.MakeEventLoop("robot_server", node);
  const aos::FlatbufferDetachedBuffer<aos::Configuration> server_config =
      aos::CopyFlatBuffer(server_loop->configuration());
  const std::vector<std::string> args =
      RobotServerArgs(&config.message(), log_dir, tls_dir);
  std::vector<const char *> argv;
  for (const std::string &arg : args) argv.push_back(arg.c_str());
  ABSL_CHECK(vision_server_add_to_simulation_with_flags(
      simulation.get(), aos::TokioSimulation::ForRust(server_loop.get()),
      server_config.span().data(), server_config.span().size(), argv.size(),
      argv.data()))
      << ": robot_server couldn't start";

  const uint16_t port = absl::GetFlag(FLAGS_https_port);
  std::cout << "Logs are in " << log_dir.string()
            << "\n\nThe robot's page: https://localhost:" << port
            << "/logs.html"
            << "\n\nThe laptop's, at http://localhost:8080/, from another "
               "terminal:\n"
            << "  bazel run //aos/network/robot_server:logs_server -- \\\n"
            << "      --robot=https://localhost:" << port << " \\\n"
            << "      --robot-ca=" << (tls_dir / "ca.crt").string() << " \\\n"
            << "      --log-dir=" << (dir / "laptop").string() << "\n\n"
            << kHelp << std::endl;
  simulation.Run();
  return 0;
}

}  // namespace
}  // namespace frc::logs

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);
  return frc::logs::Main();
}
