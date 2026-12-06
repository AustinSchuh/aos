// The vision robot, simulated, for using and testing its pages end to end on a
// laptop or a test machine:
//
//   bazel run //frc/vision/sim:vision_robot_sim -- --data_dir=/tmp/www ...
//
// Runs, on one SimulatedEventLoopFactory in real time, the robot's own
// applications with the robot's configuration:
//   - robot_server, started with its arguments from the configuration (its
//     sendable channels and calibration session) on the ports given here,
//     over HTTPS with --tls_dir's certificate;
//   - web_proxy, which the robot's pages' data channels come through;
//   - calibration_server, started and stopped by robot_server through starter,
//     as on the robot;
//   - field_side_exposure_adjuster, with the exposure and gain the page sets;
//   - camera_streamer, streaming the cameras to the page over WebRTC;
//   - the vision constants, for --robot_name, from constants.json;
// and in place of the hardware:
//   - cameras: each of --cameras shows a ChArUco board (the calibration
//     server's default board), moving to a new pose every --pose_seconds, on
//     /cameraN/gray; while calibration_server is focusing, five focus targets
//     on a wall instead, going in and out of focus; while it's tuning, two
//     AprilTags, which, while the camera's settings ask for RAW, come as a
//     KAYETON camera's raw Bayer frames on /cameraN, under warm light, at the
//     analog gain set;
//   - starter: answers StarterRpc for calibration_server by running it, and
//     for the other applications by saying so; sends starter's Status.
//
// camera_streamer's GStreamer plugins, and their libraries, are the sysroot's:
// a machine without them runs it with, as the pages' end-to-end test does,
//   LD_LIBRARY_PATH=<sysroot>/usr/lib/x86_64-linux-gnu
//   GST_PLUGIN_SYSTEM_PATH_1_0=<sysroot>/usr/lib/x86_64-linux-gnu/gstreamer-1.0
//
// Prints "Serving <url>" once it is.

#include <stdlib.h>

#include <filesystem>
#include <iostream>
#include <map>
#include <random>

#include "absl/flags/declare.h"
#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_join.h"
#include "absl/strings/str_split.h"
#include "opencv2/aruco.hpp"
#include "opencv2/calib3d.hpp"

#include "aos/configuration.h"
#include "aos/events/simulated_event_loop.h"
#include "aos/events/tokio_simulation.h"
#include "aos/flatbuffer_merge.h"
#include "aos/init.h"
#include "aos/network/web_proxy.h"
#include "aos/starter/starter_generated.h"
#include "aos/starter/starter_rpc_generated.h"
#include "frc/constants/constants_sender_lib.h"
#include "frc/vision/calibration/calibration_server_lib.h"
#include "frc/vision/calibration/calibration_status_generated.h"
#include "frc/vision/calibration/charuco_rendering.h"
#include "frc/vision/calibration/focus_target.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_constants_list_generated.h"
#include "frc/vision/camera_settings_generated.h"
#include "frc/vision/field_side_exposure_adjuster_lib.h"
#include "frc/vision/util/charuco_board.h"
#include "frc/vision/vision_generated.h"

ABSL_FLAG(std::string, config, "frc/vision/aos_config.json",
          "The robot's AOS configuration.");
ABSL_FLAG(std::string, constants, "frc/vision/testdata/constants.json",
          "The vision constants.  The test robot's by default; a real "
          "robot's are in bazel-bin/frc/vision/constants.json.");
ABSL_FLAG(std::string, robot_name, "test",
          "The robot whose constants to send.");
ABSL_FLAG(uint16_t, team_number, 0, "Its team number.");
ABSL_FLAG(std::string, node, "orin", "The node.");
ABSL_FLAG(std::string, data_dir, "",
          "The pages, as robot_server and web_proxy serve them; writable: "
          "calibration_server writes into its calibration/.");
ABSL_FLAG(std::string, state_dir, "",
          "Where the robot keeps state: calibrations, boards, camera "
          "settings.");
ABSL_FLAG(std::string, tls_dir, "",
          "robot_server's certificate: server-chain.crt and server.key.");
ABSL_FLAG(uint16_t, https_port, 8443, "robot_server's HTTPS port.");
ABSL_FLAG(uint16_t, http_port, 8080, "robot_server's HTTP port.");
ABSL_FLAG(uint16_t, camera_streamer_port, 1190,
          "camera_streamer's signalling port, which robot_server proxies "
          "/cameras/ws to.");
ABSL_FLAG(std::string, camera_streamer_codec, "vp8",
          "camera_streamer's --codec: vp8, which every browser decodes, "
          "Chromium without its proprietary codecs too, or h264, as the "
          "robot streams.");
ABSL_FLAG(std::string, cameras, "0,2", "The cameras that show a board.");
ABSL_FLAG(double, pose_seconds, 1.0, "How long the board holds each pose.");
ABSL_DECLARE_FLAG(int32_t, proxy_port);

extern "C" {
// From aos/network/robot_server/lib.rs.
bool robot_server_add_to_simulation_with_flags(
    aos_tokio_simulation_t *simulation, aos_event_loop_t *event_loop,
    const uint8_t *config, size_t config_size, int argc, const char **argv);
// From frc/vision/streamer/server.rs.
bool camera_streamer_add_to_simulation_with_flags(
    aos_tokio_simulation_t *simulation, aos_event_loop_t *event_loop,
    const uint8_t *config, size_t config_size, int argc, const char **argv);
}

namespace frc::vision {
namespace {

constexpr int kWidth = 1600, kHeight = 1304;

// The board, as each camera sees it, at a few poses.
std::vector<cv::Mat> RenderPoses(int count) {
  const cv::Ptr<cv::aruco::CharucoBoard> board = MakeCharucoBoard(BoardSpec{});
  const cv::Mat K =
      (cv::Mat_<double>(3, 3) << 1000, 0, 800, 0, 1000, 652, 0, 0, 1);
  std::mt19937 random(971);
  std::uniform_real_distribution<double> tilt(-0.5, 0.5), shift(-0.25, 0.25),
      distance(0.9, 1.4);
  std::vector<cv::Mat> images;
  for (int i = 0; i < count; ++i) {
    const cv::Vec3d rvec(tilt(random), tilt(random), tilt(random) / 3);
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    const cv::Mat t =
        cv::Mat(cv::Vec3d(shift(random), shift(random), distance(random))) -
        R * cv::Mat(cv::Vec3d(0.28, 0.18, 0.0));
    images.push_back(testing::RenderBoard(board, K, cv::Size(kWidth, kHeight),
                                          rvec, cv::Vec3d(t), /*supersample=*/2)
                         .image);
  }
  return images;
}

// Five focus targets on a wall 1.2 m away, one in the middle and one toward
// each corner, as the Focus tab asks for them, blurred by a lens being turned
// through focus: a gaussian of each of `sigmas`.
std::vector<cv::Mat> RenderFocusTargets(const std::vector<double> &sigmas) {
  const cv::Matx33d K(1000, 0, 800, 0, 1000, 652, 0, 0, 1);
  constexpr double kPixelsPerMm = 4.0;
  cv::Mat wall(kHeight, kWidth, CV_8UC1, cv::Scalar(110));
  const std::array<cv::Point2d, 5> places = {
      cv::Point2d(0, 0), cv::Point2d(-0.55, -0.4), cv::Point2d(0.55, -0.4),
      cv::Point2d(-0.55, 0.4), cv::Point2d(0.55, 0.4)};
  for (int sheet = 0; sheet < 5; ++sheet) {
    const cv::Mat paper = RenderFocusTarget(sheet, kPixelsPerMm);
    const double m = 1.0 / kPixelsPerMm / 1000.0;
    const cv::Vec3d t(places[sheet].x - focus_target::kStarXMm / 1000.0,
                      places[sheet].y - focus_target::kStarYMm / 1000.0, 1.2);
    const cv::Matx33d H = K * cv::Matx33d(1, 0, t[0], 0, 1, t[1], 0, 0, t[2]) *
                          cv::Matx33d(m, 0, 0, 0, m, 0, 0, 0, 1);
    cv::Mat mask(paper.size(), CV_8UC1, cv::Scalar(255)), warped, where;
    cv::warpPerspective(paper, warped, cv::Mat(H), wall.size(), cv::INTER_AREA);
    cv::warpPerspective(mask, where, cv::Mat(H), wall.size(),
                        cv::INTER_NEAREST);
    warped.copyTo(wall, where);
  }
  std::vector<cv::Mat> images;
  for (double sigma : sigmas) {
    cv::Mat blurred;
    cv::GaussianBlur(wall, blurred, cv::Size(), sigma);
    images.push_back(blurred);
  }
  return images;
}

// Two 36h11 AprilTags on a gray wall, as reflectance, 0 to 1: what a camera
// being tuned looks at.
cv::Mat RenderTagScene() {
  cv::Mat scene(kHeight, kWidth, CV_32FC1, cv::Scalar(0.3));
  for (const auto &[id, x, y, side] :
       {std::array<int, 4>{3, 350, 400, 260}, {7, 1000, 600, 200}}) {
    const int margin = side / 3;
    scene(cv::Rect(x - margin, y - margin, side + 2 * margin,
                   side + 2 * margin)) = 0.8;
    cv::Mat marker;
#if CV_VERSION_MINOR >= 9
    cv::aruco::generateImageMarker(
        cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11), id,
        side, marker, 1);
#else
    cv::aruco::drawMarker(
        cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11), id,
        side, marker, 1);
#endif
    for (int r = 0; r < side; ++r) {
      for (int c = 0; c < side; ++c) {
        scene.at<float>(y + r, x + c) =
            marker.at<uint8_t>(r, c) > 127 ? 0.8f : 0.04f;
      }
    }
  }
  return scene;
}

// The cameras: each sends the board, at the current pose, ten times a second;
// or, while calibration_server is focusing, the focus targets, going in and
// out of focus.
class FakeCameras {
 public:
  FakeCameras(aos::EventLoop *event_loop, std::vector<int> cameras,
              std::chrono::milliseconds pose_period)
      : event_loop_(event_loop),
        poses_(RenderPoses(16)),
        focus_(RenderFocusTargets(
            {3.0, 2.4, 1.8, 1.2, 0.8, 0.6, 0.8, 1.2, 1.8, 2.4})),
        tag_scene_(RenderTagScene()),
        status_fetcher_(
            event_loop->MakeFetcher<calibration::Status>("/calibration")) {
    tag_scene_.convertTo(tag_gray_, CV_8UC1, 255.0);
    for (int camera : cameras) {
      senders_.push_back(event_loop->MakeSender<CameraImage>(
          absl::StrCat("/camera", camera, "/gray")));
      raw_senders_.push_back(
          event_loop->MakeSender<CameraImage>(absl::StrCat("/camera", camera)));
      settings_fetchers_.push_back(
          event_loop->MakeFetcher<CameraStreamSettings>(
              absl::StrCat("/camera", camera)));
    }
    aos::TimerHandler *frame = event_loop->AddTimer([this]() { Send(); });
    aos::TimerHandler *pose =
        event_loop->AddTimer([this]() { pose_ = (pose_ + 1) % poses_.size(); });
    event_loop->OnRun([this, frame, pose, pose_period]() {
      frame->Schedule(event_loop_->monotonic_now(),
                      std::chrono::milliseconds(100));
      pose->Schedule(event_loop_->monotonic_now() + pose_period, pose_period);
    });
  }

 private:
  void Send() {
    status_fetcher_.Fetch();
    const bool focusing =
        status_fetcher_.get() != nullptr &&
        status_fetcher_->state() == calibration::SessionState::FOCUSING;
    const bool tuning =
        status_fetcher_.get() != nullptr &&
        status_fetcher_->state() == calibration::SessionState::TUNING;
    // Turning through focus about every three seconds.
    const cv::Mat &image = tuning     ? tag_gray_
                           : focusing ? focus_[(frame_ / 3) % focus_.size()]
                                      : poses_[pose_];
    ++frame_;
    for (size_t i = 0; i < senders_.size(); ++i) {
      settings_fetchers_[i].Fetch();
      const CameraStreamSettings *settings = settings_fetchers_[i].get();
      if (tuning && settings != nullptr && settings->has_kayeton() &&
          settings->kayeton()->video_type() == KayetonVideoType::RAW) {
        SendRaw(&raw_senders_[i], settings->kayeton()->analog_gain());
        continue;
      }
      aos::Sender<CameraImage> &sender = senders_[i];
      auto builder = sender.MakeBuilder();
      const auto data = builder.fbb()->CreateVector(image.data, image.total());
      CameraImage::Builder message(*builder.fbb());
      message.add_rows(image.rows);
      message.add_cols(image.cols);
      message.add_format(ImageFormat::MONO8);
      message.add_data(data);
      message.add_monotonic_timestamp_ns(
          event_loop_->monotonic_now().time_since_epoch().count());
      builder.CheckOk(builder.Send(message.Finish()));
    }
  }

  // As a KAYETON camera streams raw, at its 1600x1200: GRBG, 10 bits in two
  // bytes, black at 42, under light warmer than daylight, at `gain`.
  void SendRaw(aos::Sender<CameraImage> *sender, double gain) {
    constexpr int kRawHeight = 1200;
    constexpr std::array<double, 3> kLight = {0.85, 1.0, 0.45};
    auto builder = sender->MakeBuilder();
    uint8_t *data;
    const auto data_offset = builder.fbb()->CreateUninitializedVector(
        2 * kWidth * kRawHeight, 1, &data);
    for (int y = 0; y < kRawHeight; ++y) {
      const float *row = tag_scene_.ptr<float>(y);
      for (int x = 0; x < kWidth; ++x) {
        const int channel = (y & 1) * 2 + (x & 1);
        const double light = channel == 1   ? kLight[0]
                             : channel == 2 ? kLight[2]
                                            : kLight[1];
        const int value = std::clamp(
            static_cast<int>(std::lround(42 + 120 * gain * light * row[x] +
                                         (x * 7 + y * 13 + frame_) % 3 - 1)),
            0, 1023);
        data[2 * (y * kWidth + x)] = value >> 2;
        data[2 * (y * kWidth + x) + 1] = value & 3;
      }
    }
    CameraImage::Builder message(*builder.fbb());
    message.add_rows(kRawHeight);
    message.add_cols(kWidth);
    message.add_format(ImageFormat::BAYER_GRBG10);
    message.add_data(data_offset);
    message.add_monotonic_timestamp_ns(
        event_loop_->monotonic_now().time_since_epoch().count());
    builder.CheckOk(builder.Send(message.Finish()));
  }

  aos::EventLoop *const event_loop_;
  const std::vector<cv::Mat> poses_;
  const std::vector<cv::Mat> focus_;
  const cv::Mat tag_scene_;
  cv::Mat tag_gray_;
  aos::Fetcher<calibration::Status> status_fetcher_;
  std::vector<aos::Sender<CameraImage>> senders_;
  std::vector<aos::Sender<CameraImage>> raw_senders_;
  std::vector<aos::Fetcher<CameraStreamSettings>> settings_fetchers_;
  size_t pose_ = 0;
  size_t frame_ = 0;
};

// Starter, for the applications this simulation has: runs calibration_server
// when told to, and says every application is in whatever state it was last
// told, starting as the configuration says.
class FakeStarter {
 public:
  FakeStarter(aos::SimulatedEventLoopFactory *factory,
              aos::EventLoop *event_loop, const aos::Node *node,
              CalibrationServer::Options calibration_options)
      : factory_(factory),
        event_loop_(event_loop),
        node_(node),
        calibration_options_(std::move(calibration_options)),
        status_sender_(event_loop->MakeSender<aos::starter::Status>("/aos")) {
    for (const aos::Application *application :
         *event_loop->configuration()->applications()) {
      const std::string name = application->name()->str();
      apps_[name] = {
          .running = !application->has_autostart() || application->autostart(),
          .pid = next_pid_++,
          .start_ns = 0};
    }
    event_loop->MakeWatcher(
        "/aos", [this](const aos::starter::StarterRpc &rpc) { Handle(rpc); });
    aos::TimerHandler *timer = event_loop->AddTimer([this]() { SendStatus(); });
    event_loop->OnRun([this, timer]() {
      timer->Schedule(event_loop_->monotonic_now(), std::chrono::seconds(1));
    });
  }

 private:
  struct App {
    bool running;
    uint32_t pid;
    int64_t start_ns;
  };

  void Handle(const aos::starter::StarterRpc &rpc) {
    const std::string name = rpc.name()->str();
    auto it = apps_.find(name);
    if (it == apps_.end()) {
      ABSL_LOG(WARNING) << "starter: no application " << name;
      return;
    }
    const bool start = rpc.command() != aos::starter::Command::STOP;
    ABSL_LOG(INFO) << "starter: "
                   << aos::starter::EnumNameCommand(rpc.command()) << " "
                   << name;
    if (name == "calibration_server") {
      // As starter would: stop it, and start a new one.  The simulation is
      // running, so either needs its leave: it pauses while they do.
      aos::NodeEventLoopFactory *node_factory =
          factory_->GetNodeEventLoopFactory(node_);
      factory_->AllowApplicationCreationDuring([&]() {
        if (calibration_server_ != nullptr) {
          node_factory->Stop(calibration_server_);
          calibration_server_ = nullptr;
        }
        if (start) {
          calibration_server_ = node_factory->AlwaysStart<CalibrationServer>(
              "calibration_server", calibration_options_);
        }
      });
    }
    App &app = it->second;
    if (start) {
      app.pid = next_pid_++;
      app.start_ns = event_loop_->monotonic_now().time_since_epoch().count();
    }
    app.running = start;
    SendStatus();
  }

  void SendStatus() {
    auto builder = status_sender_.MakeBuilder();
    std::vector<flatbuffers::Offset<aos::starter::ApplicationStatus>> statuses;
    for (const auto &[name, app] : apps_) {
      const auto name_offset = builder.fbb()->CreateString(name);
      aos::starter::ApplicationStatus::Builder status(*builder.fbb());
      status.add_name(name_offset);
      status.add_state(app.running ? aos::starter::State::RUNNING
                                   : aos::starter::State::STOPPED);
      status.add_pid(app.running ? app.pid : 0);
      status.add_last_start_time(app.start_ns);
      status.add_file_state(app.running ? aos::starter::FileState::NO_CHANGE
                                        : aos::starter::FileState::NOT_RUNNING);
      statuses.push_back(status.Finish());
    }
    const auto list = builder.fbb()->CreateVector(statuses);
    aos::starter::Status::Builder status(*builder.fbb());
    status.add_statuses(list);
    builder.CheckOk(builder.Send(status.Finish()));
  }

  aos::SimulatedEventLoopFactory *const factory_;
  aos::EventLoop *const event_loop_;
  const aos::Node *const node_;
  const CalibrationServer::Options calibration_options_;
  aos::Sender<aos::starter::Status> status_sender_;
  std::map<std::string, App> apps_;
  uint32_t next_pid_ = 1000;
  // Running when it's been started, owned by the simulation.
  CalibrationServer *calibration_server_ = nullptr;
};

// robot_server's arguments in the configuration, with this simulation's ports
// and folders.
std::vector<std::string> RobotServerArgs(const aos::Configuration *config) {
  std::vector<std::string> args = {"robot_server"};
  for (const aos::Application *application : *config->applications()) {
    if (application->name()->string_view() == "robot_server" &&
        application->has_args()) {
      for (const flatbuffers::String *arg : *application->args()) {
        args.push_back(arg->str());
      }
    }
  }
  args.push_back(
      absl::StrCat("--https-port=", absl::GetFlag(FLAGS_https_port)));
  args.push_back(absl::StrCat("--http-port=", absl::GetFlag(FLAGS_http_port)));
  args.push_back(absl::StrCat("--data-dir=", absl::GetFlag(FLAGS_data_dir)));
  args.push_back(absl::StrCat("--tls-dir=", absl::GetFlag(FLAGS_tls_dir)));
  args.push_back(
      absl::StrCat("--web-proxy-port=", absl::GetFlag(FLAGS_proxy_port)));
  args.push_back(absl::StrCat("--camera-streamer-port=",
                              absl::GetFlag(FLAGS_camera_streamer_port)));
  return args;
}

// Runs `add`, one of the Rust applications' *_add_to_simulation_with_flags, on
// `event_loop` with `args`, its command line.
template <typename Add>
void AddRustApplication(aos::TokioSimulation *simulation,
                        aos::EventLoop *event_loop,
                        const std::vector<std::string> &args, Add add) {
  const aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::CopyFlatBuffer(event_loop->configuration());
  std::vector<const char *> argv;
  for (const std::string &arg : args) {
    argv.push_back(arg.c_str());
  }
  ABSL_LOG(INFO) << absl::StrJoin(args, " ");
  ABSL_CHECK(add(simulation->get(), aos::TokioSimulation::ForRust(event_loop),
                 config.span().data(), config.span().size(), argv.size(),
                 argv.data()))
      << ": " << args[0] << " couldn't start";
}

int Main() {
  ABSL_CHECK(!absl::GetFlag(FLAGS_data_dir).empty()) << "--data_dir is needed";
  ABSL_CHECK(!absl::GetFlag(FLAGS_state_dir).empty())
      << "--state_dir is needed";
  ABSL_CHECK(!absl::GetFlag(FLAGS_tls_dir).empty()) << "--tls_dir is needed";
  const std::filesystem::path data_dir = absl::GetFlag(FLAGS_data_dir);
  const std::filesystem::path state_dir = absl::GetFlag(FLAGS_state_dir);
  std::filesystem::create_directories(state_dir / "calibration");
  std::filesystem::create_directories(data_dir / "calibration");

  const aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));
  aos::SimulatedEventLoopFactory factory(&config.message());
  factory.SetRealtimeReplayRate(1.0);
  const aos::Node *node =
      aos::configuration::GetNode(&config.message(), absl::GetFlag(FLAGS_node));

  std::unique_ptr<aos::EventLoop> constants_loop =
      factory.MakeEventLoop("vision_constants_sender", node);
  frc::constants::NameConstantSender<CameraConstants, CameraConstantsList>
      constants(constants_loop.get(), absl::GetFlag(FLAGS_constants),
                absl::GetFlag(FLAGS_team_number),
                absl::GetFlag(FLAGS_robot_name), "/constants");

  std::vector<int> cameras;
  for (std::string_view camera :
       absl::StrSplit(absl::GetFlag(FLAGS_cameras), ',', absl::SkipEmpty())) {
    cameras.push_back(std::stoi(std::string(camera)));
  }
  std::unique_ptr<aos::EventLoop> camera_loop =
      factory.MakeEventLoop("fake_cameras", node);
  FakeCameras fake_cameras(camera_loop.get(), cameras,
                           std::chrono::milliseconds(static_cast<int>(
                               absl::GetFlag(FLAGS_pose_seconds) * 1000)));

  std::unique_ptr<aos::EventLoop> exposure_loop =
      factory.MakeEventLoop("field_side_exposure_adjuster", node);
  ExposureAdjuster exposure(
      exposure_loop.get(),
      {.settings_file = (state_dir / "camera_settings.json").string(),
       .red_exposure = 30,
       .blue_exposure = 30,
       .www_file =
           (data_dir / "camera_settings/camera_settings.json").string()});

  std::unique_ptr<aos::EventLoop> starter_loop =
      factory.MakeEventLoop("starter", node);
  CalibrationServer::Options calibration_options;
  calibration_options.node_name = absl::GetFlag(FLAGS_node);
  calibration_options.team_number = absl::GetFlag(FLAGS_team_number);
  calibration_options.calibration_folder = (state_dir / "calibration").string();
  calibration_options.www_folder = (data_dir / "calibration").string();
  calibration_options.board_store =
      (state_dir / "calibration/boards.json").string();
  calibration_options.camera_settings_file =
      (state_dir / "camera_settings.json").string();
  FakeStarter starter(&factory, starter_loop.get(), node, calibration_options);

  // Its WebRTC can reach a browser on this machine by loopback, as in a test's
  // sandbox, which has nothing else.
  setenv("RAWRTC_GATHER_LOOPBACK", "1", 1);
  std::unique_ptr<aos::EventLoop> web_proxy_loop =
      factory.MakeEventLoop("web_proxy", node);
  aos::web_proxy::WebProxy web_proxy(web_proxy_loop.get(),
                                     factory.scheduler_aio(),
                                     aos::web_proxy::StoreHistory::kNo, -1);
  web_proxy.SetDataPath(data_dir.c_str());

  aos::TokioSimulation simulation(&factory);
  std::unique_ptr<aos::EventLoop> server_loop =
      factory.MakeEventLoop("robot_server", node);
  AddRustApplication(&simulation, server_loop.get(),
                     RobotServerArgs(&config.message()),
                     robot_server_add_to_simulation_with_flags);
  std::unique_ptr<aos::EventLoop> streamer_loop =
      factory.MakeEventLoop("camera_streamer", node);
  AddRustApplication(
      &simulation, streamer_loop.get(),
      {"camera_streamer",
       absl::StrCat("--port=", absl::GetFlag(FLAGS_camera_streamer_port)),
       absl::StrCat("--cameras=", absl::GetFlag(FLAGS_cameras)),
       absl::StrCat("--node=", absl::GetFlag(FLAGS_node)),
       absl::StrCat("--codec=", absl::GetFlag(FLAGS_camera_streamer_codec)),
       // As web_proxy's, above.
       "--ice-loopback"},
      camera_streamer_add_to_simulation_with_flags);
  // Unbuffered, for whatever's waiting for it.
  std::cout << "Serving https://localhost:" << absl::GetFlag(FLAGS_https_port)
            << "/vision/" << std::endl;
  simulation.Run();
  return 0;
}

}  // namespace
}  // namespace frc::vision

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);
  return frc::vision::Main();
}
