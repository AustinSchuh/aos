#include <filesystem>
#include <random>

#include "gmock/gmock.h"
#include "gtest/gtest.h"
#include "opencv2/aruco.hpp"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"

#include "aos/events/simulated_event_loop.h"
#include "aos/flatbuffer_merge.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/testing/path.h"
#include "aos/testing/tmpdir.h"
#include "frc/vision/calibration/board_pose.h"
#include "frc/vision/calibration/calibration_server_lib.h"
#include "frc/vision/calibration/charuco_detector.h"
#include "frc/vision/calibration/charuco_rendering.h"
#include "frc/vision/calibration/lens_estimate.h"
#include "frc/vision/calibration/tuning.h"
#include "frc/vision/camera_status_generated.h"
#include "frc/vision/store_camera_info_generated.h"
#include "frc/vision/stream_settings.h"

namespace frc::vision::testing {
namespace {

using calibration::CommandAction;
using calibration::FrameVerdict;
using calibration::SessionState;

constexpr int kWidth = 1600, kHeight = 1304;

const cv::Mat &TrueCameraMatrix() {
  static const cv::Mat kMatrix =
      (cv::Mat_<double>(3, 3) << 1000, 0, 805, 0, 1000, 650, 0, 0, 1);
  return kMatrix;
}

// The arguments of a command.
struct Args {
  int camera = 0;
  int target_captures = 0;
  std::optional<calibration::BoardSpecT> board;
  std::string board_name;
  std::string camera_id;
  bool force = false;
  bool hold = false;
  std::vector<calibration::ValidationCheck> checks;
  bool validate_solved = false;
  std::string page_state;

  Args &PageState(std::string value) {
    page_state = std::move(value);
    return *this;
  }
  Args &Checks(std::vector<calibration::ValidationCheck> value, bool solved) {
    checks = std::move(value);
    validate_solved = solved;
    return *this;
  }
  Args &Camera(int value) {
    camera = value;
    return *this;
  }
  Args &Target(int value) {
    target_captures = value;
    return *this;
  }
  Args &Board(const calibration::BoardSpecT &value) {
    board = value;
    return *this;
  }
  Args &BoardName(std::string value) {
    board_name = std::move(value);
    return *this;
  }
  Args &CameraId(std::string value) {
    camera_id = std::move(value);
    return *this;
  }
  Args &Hold() {
    hold = true;
    return *this;
  }
  Args &Force() {
    force = true;
    return *this;
  }
};

// Draws a board as the simulated camera sees it.
class BoardRenderer {
 public:
  explicit BoardRenderer(const calibration::BoardSpecT &spec) : board_(spec) {}

  // Draws the board at a pose, from board to camera.
  cv::Mat Render(const cv::Vec3d &rvec, const cv::Vec3d &tvec) const {
    return RenderBoard(board_, TrueCameraMatrix(), cv::Size(kWidth, kHeight),
                       rvec, tvec)
        .image;
  }

 private:
  calibration::BoardSpecT board_;
};

class CalibrationServerTest : public ::testing::Test {
 protected:
  CalibrationServerTest()
      : config_(aos::configuration::ReadConfig(aos::testing::ArtifactPath(
            "frc/vision/calibration/calibration_server_test_config.json"))),
        factory_(&config_.message()),
        server_loop_(factory_.MakeEventLoop("calibration_server")),
        test_loop_(factory_.MakeEventLoop("test")),
        command_sender_(
            test_loop_->MakeSender<calibration::Command>("/calibration")),
        image_sender_(test_loop_->MakeSender<CameraImage>("/camera0/gray")),
        status_fetcher_(
            test_loop_->MakeFetcher<calibration::Status>("/calibration")),
        session_fetcher_(
            test_loop_->MakeFetcher<calibration::Session>("/calibration")),
        annotations_fetcher_(
            test_loop_->MakeFetcher<foxglove::ImageAnnotations>(
                "/camera0/calibration")),
        renderer_(DefaultBoard()) {
    tmp_ = std::filesystem::path(aos::testing::TestTmpDir()) /
           "calibration_server_test";
    std::filesystem::remove_all(tmp_);
    SendConstants();
    MakeServer();
    image_timer_ = test_loop_->AddTimer([this]() { SendImage(); });
    test_loop_->OnRun([this]() {
      image_timer_->Schedule(test_loop_->monotonic_now(),
                             std::chrono::milliseconds(33));
    });
    // Watchers only get messages that are sent after they start running.
    factory_.RunFor(std::chrono::milliseconds(100));
  }

  // Sends the camera's current calibration, which is a little wrong.
  void SendConstants() {
    auto sender = test_loop_->MakeSender<CameraConstants>("/constants");
    auto builder = sender.MakeBuilder();
    const auto node = builder.fbb()->CreateString("orin");
    const auto id = builder.fbb()->CreateString("25-01");
    const auto intrinsics = builder.fbb()->CreateVector(
        std::vector<float>{980, 0, 800, 0, 980, 655, 0, 0, 1});
    const auto dist =
        builder.fbb()->CreateVector(std::vector<float>{0, 0, 0, 0, 0});
    calibration::CameraCalibration::Builder calibration(*builder.fbb());
    calibration.add_node_name(node);
    calibration.add_camera_number(0);
    calibration.add_camera_id(id);
    calibration.add_intrinsics(intrinsics);
    calibration.add_dist_coeffs(dist);
    calibration.add_distortion_model(calibration::DistortionModel::OPENCV);
    const auto offset = calibration.Finish();
    const auto list = builder.fbb()->CreateVector(
        std::vector<flatbuffers::Offset<calibration::CameraCalibration>>{
            offset});
    CameraConstants::Builder constants(*builder.fbb());
    constants.add_calibration(list);
    builder.CheckOk(builder.Send(constants.Finish()));
  }

  void SendImage() {
    if (image_.empty()) {
      return;
    }
    auto builder = image_sender_.MakeBuilder();
    const auto data = builder.fbb()->CreateVector(
        image_.data, image_.total() * image_.elemSize());
    CameraImage::Builder image(*builder.fbb());
    image.add_rows(image_.rows);
    image.add_cols(image_.cols);
    image.add_format(ImageFormat::MONO8);
    image.add_data(data);
    image.add_monotonic_timestamp_ns(
        test_loop_->monotonic_now().time_since_epoch().count());
    builder.CheckOk(builder.Send(image.Finish()));
  }

  void Command(CommandAction action, const Args &args = Args()) {
    auto builder = command_sender_.MakeBuilder();
    flatbuffers::FlatBufferBuilder *fbb = builder.fbb();
    flatbuffers::Offset<calibration::BoardSpec> board;
    if (args.board.has_value()) {
      board = calibration::BoardSpec::Pack(*fbb, &*args.board);
    }
    const auto board_name = fbb->CreateString(args.board_name);
    const auto camera_id = fbb->CreateString(args.camera_id);
    const auto page_state = fbb->CreateString(args.page_state);
    const auto checks = fbb->CreateVector(args.checks);
    calibration::Command::Builder command(*fbb);
    command.add_action(action);
    command.add_camera(args.camera);
    command.add_target_captures(args.target_captures);
    if (!board.IsNull()) {
      command.add_board(board);
    }
    if (!args.board_name.empty()) {
      command.add_board_name(board_name);
    }
    if (!args.camera_id.empty()) {
      command.add_camera_id(camera_id);
    }
    command.add_force(args.force);
    command.add_hold(args.hold);
    if (!args.page_state.empty()) {
      command.add_page_state(page_state);
    }
    command.add_checks(checks);
    command.add_validate_solved(args.validate_solved);
    builder.CheckOk(builder.Send(command.Finish()));
    factory_.RunFor(std::chrono::milliseconds(10));
  }

  void RestartServer() {
    server_.reset();
    server_loop_.reset();
    server_loop_ = factory_.MakeEventLoop("calibration_server");
    MakeServer();
    factory_.RunFor(std::chrono::milliseconds(100));
  }

  void MakeServer() {
    server_.emplace(server_loop_.get(),
                    CalibrationServer::Options{
                        .node_name = "orin",
                        .team_number = 0,
                        .cameras = {0},
                        .calibration_folder = tmp_ / "calibration",
                        .www_folder = tmp_ / "www" / "calibration",
                        .www_path = "/calibration",
                        .board_store = tmp_ / "boards.json",
                        .period = std::chrono::milliseconds(100),
                        .collecting_period = collecting_period_,
                        .tag_size = 0.1651,
                        .camera_settings_file = tmp_ / "camera_settings.json",
                        .good_px = good_px_,
                        .least_of_target = least_of_target_,
                        .least_to_save = least_to_save_,
                    });
  }

  // Returns the latest Status.
  const calibration::Status &Status() {
    status_fetcher_.Fetch();
    EXPECT_NE(status_fetcher_.get(), nullptr);
    return *status_fetcher_;
  }

  // Returns the latest Session.
  const calibration::Session &Session() {
    // Wait long enough for the next one to be sent.
    factory_.RunFor(std::chrono::milliseconds(1100));
    session_fetcher_.Fetch();
    EXPECT_NE(session_fetcher_.get(), nullptr);
    return *session_fetcher_;
  }

  // Holds the board still at each of `count` random poses, for long enough to
  // capture it.
  void ShowPoses(int count) {
    std::mt19937 random(971);
    std::uniform_real_distribution<double> tilt(-0.5, 0.5), shift(-0.25, 0.25),
        distance(0.9, 1.4);
    for (int i = 0; i < count; ++i) {
      const cv::Vec3d rvec(tilt(random), tilt(random), tilt(random) / 3);
      cv::Mat R;
      cv::Rodrigues(rvec, R);
      const cv::Mat t =
          cv::Mat(cv::Vec3d(shift(random), shift(random), distance(random))) -
          R * cv::Mat(cv::Vec3d(0.28, 0.18, 0.0));
      image_ = renderer_.Render(rvec, cv::Vec3d(t));
      factory_.RunFor(std::chrono::milliseconds(600));
    }
  }

  // Runs until SOLVE is done.  The solve is on another thread, so it takes real
  // time and not simulated time.
  void WaitForSolve() {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::minutes(2)) {
      factory_.RunFor(std::chrono::milliseconds(200));
      if (status_fetcher_.Fetch() &&
          status_fetcher_->state() != SessionState::SOLVING) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    FAIL() << "The solve didn't finish";
  }

  aos::FlatbufferDetachedBuffer<aos::Configuration> config_;
  aos::SimulatedEventLoopFactory factory_;
  std::unique_ptr<aos::EventLoop> server_loop_;
  double good_px_ = 1000.0;
  std::chrono::milliseconds collecting_period_{100};
  // 0 captures any pose that helps.  Tests that need better poses change this.
  double least_of_target_ = 0.0;
  // Fewer than on a robot, so that the tests don't have to render as many
  // boards.
  int least_to_save_ = 10;
  std::unique_ptr<aos::EventLoop> test_loop_;
  aos::Sender<calibration::Command> command_sender_;
  aos::Sender<CameraImage> image_sender_;
  aos::Fetcher<calibration::Status> status_fetcher_;
  aos::Fetcher<calibration::Session> session_fetcher_;
  aos::Fetcher<foxglove::ImageAnnotations> annotations_fetcher_;
  aos::TimerHandler *image_timer_;
  BoardRenderer renderer_;
  cv::Mat image_;
  std::filesystem::path tmp_;
  std::optional<CalibrationServer> server_;
};

// The biggest overlay fits in its channel.  This has every corner of the
// largest board, all of them dim, and both outlines.  The server crashes if an
// overlay doesn't fit.
TEST_F(CalibrationServerTest, DrawsTheLargestBoard) {
  const calibration::BoardSpecT board{
      .squares_x = 25,
      .squares_y = 18,
      .square_length = 0.03,
      .marker_length = 0.0233,
      .dictionary = calibration::ArucoDictionary::DICT_5X5_250};
  const CameraLens lens{
      .camera_matrix =
          (cv::Mat_<double>(3, 3) << 980, 0, 800, 0, 980, 655, 0, 0, 1),
      .dist_coeffs = cv::Mat::zeros(4, 1, CV_64F),
      .distortion_model = calibration::DistortionModel::KANNALA_BRANDT};
  const std::vector<std::vector<cv::Point2f>> lines = ProjectBoardLines(
      lens, board, cv::Vec3d(0, 0, 0), cv::Vec3d(-0.375, -0.27, 0.5));
  CharucoDetection detection;
  detection.pose.emplace();
  for (const cv::Point3f &corner : ChessboardCorners(board)) {
    detection.capture.corners.emplace_back(corner.x, corner.y);
  }
  ASSERT_EQ(detection.capture.corners.size(), 24u * 17u);
  detection.dim = detection.capture.corners;
  aos::Sender<foxglove::ImageAnnotations> sender =
      test_loop_->MakeSender<foxglove::ImageAnnotations>(
          "/camera0/calibration");
  auto builder = sender.MakeBuilder();
  builder.CheckOk(builder.Send(BuildCalibrationAnnotations(
      builder.fbb(), test_loop_->monotonic_now(), detection, lines,
      /*on_target=*/false, lines)));
}

TEST_F(CalibrationServerTest, IdleUntilStarted) {
  factory_.RunFor(std::chrono::seconds(1));
  EXPECT_EQ(Status().state(), SessionState::IDLE);
  EXPECT_EQ(Status().verdict(), FrameVerdict::NOT_COLLECTING);
  Command(CommandAction::CAPTURE);
  EXPECT_NE(Status().error()->string_view(), "");
}

// After a START with `hold`, nothing is captured until COLLECT.  This lets the
// board be entered while one is in view.
TEST_F(CalibrationServerTest, HoldsUntilToldToCollect) {
  Command(CommandAction::START, Args().Hold());
  ShowPoses(3);
  EXPECT_TRUE(Status().holding());
  EXPECT_EQ(Status().captures(), 0);
  EXPECT_FALSE(Status().has_target_outline());
  Command(CommandAction::SET_BOARD, Args().Board(DefaultBoard()));
  EXPECT_EQ(Status().error()->string_view(), "");
  Command(CommandAction::COLLECT);
  ShowPoses(3);
  EXPECT_FALSE(Status().holding());
  EXPECT_GT(Status().captures(), 0);
  EXPECT_TRUE(Status().has_target_outline());
}

// A board that is half in the dark isn't captured automatically until it's lit.
// CAPTURE captures it anyway.
TEST_F(CalibrationServerTest, WaitsForBetterLight) {
  Command(CommandAction::START);
  const cv::Vec3d rvec(0.3, 0.2, 0);
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  const cv::Mat t =
      cv::Mat(cv::Vec3d(0, 0, 1.0)) - R * cv::Mat(cv::Vec3d(0.28, 0.18, 0.0));
  const cv::Mat lit = renderer_.Render(rvec, cv::Vec3d(t));
  image_ = lit.clone();
  cv::Mat dark =
      image_(cv::Rect(image_.cols / 2, 0, image_.cols / 2, image_.rows));
  dark.convertTo(dark, CV_8U, 0.08);
  factory_.RunFor(std::chrono::milliseconds(1000));
  EXPECT_EQ(Status().captures(), 0);
  EXPECT_EQ(Status().verdict(), FrameVerdict::BAD_LIGHT);
  EXPECT_TRUE(Status().bad_light());
  Command(CommandAction::CAPTURE);
  factory_.RunFor(std::chrono::milliseconds(400));
  EXPECT_EQ(Status().captures(), 1);
  Command(CommandAction::UNDO);
  image_ = lit;
  factory_.RunFor(std::chrono::milliseconds(1000));
  EXPECT_EQ(Status().captures(), 1);
  EXPECT_FALSE(Status().bad_light());
}

// Collecting goes on after there are target_captures and the lens is good.
TEST_F(CalibrationServerTest, GoesOnCollectingPastGood) {
  good_px_ = 100.0;
  RestartServer();
  Command(CommandAction::START, Args().Target(10));
  ShowPoses(16);
  EXPECT_GT(Status().captures(), 10);
  EXPECT_NE(Status().verdict(), FrameVerdict::TARGET_REACHED);
  EXPECT_EQ(Status().target_captures(), 10);
  EXPECT_EQ(Status().good_px(), 100.0);
  EXPECT_LT(Status().worst_uncertainty_px(), 100.0);
  EXPECT_EQ(Status().max_captures(), 500);
  EXPECT_GT(Status().worst_uncertainty_px(), Status().uncertainty_px());
}

// A dim board makes the server brighten the camera.  FINISH restores the saved
// exposure.
TEST_F(CalibrationServerTest, BrightensTheCameraForADimBoard) {
  std::unique_ptr<aos::EventLoop> reader_loop =
      factory_.MakeEventLoop("camera_reader");
  aos::Sender<CameraStatus> camera_status =
      reader_loop->MakeSender<CameraStatus>("/camera0");
  aos::Fetcher<CameraStreamSettings> settings =
      test_loop_->MakeFetcher<CameraStreamSettings>("/camera0");
  {
    auto builder = camera_status.MakeBuilder();
    const auto kayeton = KayetonStatus::Builder(*builder.fbb()).Finish();
    CameraStatus::Builder status(*builder.fbb());
    status.add_kayeton(kayeton);
    builder.CheckOk(builder.Send(status.Finish()));
  }
  Command(CommandAction::START);
  const cv::Vec3d rvec(0.3, 0.2, 0);
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  const cv::Mat t =
      cv::Mat(cv::Vec3d(0, 0, 1.0)) - R * cv::Mat(cv::Vec3d(0.28, 0.18, 0.0));
  image_ = renderer_.Render(rvec, cv::Vec3d(t));
  image_.convertTo(image_, CV_8U, 0.4);
  factory_.RunFor(std::chrono::milliseconds(500));
  ASSERT_TRUE(settings.Fetch());
  ASSERT_TRUE(settings->has_kayeton());
  const double brighter =
      settings->kayeton()->shutter_us() * settings->kayeton()->analog_gain();
  Command(CommandAction::FINISH);
  ASSERT_TRUE(settings.Fetch());
  const double saved =
      settings->has_kayeton() && settings->kayeton()->has_shutter_us()
          ? settings->kayeton()->shutter_us() *
                settings->kayeton()->analog_gain()
          : 1500 * 4.0;
  EXPECT_GT(brighter, 2 * saved);
}

// A solve of enough captures gets a split check.
TEST_F(CalibrationServerTest, ChecksTheSolveBySplittingIt) {
  Command(CommandAction::START, Args().Target(24));
  ShowPoses(26);
  ASSERT_GE(Status().captures(), 20);
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::minutes(1)) {
    const calibration::Solve *solve = Session().solve();
    if (solve != nullptr && solve->has_split_check()) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  const calibration::Solve *solve = Session().solve();
  ASSERT_NE(solve, nullptr);
  ASSERT_TRUE(solve->has_split_check());
  const calibration::SplitCheck *check = solve->split_check();
  EXPECT_GE(check->captures(), 20);
  EXPECT_EQ(check->map_px()->size(),
            static_cast<size_t>(check->grid_x() * check->grid_y()));
  EXPECT_GT(check->mean_px(), 0);
  EXPECT_GE(check->worst_px(), check->mean_px());
  EXPECT_EQ(solve->board_bend_terms_mm()->size(), 3u);
}

// LightAt() goes by how bright the white and black are, and not by how small
// the squares are.
TEST(LightAtTest, IsAboutTheLight) {
  cv::Mat board(200, 200, CV_8U);
  for (int y = 0; y < 200; ++y) {
    for (int x = 0; x < 200; ++x) {
      board.at<uint8_t>(y, x) = (x / 8 + y / 8) % 2 == 0 ? 80 : 230;
    }
  }
  EXPECT_EQ(LightAt(board, {96, 96}, 8), LightAround::kFair);
  cv::Mat dark;
  board.convertTo(dark, CV_8U, 0.2);
  EXPECT_EQ(LightAt(dark, {96, 96}, 8), LightAround::kDim);
  // A washed out board isn't dim, because more light doesn't help.
  const cv::Mat glare = board / 8 + 220;
  EXPECT_EQ(LightAt(glare, {96, 96}, 8), LightAround::kGlare);
  // These are at the image's edge, and outside of the image.
  EXPECT_EQ(LightAt(board, {0, 0}, 8), LightAround::kFair);
  EXPECT_EQ(LightAt(board, {-90, -90}, 8), LightAround::kFair);
}

// A pose that's worth much less than the target isn't captured right away.  It
// is captured after it's held for a while.
TEST_F(CalibrationServerTest, WaitsForAPoseWorthCapturing) {
  least_of_target_ = 1000.0;
  RestartServer();
  Command(CommandAction::START, Args().Target(60));
  // The first 10 captures only have to help.
  ShowPoses(14);
  EXPECT_EQ(Status().captures(), 10);
  EXPECT_GT(Status().min_gain(), 0.005);
  EXPECT_EQ(Status().verdict(), FrameVerdict::MOVE_TO_NEW_POSE);
  factory_.RunFor(std::chrono::milliseconds(2000));
  EXPECT_EQ(Status().captures(), 11);
}

// This looks as often as on a robot.  Everything that's sent has to fit its
// channel's rate, and each look has to send a Status.  A slowly moving board
// can't count as still.
TEST_F(CalibrationServerTest, LooksThirtyTimesASecond) {
  collecting_period_ = CalibrationServer::Options{}.collecting_period;
  RestartServer();
  Command(CommandAction::START);
  image_timer_->Schedule(test_loop_->monotonic_now(),
                         std::chrono::milliseconds(16));
  int statuses = 0;
  std::unique_ptr<aos::EventLoop> counter = factory_.MakeEventLoop("counter");
  counter->MakeWatcher("/calibration",
                       [&](const calibration::Status &) { ++statuses; });
  ShowPoses(3);
  EXPECT_GE(Status().captures(), 2);
  EXPECT_GT(statuses, 40);
  // The board moves 0.8 pixels every 33 ms.  That would be still from one look
  // to the next, but it isn't over kStillOver.
  const int captures = Status().captures();
  for (int i = 0; i < 30; ++i) {
    image_ = renderer_.Render(cv::Vec3d(0.3, -0.2, 0.1),
                              cv::Vec3d(-0.4 + 0.0008 * i, -0.1, 1.0));
    factory_.RunFor(std::chrono::milliseconds(33));
    if (i > 10) EXPECT_FALSE(Status().still()) << i;
  }
  EXPECT_LE(Status().captures(), captures);
}

// Capturing a pose on the way to a target doesn't change the target.
TEST_F(CalibrationServerTest, KeepsTheTargetUntilTheBoardHasBeenThere) {
  Command(CommandAction::START, Args().Target(60));
  ShowPoses(16);
  const int captures = Status().captures();
  ASSERT_GT(captures, 10);
  const std::vector<float> before(Status().target_outline()->begin(),
                                  Status().target_outline()->end());
  ShowPoses(1);
  ASSERT_GT(Status().captures(), captures);
  ASSERT_LT(Status().on_target(), 0.5);
  EXPECT_TRUE(Status().has_tilt_right());
  EXPECT_TRUE(Status().has_tilt_bottom());
  EXPECT_LE(std::abs(Status().turn().value()), 90);
  EXPECT_LT(std::abs(Status().away_m().value()), 5);
  // The camera's lens isn't known, so neither is what's in focus.
  EXPECT_FALSE(Status().has_sharp_from_m());
  const std::vector<float> after(Status().target_outline()->begin(),
                                 Status().target_outline()->end());
  ASSERT_EQ(before.size(), after.size());
  for (size_t i = 0; i < before.size(); ++i) {
    EXPECT_NEAR(before[i], after[i], 20) << i;
  }
}

// The ID in a camera's flash is used over the one in /constants.
TEST_F(CalibrationServerTest, TakesTheIdFlashedToTheCamera) {
  std::unique_ptr<aos::EventLoop> reader_loop =
      factory_.MakeEventLoop("camera_reader");
  aos::Sender<CameraStatus> camera_status =
      reader_loop->MakeSender<CameraStatus>("/camera0");
  const auto send = [&](const char *id) {
    auto builder = camera_status.MakeBuilder();
    const auto camera_id = builder.fbb()->CreateString(id);
    StoredCameraInfo::Builder info(*builder.fbb());
    info.add_camera_id(camera_id);
    const auto stored = info.Finish();
    KayetonStatus::Builder k(*builder.fbb());
    k.add_stored(stored);
    const auto kayeton = k.Finish();
    CameraStatus::Builder status(*builder.fbb());
    status.add_kayeton(kayeton);
    builder.CheckOk(builder.Send(status.Finish()));
  };
  Command(CommandAction::START);
  EXPECT_EQ(Session().camera_id()->string_view(), "25-01");
  send("26-07");
  Command(CommandAction::START);
  EXPECT_EQ(Session().camera_id()->string_view(), "26-07");
  // This isn't a valid ID, so the one in /constants is used.
  send("spare");
  Command(CommandAction::START);
  EXPECT_EQ(Session().camera_id()->string_view(), "25-01");
}

// The calibration in a camera's flash is used over the one in /constants,
// because that's what the detector does.
TEST_F(CalibrationServerTest, TheCameraOwnCalibrationIsTheOneInUse) {
  std::unique_ptr<aos::EventLoop> reader_loop =
      factory_.MakeEventLoop("camera_reader");
  aos::Sender<CameraStatus> camera_status =
      reader_loop->MakeSender<CameraStatus>("/camera0");
  Command(CommandAction::START);
  const float checked_in = Session().current()->intrinsics()->Get(0);
  EXPECT_NE(checked_in, 1234.5f);
  {
    auto builder = camera_status.MakeBuilder();
    const auto intrinsics = builder.fbb()->CreateVector<float>(
        {1234.5, 0, 800, 0, 1233.5, 650, 0, 0, 1});
    const auto dist_coeffs =
        builder.fbb()->CreateVector<float>({0.1, 0.0, 0.0, 0.0});
    calibration::CameraCalibration::Builder own(*builder.fbb());
    own.add_intrinsics(intrinsics);
    own.add_dist_coeffs(dist_coeffs);
    own.add_distortion_model(calibration::DistortionModel::KANNALA_BRANDT);
    own.add_calibration_timestamp(1797931845306775285);
    const auto calibration = own.Finish();
    StoredCameraInfo::Builder info(*builder.fbb());
    info.add_calibration(calibration);
    const auto stored = info.Finish();
    KayetonStatus::Builder k(*builder.fbb());
    k.add_stored(stored);
    const auto kayeton = k.Finish();
    CameraStatus::Builder status(*builder.fbb());
    status.add_kayeton(kayeton);
    builder.CheckOk(builder.Send(status.Finish()));
  }
  Command(CommandAction::START);
  const calibration::CameraCalibration *current = Session().current();
  EXPECT_FLOAT_EQ(current->intrinsics()->Get(0), 1234.5f);
  EXPECT_EQ(current->calibration_timestamp(), 1797931845306775285);
  // The node's name still comes from /constants.
  EXPECT_EQ(current->node_name()->string_view(), "orin");
}

// FLASH stores the solve in the camera's flash through camera_reader, and
// reports how it went.
TEST_F(CalibrationServerTest, FlashesTheSolveThroughCameraReader) {
  // This simulates camera_reader with a KAYETON camera.  It keeps what it's
  // asked to store, and answers.
  std::unique_ptr<aos::EventLoop> reader_loop =
      factory_.MakeEventLoop("camera_reader");
  aos::Sender<CameraStatus> camera_status =
      reader_loop->MakeSender<CameraStatus>("/camera0");
  std::optional<aos::FlatbufferDetachedBuffer<StoredCameraInfo>> stored;
  std::optional<int> answered;
  bool kayeton = true;
  const auto send_status = [&]() {
    auto builder = camera_status.MakeBuilder();
    flatbuffers::Offset<KayetonStatus> kayeton_status;
    if (kayeton) {
      const auto info =
          stored.has_value()
              ? aos::RecursiveCopyFlatBuffer(&stored->message(), builder.fbb())
              : flatbuffers::Offset<StoredCameraInfo>();
      const auto error = builder.fbb()->CreateString("");
      KayetonStatus::Builder k(*builder.fbb());
      if (!info.IsNull()) {
        k.add_stored(info);
      }
      if (answered.has_value()) {
        k.add_store_sequence(*answered);
        k.add_store_error(error);
      }
      kayeton_status = k.Finish();
    }
    CameraStatus::Builder status = builder.MakeBuilder<CameraStatus>();
    if (!kayeton_status.IsNull()) {
      status.add_kayeton(kayeton_status);
    }
    builder.CheckOk(builder.Send(status.Finish()));
  };
  reader_loop->MakeWatcher("/camera0", [&](const StoreCameraInfo &request) {
    stored.emplace(aos::RecursiveCopyFlatBuffer(request.info_nested_root()));
    answered = request.sequence();
    send_status();
  });
  send_status();

  Command(CommandAction::START, Args().Target(10));
  ShowPoses(12);
  Command(CommandAction::SOLVE);
  WaitForSolve();
  EXPECT_TRUE(Status().camera_has_flash());
  EXPECT_FALSE(Status().has_stored_camera_id());
  EXPECT_EQ(Status().flash_state(), calibration::FlashState::NONE);

  Command(CommandAction::FLASH, Args().Force());
  EXPECT_EQ(Status().error()->string_view(), "");
  factory_.RunFor(std::chrono::milliseconds(300));
  EXPECT_EQ(Status().flash_state(), calibration::FlashState::FLASHED);
  EXPECT_EQ(Status().flash_error()->string_view(), "");
  // It stored the session's camera_id and the solve, without the parts about
  // the robot.
  ASSERT_TRUE(stored.has_value());
  EXPECT_EQ(stored->message().camera_id()->string_view(), "25-01");
  ASSERT_TRUE(stored->message().has_calibration());
  EXPECT_EQ(stored->message().calibration()->intrinsics()->size(), 9u);
  EXPECT_FALSE(stored->message().calibration()->has_fixed_extrinsics());
  EXPECT_FALSE(stored->message().calibration()->has_node_name());
  EXPECT_GT(stored->message().write_timestamp_ns(), 0);
  // The Status has what is in the camera's flash now.
  EXPECT_EQ(Status().stored_camera_id()->string_view(), "25-01");
  EXPECT_TRUE(Status().has_stored_calibration_timestamp());

  // A camera without flash gives an error.
  kayeton = false;
  send_status();
  Command(CommandAction::FLASH, Args().Force());
  EXPECT_THAT(Status().error()->string_view(),
              ::testing::HasSubstr("isn't a KAYETON camera"));
}

// The page's state is kept until the next session starts.
TEST_F(CalibrationServerTest, KeepsThePagesState) {
  Command(CommandAction::START, Args().Target(10));
  EXPECT_EQ(Session().page_state()->string_view(), "");
  Command(CommandAction::SET_PAGE_STATE,
          Args().PageState(R"({"step":"coverage"})"));
  EXPECT_EQ(Status().error()->string_view(), "");
  EXPECT_EQ(Session().page_state()->string_view(), R"({"step":"coverage"})");
  // This is too big, so the last one is kept.
  Command(CommandAction::SET_PAGE_STATE,
          Args().PageState(std::string(1500, 'x')));
  EXPECT_NE(Status().error()->string_view(), "");
  EXPECT_EQ(Session().page_state()->string_view(), R"({"step":"coverage"})");
  // A new session starts without any.
  Command(CommandAction::CANCEL);
  Command(CommandAction::START, Args().Target(10));
  EXPECT_EQ(Session().page_state()->string_view(), "");
}

// Runs a whole calibration: collects, solves, validates, saves, and collects
// again.
TEST_F(CalibrationServerTest, CalibratesSavesAndRemembers) {
  Command(CommandAction::START, Args().Target(12));
  EXPECT_EQ(Status().state(), SessionState::COLLECTING);
  EXPECT_EQ(Status().error()->string_view(), "");
  {
    const calibration::Session &session = Session();
    EXPECT_EQ(session.camera(), 0);
    EXPECT_EQ(session.camera_id()->string_view(), "25-01");
    EXPECT_EQ(aos::UnpackFlatbuffer(session.board()), DefaultBoard());
    EXPECT_GE(session.boards()->size(), BoardPresets().size());
    EXPECT_TRUE(session.has_current());
    EXPECT_EQ(session.target_captures(), 12);
    ASSERT_TRUE(session.has_board_image_path());
    EXPECT_TRUE(std::filesystem::exists(tmp_ / "www/calibration/board.png"));
  }

  // There is no board in view, so there are no corners.
  image_ = cv::Mat(kHeight, kWidth, CV_8UC1, cv::Scalar(128));
  factory_.RunFor(std::chrono::milliseconds(300));
  EXPECT_EQ(Status().verdict(), FrameVerdict::TOO_FEW_CORNERS);

  const int sequence = Status().session_sequence();
  ShowPoses(16);
  const int captures = Status().captures();
  EXPECT_GE(captures, 12);
  EXPECT_GT(Status().session_sequence(), sequence);
  EXPECT_NE(Status().verdict(), FrameVerdict::TARGET_REACHED);
  // Check the uncertainty, and the outlines of the target and the board.
  EXPECT_GT(Status().uncertainty_px(), 0.0);
  EXPECT_LT(Status().uncertainty_px(), 2.0);
  EXPECT_NEAR(Status().min_gain(), 0.005, 1e-9);
  EXPECT_TRUE(Status().still());
  ASSERT_TRUE(Status().has_target_outline());
  ASSERT_EQ(Status().target_outline()->size(), 8u);
  ASSERT_TRUE(Status().has_board_outline());
  EXPECT_EQ(Status().board_outline()->size(), 8u);
  ASSERT_TRUE(annotations_fetcher_.Fetch());
  {
    // These are the corners, the board's outline, the black behind the target,
    // the target's dashed outline, and the lines across it.
    const auto *points = annotations_fetcher_->points();
    ASSERT_EQ(points->size(), 5u);
    EXPECT_GT(points->Get(0)->points()->size(), 15u);
    EXPECT_EQ(points->Get(1)->type(),
              foxglove::PointsAnnotationType::LINE_LOOP);
    EXPECT_EQ(points->Get(1)->points()->size(), 64u);
    EXPECT_EQ(points->Get(2)->points()->size(), 64u);
    EXPECT_EQ(points->Get(3)->type(),
              foxglove::PointsAnnotationType::LINE_LIST);
    EXPECT_GT(points->Get(3)->points()->size(), 8u);
    EXPECT_EQ(points->Get(4)->points()->size(), 4u * 16 * 2);
  }
  // SKIP_TARGET moves the target somewhere else.
  {
    const std::vector<float> before(Status().target_outline()->begin(),
                                    Status().target_outline()->end());
    Command(CommandAction::SKIP_TARGET);
    EXPECT_EQ(Status().error()->string_view(), "");
    factory_.RunFor(std::chrono::milliseconds(300));
    const std::vector<float> after(Status().target_outline()->begin(),
                                   Status().target_outline()->end());
    EXPECT_NE(before, after);
  }
  {
    const calibration::Session &session = Session();
    ASSERT_EQ(session.captures()->size(), static_cast<size_t>(captures));
    EXPECT_GE(session.captures()->Get(0)->corners()->size(), 15u);
    // Each capture shrinks the uncertainty.
    for (size_t i = 1; i < session.captures()->size(); ++i) {
      EXPECT_LE(session.captures()->Get(i)->uncertainty_px(),
                session.captures()->Get(i - 1)->uncertainty_px() * 1.0001)
          << i;
    }
    ASSERT_TRUE(session.has_uncertainty_map());
    EXPECT_EQ(session.uncertainty_map()->size(),
              static_cast<size_t>(session.uncertainty_grid_x() *
                                  session.uncertainty_grid_y()));
  }

  // The captures are solved in the background while collecting, without a
  // SOLVE.
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::minutes(1)) {
      factory_.RunFor(std::chrono::milliseconds(200));
      session_fetcher_.Fetch();
      if (session_fetcher_.get() != nullptr && session_fetcher_->has_solve() &&
          session_fetcher_->solve()->captures() == captures) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const calibration::Session &session = Session();
    ASSERT_TRUE(session.has_solve());
    EXPECT_EQ(session.solve()->captures(), captures);
    EXPECT_LT(session.solve()->reprojection_error(), 0.05);
    EXPECT_NE(Status().state(), SessionState::SOLVING);
  }

  // The board can't change once there are captures of it.
  Command(CommandAction::SET_BOARD, Args().Board(BoardPresets()[1].spec));
  EXPECT_NE(Status().error()->string_view(), "");

  // Export the captures' images, to calibrate from offline.
  Command(CommandAction::EXPORT_IMAGES);
  EXPECT_EQ(Status().error()->string_view(), "");
  {
    const calibration::Session &session = Session();
    EXPECT_EQ(session.images_exported(), captures);
    const std::filesystem::path zip =
        tmp_ / "www" /
        std::filesystem::path(session.images_download_path()->string_view())
            .filename();
    EXPECT_EQ(session.images_download_path()->string_view().substr(0, 13),
              "/calibration/");
    ASSERT_TRUE(
        std::filesystem::exists(tmp_ / "www" / "calibration" / zip.filename()));
    // These are compressed 1600x1304 PNGs.  Even synthetic images take tens of
    // kilobytes each.
    EXPECT_GT(std::filesystem::file_size(tmp_ / "www" / "calibration" /
                                         zip.filename()),
              captures * 20000u);
  }

  Command(CommandAction::UNDO);
  EXPECT_EQ(Status().captures(), captures - 1);

  // Take the board out of view during the solve.  Otherwise the view that was
  // just undone would be captured again.
  image_ = cv::Mat(kHeight, kWidth, CV_8UC1, cv::Scalar(128));
  Command(CommandAction::SOLVE);
  WaitForSolve();
  EXPECT_EQ(Status().state(), SessionState::SOLVED);
  {
    const calibration::Session &session = Session();
    ASSERT_TRUE(session.has_solve());
    const calibration::Solve &solve = *session.solve();
    EXPECT_EQ(solve.error()->string_view(), "");
    // The corners are found to a few hundredths of a pixel, so the solve should
    // fit them that well.
    EXPECT_LT(solve.reprojection_error(), 0.05);
    EXPECT_EQ(solve.captures(), captures - 1);
    ASSERT_EQ(solve.capture_errors()->size(), captures - 1u);
    ASSERT_EQ(solve.residuals()->size(), captures - 1u);
    // Every corner that was sent has a residual.
    for (int i = 0; i < captures - 1; ++i) {
      EXPECT_EQ(solve.residuals()->Get(i)->residuals()->size(),
                session.captures()->Get(i)->corners()->size());
    }
    const auto *intrinsics = solve.calibration()->intrinsics();
    EXPECT_NEAR(intrinsics->Get(0), 1000.0, 10.0);
    EXPECT_NEAR(intrinsics->Get(2), 805.0, 10.0);
    EXPECT_NEAR(intrinsics->Get(5), 650.0, 10.0);
    EXPECT_EQ(aos::UnpackFlatbuffer(solve.calibration()->board()),
              DefaultBoard());
    // New calibrations use the Kannala-Brandt model.
    EXPECT_EQ(solve.calibration()->distortion_model(),
              calibration::DistortionModel::KANNALA_BRANDT);
    EXPECT_EQ(solve.calibration()->dist_coeffs()->size(), 4u);
  }

  // Validate the current and solved calibrations on new frames.  The solved one
  // is of these images, so it fits.  The current one is a little wrong, so it
  // doesn't fit as well.
  Command(CommandAction::VALIDATE,
          Args().Checks({calibration::ValidationCheck::STRAIGHTNESS,
                         calibration::ValidationCheck::RIGIDITY},
                        true));
  EXPECT_EQ(Status().error()->string_view(), "");
  EXPECT_EQ(Status().state(), SessionState::VALIDATING);
  Command(CommandAction::CAPTURE);
  EXPECT_NE(Status().error()->string_view(), "") << "Not while validating";
  ShowPoses(4);
  {
    const calibration::Session &session = Session();
    ASSERT_EQ(session.validation()->size(), 2u);
    const auto *current = session.validation()->Get(0);
    const auto *solved = session.validation()->Get(1);
    EXPECT_EQ(current->name()->string_view(), "current");
    EXPECT_EQ(solved->name()->string_view(), "solved");
    // The results are the straightness, and then the rigidity's distance and
    // angle.
    ASSERT_EQ(solved->results()->size(), 3u);
    const auto *straightness = solved->results()->Get(0);
    EXPECT_GT(straightness->frames(), 50);
    EXPECT_LT(straightness->median(), 0.05);
    EXPECT_EQ(
        straightness->means()->size(),
        static_cast<size_t>(straightness->columns() * straightness->rows()));
    EXPECT_GT(solved->results()->Get(1)->frames(), 0);
    EXPECT_GT(current->results()->Get(1)->median(),
              solved->results()->Get(1)->median());
  }
  // Take the board out of view before validating stops.  Otherwise it would be
  // captured, and its solve would replace the one that's about to be saved.
  image_ = cv::Mat(kHeight, kWidth, CV_8UC1, cv::Scalar(128));
  factory_.RunFor(std::chrono::milliseconds(500));
  Command(CommandAction::STOP_VALIDATING);
  EXPECT_EQ(Status().state(), SessionState::SOLVED);

  Command(CommandAction::SAVE, Args().Force());
  EXPECT_EQ(Status().error()->string_view(), "");
  {
    const calibration::Session &session = Session();
    const std::filesystem::path saved =
        session.solve()->saved_path()->string_view();
    EXPECT_TRUE(std::filesystem::exists(saved)) << saved;
    EXPECT_EQ(saved.parent_path(), tmp_ / "calibration");
    EXPECT_NE(saved.filename().string().find("calibration_orin-0-0_cam-25-01"),
              std::string::npos)
        << saved;
    EXPECT_EQ(session.solve()->download_path()->string_view(),
              "/calibration/" + saved.filename().string());
    EXPECT_TRUE(
        std::filesystem::exists(tmp_ / "www/calibration" / saved.filename()));
  }

  // A view that helps is still captured after a solve, and the session goes
  // back to COLLECTING.
  for (const cv::Vec3d &rvec :
       {cv::Vec3d(0.45, -0.4, 0.05), cv::Vec3d(-0.45, 0.4, -0.1)}) {
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    const cv::Mat t = cv::Mat(cv::Vec3d(0.22, -0.2, 1.0)) -
                      R * cv::Mat(cv::Vec3d(0.28, 0.18, 0.0));
    image_ = renderer_.Render(rvec, cv::Vec3d(t));
    factory_.RunFor(std::chrono::milliseconds(600));
  }
  EXPECT_GT(Status().captures(), 11);
  EXPECT_EQ(Status().state(), SessionState::COLLECTING);

  // The next session remembers target_captures.
  Command(CommandAction::FINISH);
  RestartServer();
  Command(CommandAction::START);
  EXPECT_EQ(Session().target_captures(), 12);
}

// A few captures aren't solved, because the lens would be too far off.  It
// takes more of them to save the solve, or `force`.
TEST_F(CalibrationServerTest, WaitsForEnoughCaptures) {
  least_to_save_ = 20;
  RestartServer();
  Command(CommandAction::START, Args().Target(10));
  EXPECT_EQ(Status().target_captures(), 20);
  EXPECT_EQ(Status().least_to_solve(), 10);
  EXPECT_EQ(Status().least_to_save(), 20);
  ShowPoses(5);
  ASSERT_GE(Status().captures(), 4);
  ASSERT_LT(Status().captures(), 10);
  EXPECT_FALSE(Session().has_solve());
  Command(CommandAction::SOLVE);
  EXPECT_THAT(Status().error()->string_view(),
              ::testing::HasSubstr("at least 10 captures"));

  ShowPoses(8);
  // Take the board out of view, so that there are no more captures.
  image_ = cv::Mat(kHeight, kWidth, CV_8UC1, cv::Scalar(128));
  factory_.RunFor(std::chrono::milliseconds(300));
  ASSERT_GE(Status().captures(), 10);
  ASSERT_LT(Status().captures(), 20);
  Command(CommandAction::SOLVE);
  WaitForSolve();
  ASSERT_TRUE(Session().has_solve());
  Command(CommandAction::SAVE);
  EXPECT_THAT(Status().error()->string_view(),
              ::testing::HasSubstr("saving it needs 20"));
  Command(CommandAction::SAVE, Args().Force());
  EXPECT_EQ(Status().error()->string_view(), "");
}

// A board that is out of focus isn't captured.  The lens starts out focused at
// infinity, so anything nearer than its hyperfocal distance is out of focus.
TEST_F(CalibrationServerTest, TooCloseToBeInFocus) {
  Command(CommandAction::START);
  const auto set_lens = [this](double f_number, double focus_m = 0.0) {
    auto builder = command_sender_.MakeBuilder();
    const auto sensor = builder.fbb()->CreateString("AR0234");
    calibration::LensSpec::Builder lens(*builder.fbb());
    lens.add_f_number(f_number);
    lens.add_focal_length_mm(3.0);
    lens.add_sensor(sensor);
    lens.add_pixel_pitch_um(3.0);
    lens.add_blur_px(2.0);
    lens.add_focus_m(focus_m);
    const auto lens_offset = lens.Finish();
    calibration::Command::Builder command(*builder.fbb());
    command.add_action(CommandAction::SET_LENS);
    command.add_lens(lens_offset);
    builder.CheckOk(builder.Send(command.Finish()));
    factory_.RunFor(std::chrono::milliseconds(10));
  };
  set_lens(1.1);
  EXPECT_EQ(Status().error()->string_view(), "");
  // A 3 mm lens at f/1.1, with a blur of 2 pixels of 3 um, gives 1.367 m.
  factory_.RunFor(std::chrono::milliseconds(300));
  EXPECT_NEAR(Status().hyperfocal_m(), 1.3666, 1e-3);

  // The board is square to the camera and a meter away, which is too close.
  image_ = renderer_.Render(cv::Vec3d(0, 0, 0), cv::Vec3d(-0.28, -0.18, 1.0));
  factory_.RunFor(std::chrono::milliseconds(800));
  EXPECT_EQ(Status().verdict(), FrameVerdict::TOO_CLOSE);
  EXPECT_NEAR(Status().nearest_m(), 1.0, 0.05);
  EXPECT_EQ(Status().captures(), 0);
  // Two meters away, it's captured.
  image_ = renderer_.Render(cv::Vec3d(0, 0, 0), cv::Vec3d(-0.28, -0.18, 2.0));
  factory_.RunFor(std::chrono::milliseconds(800));
  EXPECT_EQ(Status().captures(), 1);

  // The Session has the lens, and it's saved for the camera.
  {
    const calibration::Session &session = Session();
    ASSERT_TRUE(session.has_lens());
    EXPECT_EQ(session.lens()->sensor()->string_view(), "AR0234");
    EXPECT_GT(session.estimated_focal_px(), 0.0);
  }
  RestartServer();
  Command(CommandAction::START);
  factory_.RunFor(std::chrono::milliseconds(300));
  EXPECT_NEAR(Status().hyperfocal_m(), 1.3666, 1e-3);

  // Focused at the hyperfocal distance, everything past half of that is in
  // focus.  So a meter away is fine.
  set_lens(1.1, 1.37);
  EXPECT_EQ(Status().error()->string_view(), "");
  factory_.RunFor(std::chrono::milliseconds(300));
  EXPECT_NEAR(Status().in_focus_near_m(), 1.3666 * 1.37 / (1.3666 + 1.37),
              1e-3);
  EXPECT_FALSE(Status().has_in_focus_far_m());
  image_ = renderer_.Render(cv::Vec3d(0, 0, 0), cv::Vec3d(-0.28, -0.18, 1.0));
  factory_.RunFor(std::chrono::milliseconds(800));
  EXPECT_NE(Status().verdict(), FrameVerdict::TOO_CLOSE);

  // Focused at 0.6 m, the range in focus ends at 1.07 m.  So 2 m is too far.
  set_lens(1.1, 0.6);
  factory_.RunFor(std::chrono::milliseconds(300));
  EXPECT_NEAR(Status().in_focus_far_m(), 1.3666 * 0.6 / (1.3666 - 0.6), 1e-3);
  image_ = renderer_.Render(cv::Vec3d(0, 0, 0), cv::Vec3d(-0.28, -0.18, 2.0));
  factory_.RunFor(std::chrono::milliseconds(800));
  EXPECT_EQ(Status().verdict(), FrameVerdict::TOO_FAR);

  // A lens that can't exist is refused.
  set_lens(0.0);
  EXPECT_NE(Status().error()->string_view(), "");
}

// Focusing measures the blur of the targets in each frame, and keeps the least.
// The print's measured size and the focus record are saved.
TEST_F(CalibrationServerTest, Focusing) {
  // The sheets to print are written when the server starts.
  EXPECT_TRUE(
      std::filesystem::exists(tmp_ / "www/calibration/focus_targets.pdf"));

  {
    auto builder = command_sender_.MakeBuilder();
    calibration::Command::Builder command(*builder.fbb());
    command.add_action(CommandAction::START);
    command.add_camera(0);
    command.add_focus(true);
    builder.CheckOk(builder.Send(command.Finish()));
    factory_.RunFor(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(Status().state(), SessionState::FOCUSING);

  // Shows sheet 0, facing the camera from 1.2 m away, with a Gaussian blur of
  // `sigma` pixels.
  const auto show = [this](double sigma) {
    constexpr double kPixelsPerMm = 4.0;
    cv::Mat paper = RenderFocusTarget(0, kPixelsPerMm);
    const double m = 1.0 / kPixelsPerMm / 1000.0;
    const cv::Matx33d K(TrueCameraMatrix());
    const cv::Vec3d t(-focus_target::kStarXMm / 1000.0,
                      -focus_target::kStarYMm / 1000.0, 1.2);
    const cv::Matx33d H = K * cv::Matx33d(1, 0, t[0], 0, 1, t[1], 0, 0, t[2]) *
                          cv::Matx33d(m, 0, 0, 0, m, 0, 0, 0, 1);
    cv::Mat image(kHeight, kWidth, CV_8UC1, cv::Scalar(100));
    cv::Mat mask(paper.size(), CV_8UC1, cv::Scalar(255)), warped, where;
    cv::warpPerspective(paper, warped, cv::Mat(H), image.size(),
                        cv::INTER_AREA);
    cv::warpPerspective(mask, where, cv::Mat(H), image.size(),
                        cv::INTER_NEAREST);
    warped.copyTo(image, where);
    cv::GaussianBlur(image, image_, cv::Size(), sigma);
    factory_.RunFor(std::chrono::milliseconds(500));
  };
  show(2.0);
  ASSERT_TRUE(Status().has_targets());
  ASSERT_EQ(Status().targets()->size(), 1u);
  const double blurred = Status().targets()->Get(0)->blur_px();
  EXPECT_TRUE(Status().targets()->Get(0)->has_blur());
  EXPECT_EQ(Status().targets()->Get(0)->sheet(), 0);
  EXPECT_NEAR(Status().targets()->Get(0)->distance_m(), 1.2, 0.05);
  show(0.7);
  const double sharper = Status().targets()->Get(0)->blur_px();
  EXPECT_LT(sharper, blurred);
  // After it's blurred again, the best is still the sharpest, until RESET_BEST.
  show(2.0);
  EXPECT_NEAR(Status().targets()->Get(0)->best_blur_px(), sharper, 1e-6);
  Command(CommandAction::RESET_BEST);
  factory_.RunFor(std::chrono::milliseconds(500));
  EXPECT_GT(Status().targets()->Get(0)->best_blur_px(), sharper);
  // The overlay has the empty first annotation, the sheet's outline, and the
  // blur's circle.
  ASSERT_TRUE(annotations_fetcher_.Fetch());
  EXPECT_EQ(annotations_fetcher_->points()->size(), 3u);

  // The calibration commands are refused while focusing.
  Command(CommandAction::CAPTURE);
  EXPECT_NE(Status().error()->string_view(), "");

  // The print's size and the focus record are saved, and are still there after
  // a restart.
  {
    auto builder = command_sender_.MakeBuilder();
    calibration::Command::Builder command(*builder.fbb());
    command.add_action(CommandAction::SET_PRINT_SCALE);
    command.add_print_a_mm(149.4);
    command.add_print_b_mm(150.3);
    builder.CheckOk(builder.Send(command.Finish()));
    factory_.RunFor(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(Status().error()->string_view(), "");
  {
    auto builder = command_sender_.MakeBuilder();
    const auto edges =
        builder.fbb()->CreateVector(std::vector<double>{1.4, 1.5, 1.4, 1.6});
    calibration::FocusRecord::Builder record(*builder.fbb());
    record.add_focus_m(1.65);
    record.add_blur_limit_px(2.0);
    record.add_centre_blur_px(1.1);
    record.add_edge_blur_px(edges);
    record.add_near_blur_px(1.8);
    record.add_locked_blur_px(1.2);
    const auto record_offset = record.Finish();
    calibration::Command::Builder command(*builder.fbb());
    command.add_action(CommandAction::SAVE_FOCUS);
    command.add_focus_record(record_offset);
    builder.CheckOk(builder.Send(command.Finish()));
    factory_.RunFor(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(Status().error()->string_view(), "");
  RestartServer();
  {
    auto builder = command_sender_.MakeBuilder();
    calibration::Command::Builder command(*builder.fbb());
    command.add_action(CommandAction::START);
    command.add_camera(0);
    command.add_focus(true);
    builder.CheckOk(builder.Send(command.Finish()));
    factory_.RunFor(std::chrono::milliseconds(10));
  }
  const calibration::Session &session = Session();
  EXPECT_NEAR(session.print_across(), 149.4 / 150, 1e-9);
  EXPECT_NEAR(session.print_down(), 150.3 / 150, 1e-9);
  ASSERT_TRUE(session.has_focus());
  EXPECT_NEAR(session.focus()->locked_blur_px(), 1.2, 1e-9);
  EXPECT_GT(session.focus()->realtime_ns(), 0);
  EXPECT_EQ(session.focus()->edge_blur_px()->size(), 4u);
}

TEST_F(CalibrationServerTest, BoardsAndRefusals) {
  Command(CommandAction::START);
  // This board needs more markers than its dictionary has.
  Command(CommandAction::SET_BOARD,
          Args().Board(calibration::BoardSpecT{
              .squares_x = 20,
              .squares_y = 20,
              .square_length = 0.04,
              .marker_length = 0.03,
              .dictionary = calibration::ArucoDictionary::DICT_5X5_100}));
  EXPECT_NE(Status().error()->string_view(), "");

  const calibration::BoardSpecT mine{
      .squares_x = 10,
      .squares_y = 7,
      .square_length = 0.05,
      .marker_length = 0.035,
      .dictionary = calibration::ArucoDictionary::DICT_4X4_50};
  Command(CommandAction::SET_BOARD, Args().Board(mine));
  EXPECT_EQ(Status().error()->string_view(), "");
  EXPECT_EQ(aos::UnpackFlatbuffer(Session().board()), mine);

  Command(CommandAction::SAVE_BOARD, Args().Board(mine));
  EXPECT_NE(Status().error()->string_view(), "") << "A board needs a name";
  Command(CommandAction::SAVE_BOARD, Args().Board(mine).BoardName("Mine"));
  EXPECT_EQ(Status().error()->string_view(), "");
  {
    const calibration::Session &session = Session();
    ASSERT_EQ(session.boards()->size(), BoardPresets().size() + 1);
    EXPECT_EQ(
        session.boards()->Get(BoardPresets().size())->name()->string_view(),
        "Mine");
    EXPECT_FALSE(session.boards()->Get(BoardPresets().size())->preset());
  }
  Command(CommandAction::DELETE_BOARD,
          Args().BoardName(BoardPresets()[0].name));
  EXPECT_NE(Status().error()->string_view(), "") << "Presets stay";

  // A new session on the same camera uses the last board, and the saved board
  // is still there after a restart.
  RestartServer();
  Command(CommandAction::START);
  {
    const calibration::Session &session = Session();
    EXPECT_EQ(aos::UnpackFlatbuffer(session.board()), mine);
    EXPECT_EQ(session.boards()->size(), BoardPresets().size() + 1);
  }

  // The server doesn't have this camera.
  Command(CommandAction::START, Args().Camera(3));
  EXPECT_NE(Status().error()->string_view(), "");

  // This camera ID isn't YY-NN.
  Command(CommandAction::SET_CAMERA_ID, Args().CameraId("cam 1"));
  EXPECT_NE(Status().error()->string_view(), "");
  Command(CommandAction::SET_CAMERA_ID, Args().CameraId("26-03"));
  EXPECT_EQ(Status().error()->string_view(), "");
  EXPECT_EQ(Session().camera_id()->string_view(), "26-03");
}

// Simulates enough of a KAYETON camera for tuning.  While its settings ask for
// RAW, it sends raw Bayer frames of two tags in warm light, at the gain it's
// set to.
class TuningTest : public CalibrationServerTest {
 protected:
  static constexpr std::array<double, 3> kLight = {0.85, 1.0, 0.45};

  TuningTest()
      : raw_sender_(test_loop_->MakeSender<CameraImage>("/camera0")),
        settings_fetcher_(
            test_loop_->MakeFetcher<CameraStreamSettings>("/camera0")),
        preview_fetcher_(
            test_loop_->MakeFetcher<CameraImage>("/camera0/gray")) {
    // The scene's reflectance.  It's gray, with two tags on white.
    scene_ = cv::Mat(kHeight, kWidth, CV_32FC1, cv::Scalar(0.3));
    for (const auto &[id, x, y, side] :
         {std::array<int, 4>{3, 300, 300, 200}, {7, 1000, 500, 160}}) {
      const int margin = side / 3;
      scene_(cv::Rect(x - margin, y - margin, side + 2 * margin,
                      side + 2 * margin)) = 0.8;
#if CV_VERSION_MINOR >= 9
      const cv::aruco::Dictionary dictionary =
          cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
      cv::Mat marker;
      cv::aruco::generateImageMarker(dictionary, id, side, marker, 1);
#else
      const cv::Ptr<cv::aruco::Dictionary> dictionary =
          cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
      cv::Mat marker;
      cv::aruco::drawMarker(dictionary, id, side, marker, 1);
#endif
      for (int r = 0; r < side; ++r) {
        for (int c = 0; c < side; ++c) {
          scene_.at<float>(y + r, x + c) =
              marker.at<uint8_t>(r, c) > 127 ? 0.8f : 0.04f;
        }
      }
    }
    raw_timer_ = test_loop_->AddTimer([this]() { SendRaw(); });
    // The base class already ran the loop, so OnRun() is too late.
    raw_timer_->Schedule(test_loop_->monotonic_now(),
                         std::chrono::milliseconds(33));
    factory_.RunFor(std::chrono::milliseconds(100));
  }

  void SendRaw() {
    // Use the settings that were sent last, like a camera does.
    settings_fetcher_.Fetch();
    if (settings_fetcher_.get() == nullptr ||
        !settings_fetcher_->has_kayeton() ||
        settings_fetcher_->kayeton()->video_type() != KayetonVideoType::RAW) {
      return;
    }
    const double gain = settings_fetcher_->kayeton()->analog_gain();
    auto builder = raw_sender_.MakeBuilder();
    uint8_t *data;
    const auto data_offset = builder.fbb()->CreateUninitializedVector(
        2 * kWidth * kHeight, 1, &data);
    for (int y = 0; y < kHeight; ++y) {
      for (int x = 0; x < kWidth; ++x) {
        const int channel = (y & 1) * 2 + (x & 1);
        const double light = channel == 1   ? kLight[0]
                             : channel == 2 ? kLight[2]
                                            : kLight[1];
        const int value = std::clamp(
            static_cast<int>(
                std::lround(42 + 120 * gain * light * scene_.at<float>(y, x))),
            0, 1023);
        data[2 * (y * kWidth + x)] = value >> 2;
        data[2 * (y * kWidth + x) + 1] = value & 3;
      }
    }
    CameraImage::Builder image(*builder.fbb());
    image.add_rows(kHeight);
    image.add_cols(kWidth);
    image.add_format(ImageFormat::BAYER_GRBG10);
    image.add_data(data_offset);
    image.add_monotonic_timestamp_ns(
        test_loop_->monotonic_now().time_since_epoch().count());
    builder.CheckOk(builder.Send(image.Finish()));
  }

  void TuneCommand(CommandAction action) {
    auto builder = command_sender_.MakeBuilder();
    calibration::Command::Builder command(*builder.fbb());
    command.add_action(action);
    command.add_camera(0);
    command.add_tune(action == CommandAction::START);
    builder.CheckOk(builder.Send(command.Finish()));
    factory_.RunFor(std::chrono::milliseconds(10));
  }

  cv::Mat scene_;
  aos::Sender<CameraImage> raw_sender_;
  aos::Fetcher<CameraStreamSettings> settings_fetcher_;
  aos::Fetcher<CameraImage> preview_fetcher_;
  aos::TimerHandler *raw_timer_;
};

// A clipped tag is at least as bright as it looks, but could be much brighter.
// So SOLVE_GAIN solves again with the tags measured at each gain it sets, until
// the gain stops changing.  This starts at 14x, where about 4x is right, and
// one SOLVE_GAIN has to be enough.
TEST_F(TuningTest, SolvesTheGainFromClippedTags) {
  TuneCommand(CommandAction::START);
  factory_.RunFor(std::chrono::milliseconds(800));
  {
    auto builder = command_sender_.MakeBuilder();
    calibration::TuningSettings::Builder tuning(*builder.fbb());
    tuning.add_analog_gain_code(62);
    const auto settings = tuning.Finish();
    calibration::Command::Builder command(*builder.fbb());
    command.add_action(CommandAction::SET_TUNING);
    command.add_camera(0);
    command.add_tuning(settings);
    builder.CheckOk(builder.Send(command.Finish()));
  }
  factory_.RunFor(std::chrono::milliseconds(1200));
  ASSERT_GT(tuning::AnalogGainOfCode(
                Status().tuning()->settings()->analog_gain_code()),
            10.0);
  // The tags' white is clipped.
  EXPECT_GT(Status().tuning()->white_fraction()->Get(1), 0.99);

  TuneCommand(CommandAction::SOLVE_GAIN);
  factory_.RunFor(std::chrono::seconds(5));
  const double gain = tuning::AnalogGainOfCode(
      Status().tuning()->settings()->analog_gain_code());
  EXPECT_LE(120 * gain * 0.8, 0.7 * 978 + 1);
  EXPECT_GT(120 * gain * 0.8, 0.6 * 978);
}

// Tunes a camera.  This measures the tags in raw images, and solves for the
// gain, white balance and white level from them.  Then it saves those on the
// robot, and puts the camera back to processed images.
TEST_F(TuningTest, TunesFromTheTags) {
  TuneCommand(CommandAction::START);
  EXPECT_EQ(Status().state(), SessionState::TUNING);
  // The tags are measured once the frames have the gain that was sent.
  factory_.RunFor(std::chrono::milliseconds(800));
  settings_fetcher_.Fetch();
  ASSERT_NE(settings_fetcher_.get(), nullptr);
  EXPECT_EQ(settings_fetcher_->kayeton()->video_type(), KayetonVideoType::RAW);

  const calibration::TuningStatus *tuning = Status().tuning();
  ASSERT_NE(tuning, nullptr);
  EXPECT_TRUE(tuning->raw());
  ASSERT_EQ(tuning->tags()->size(), 2u);
  // At a gain of 4, the tags' white is 42 + 120 * 4 * 0.8 = 426 in green, out
  // of 1020.
  EXPECT_NEAR(tuning->white_fraction()->Get(1), (426 - 42) / 978.0, 0.02);
  EXPECT_EQ(tuning->histogram()->size(), 192u);

  // The preview is full size and in color.  The light is warm, with 0.85 as
  // much red as green, and 0.45 as much blue.  Without white balance, the gray
  // background has too little blue, so U is low.  Its red is nearly neutral.
  // If red and blue were swapped, V would be far below 128 too.
  const auto background_uv = [this]() {
    preview_fetcher_.Fetch();
    EXPECT_NE(preview_fetcher_.get(), nullptr);
    const int cols = preview_fetcher_->cols(), rows = preview_fetcher_->rows();
    const uint8_t *data = preview_fetcher_->data()->data();
    // This is pixel (1400, 100), which is far from the tags.  The U and V
    // planes are half size.
    const int at = 50 * (cols / 2) + 700;
    return std::make_pair(static_cast<int>(data[rows * cols + at]),
                          static_cast<int>(data[rows * cols * 5 / 4 + at]));
  };
  preview_fetcher_.Fetch();
  ASSERT_NE(preview_fetcher_.get(), nullptr);
  EXPECT_EQ(preview_fetcher_->format(), ImageFormat::YUV420);
  EXPECT_EQ(preview_fetcher_->cols(), kWidth);
  EXPECT_EQ(preview_fetcher_->rows(), kHeight);
  {
    const auto [u, v] = background_uv();
    EXPECT_LT(u, 120);
    EXPECT_GT(v, 120);
  }

  // The gain of each color is 64 * green / that color.
  TuneCommand(CommandAction::SOLVE_WHITE_BALANCE);
  factory_.RunFor(std::chrono::milliseconds(300));
  tuning = Status().tuning();
  EXPECT_NEAR(tuning->settings()->white_balance()->Get(0), 64 / 0.85, 1.5);
  EXPECT_EQ(tuning->settings()->white_balance()->Get(1), 64);
  EXPECT_NEAR(tuning->settings()->white_balance()->Get(2), 64 / 0.45, 2.5);
  // The gray background is gray in the preview now.
  {
    const auto [u, v] = background_uv();
    EXPECT_NEAR(u, 128, 3);
    EXPECT_NEAR(v, 128, 3);
  }

  // The gain puts the tags' white in green at no more than 70% of the range.
  TuneCommand(CommandAction::SOLVE_GAIN);
  factory_.RunFor(std::chrono::milliseconds(900));
  tuning = Status().tuning();
  const double gain =
      tuning::AnalogGainOfCode(tuning->settings()->analog_gain_code());
  EXPECT_LE(120 * gain * 0.8, 0.7 * 978 + 1);
  EXPECT_GT(120 * gain * 0.8, 0.6 * 978);
  EXPECT_LE(tuning->white_fraction()->Get(1), 0.71);

  // The white level puts the tags' white at 205.
  TuneCommand(CommandAction::SOLVE_WHITE_LEVEL);
  factory_.RunFor(std::chrono::milliseconds(300));
  tuning = Status().tuning();
  EXPECT_NEAR(255 * tuning::SrgbEncode(120 * gain * 0.8 /
                                       tuning->settings()->white_level()),
              205, 2);

  // This saves the robot's shutter and gain, and the camera's own settings.
  TuneCommand(CommandAction::SAVE_TUNING);
  factory_.RunFor(std::chrono::milliseconds(300));
  EXPECT_TRUE(Status().tuning()->saved());
  const std::optional<aos::FlatbufferDetachedBuffer<SavedCameraSettings>>
      saved = ReadSavedCameraSettings(tmp_ / "camera_settings.json");
  ASSERT_TRUE(saved.has_value());
  EXPECT_NEAR(saved->message().robot()->kayeton()->analog_gain(), gain, 1e-3);
  ASSERT_EQ(saved->message().cameras()->size(), 1u);
  const KayetonIspSettings *camera =
      saved->message().cameras()->Get(0)->settings()->kayeton();
  EXPECT_EQ(camera->white_balance()->green(), 64);
  EXPECT_TRUE(camera->disable_sharpening());
  EXPECT_EQ(camera->noise_filter(), KayetonNoiseFilter::OFF);

  // FINISH puts the camera back to its saved settings, with processed images.
  TuneCommand(CommandAction::FINISH);
  settings_fetcher_.Fetch();
  ASSERT_NE(settings_fetcher_.get(), nullptr);
  EXPECT_NE(settings_fetcher_->kayeton()->video_type(), KayetonVideoType::RAW);
  EXPECT_NEAR(settings_fetcher_->kayeton()->analog_gain(), gain, 1e-3);
  EXPECT_EQ(settings_fetcher_->kayeton()->white_balance()->green(), 64);
}

// Simulates a plain camera, like a ThriftyCam.  It's black and white, and only
// has a shutter and a gain, which set how bright its images are.
class PlainCameraTest : public TuningTest {
 protected:
  PlainCameraTest()
      : status_sender_(test_loop_->MakeSender<CameraStatus>("/camera0")) {
    status_timer_ = test_loop_->AddTimer([this]() { SendStatus(); });
    status_timer_->Schedule(test_loop_->monotonic_now(),
                            std::chrono::milliseconds(500));
    look_timer_ = test_loop_->AddTimer([this]() { Expose(); });
    look_timer_->Schedule(test_loop_->monotonic_now(),
                          std::chrono::milliseconds(33));
    factory_.RunFor(std::chrono::milliseconds(200));
  }

  void SendStatus() {
    auto builder = status_sender_.MakeBuilder();
    CameraControl::Builder gain(*builder.fbb());
    gain.add_value(gain_);
    gain.add_minimum(0);
    gain.add_maximum(64);
    const auto gain_offset = gain.Finish();
    CameraStatus::Builder status(*builder.fbb());
    status.add_model(CameraModel::THRIFTY_OV9281);
    status.add_gain(gain_offset);
    builder.CheckOk(builder.Send(status.Finish()));
  }

  // Draws the scene with the settings that were sent last.
  void Expose() {
    settings_fetcher_.Fetch();
    if (settings_fetcher_.get() != nullptr) {
      if (settings_fetcher_->has_exposure_100us()) {
        exposure_100us_ = settings_fetcher_->exposure_100us();
      }
      if (settings_fetcher_->has_gain()) gain_ = settings_fetcher_->gain();
    }
    if (std::pair(exposure_100us_, gain_) == shown_) return;
    shown_ = {exposure_100us_, gain_};
    image_.create(scene_.size(), CV_8U);
    for (int y = 0; y < scene_.rows; ++y) {
      for (int x = 0; x < scene_.cols; ++x) {
        image_.at<uint8_t>(y, x) =
            std::lround(255 * tuning::SrgbEncode(std::min(
                                  1.0, 0.00127 * exposure_100us_ * gain_ *
                                           scene_.at<float>(y, x))));
      }
    }
  }

  void Set(int shutter_us, int gain) {
    auto builder = command_sender_.MakeBuilder();
    calibration::TuningSettings::Builder tuning(*builder.fbb());
    tuning.add_shutter_us(shutter_us);
    tuning.add_gain(gain);
    const auto settings = tuning.Finish();
    calibration::Command::Builder command(*builder.fbb());
    command.add_action(CommandAction::SET_TUNING);
    command.add_camera(0);
    command.add_tuning(settings);
    builder.CheckOk(builder.Send(command.Finish()));
  }

  aos::Sender<CameraStatus> status_sender_;
  aos::TimerHandler *status_timer_;
  aos::TimerHandler *look_timer_;
  int exposure_100us_ = 15;
  int gain_ = 16;
  std::pair<int, int> shown_ = {-1, -1};
};

// A plain camera's tags are measured in its processed images.  SOLVE_GAIN finds
// the gain from images that are too dark or too bright.  Only the shutter and
// the gain are sent and saved.
TEST_F(PlainCameraTest, TunesAShutterAndAGain) {
  TuneCommand(CommandAction::START);
  ASSERT_EQ(Status().state(), SessionState::TUNING);
  EXPECT_TRUE(Status().tuning()->plain());
  EXPECT_FALSE(Status().tuning()->raw());
  EXPECT_EQ(Status().tuning()->gain_max(), 64);
  // The camera has been setting its own exposure, so there is a shutter to
  // save.
  EXPECT_FALSE(Status().tuning()->saved());
  for (const int gain : {3, 64}) {
    SCOPED_TRACE(gain);
    // This is rounded to the 100 us steps that the camera takes.
    Set(1540, gain);
    factory_.RunFor(std::chrono::milliseconds(2500));
    ASSERT_EQ(Status().tuning()->settings()->shutter_us(), 1500u);
    ASSERT_EQ(Status().tuning()->tags()->size(), 2u);
    TuneCommand(CommandAction::SOLVE_GAIN);
    factory_.RunFor(std::chrono::seconds(15));
    // 205 is 0.61 of the light that clips, which takes a gain of 40.
    EXPECT_NEAR(Status().tuning()->settings()->gain(), 40, 5);
    EXPECT_NEAR(Status().tuning()->tags()->Get(0)->white()->Get(0)->mean(), 205,
                12);
  }
  settings_fetcher_.Fetch();
  EXPECT_FALSE(settings_fetcher_->has_kayeton());
  EXPECT_EQ(settings_fetcher_->exposure_100us(), 15u);

  // Only cameras with color have a white balance.
  TuneCommand(CommandAction::SOLVE_WHITE_BALANCE);
  EXPECT_THAT(Status().error()->str(), ::testing::HasSubstr("shutter"));

  TuneCommand(CommandAction::VERIFY);
  factory_.RunFor(std::chrono::seconds(25));
  ASSERT_TRUE(Status().tuning()->has_verify());
  EXPECT_TRUE(Status().tuning()->verify()->done());
  EXPECT_NEAR(Status().tuning()->verify()->detections(), 2, 0.05);

  const int gain = Status().tuning()->settings()->gain();
  TuneCommand(CommandAction::SAVE_TUNING);
  EXPECT_TRUE(Status().tuning()->saved());
  const auto saved = ReadSavedCameraSettings(tmp_ / "camera_settings.json");
  ASSERT_TRUE(saved.has_value());
  EXPECT_EQ(saved->message().robot()->exposure_100us(), 15u);
  EXPECT_EQ(static_cast<int>(saved->message().robot()->gain()), gain);
  EXPECT_FALSE(saved->message().robot()->has_kayeton());
  EXPECT_FALSE(saved->message().has_cameras());
}

// With the settings for a match, a board is too dark to calibrate with.  The
// server opens the shutter for the board, leaves the gain alone, and restores
// the shutter afterwards.
TEST_F(PlainCameraTest, LightsTheBoardByItsShutter) {
  {
    const aos::FlatbufferDetachedBuffer<SavedCameraSettings> dark =
        aos::JsonToFlatbuffer<SavedCameraSettings>(
            R"({"robot": {"exposure_100us": 10, "gain": 8}})");
    ASSERT_TRUE(WriteSavedCameraSettings(tmp_ / "camera_settings.json",
                                         dark.message()));
  }
  exposure_100us_ = 10;
  gain_ = 8;
  const cv::Mat board =
      renderer_.Render(cv::Vec3d(0.1, 0.1, 0), cv::Vec3d(-0.28, -0.18, 1.0));
  board.convertTo(scene_, CV_32F, 0.8 / 255);
  shown_ = {-1, -1};
  factory_.RunFor(std::chrono::milliseconds(200));
  Command(CommandAction::START);
  factory_.RunFor(std::chrono::seconds(8));
  EXPECT_GT(exposure_100us_, 30);
  EXPECT_LE(exposure_100us_, 160);
  EXPECT_EQ(gain_, 8);
  Command(CommandAction::CANCEL);
  factory_.RunFor(std::chrono::seconds(1));
  EXPECT_EQ(exposure_100us_, 10);
}

// Tuning doesn't start on a camera that the server doesn't have.
TEST_F(CalibrationServerTest, TuningNeedsRawImages) {
  auto builder = command_sender_.MakeBuilder();
  calibration::Command::Builder command(*builder.fbb());
  command.add_action(CommandAction::START);
  command.add_camera(1);
  command.add_tune(true);
  builder.CheckOk(builder.Send(command.Finish()));
  factory_.RunFor(std::chrono::milliseconds(300));
  EXPECT_NE(Status().state(), SessionState::TUNING);
}

}  // namespace
}  // namespace frc::vision::testing
