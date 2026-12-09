#include <filesystem>
#include <random>

#include "gmock/gmock.h"
#include "gtest/gtest.h"
#include "opencv2/aruco.hpp"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"

#include "aos/events/simulated_event_loop.h"
#include "aos/flatbuffer_merge.h"
#include "aos/testing/path.h"
#include "aos/testing/tmpdir.h"
#include "frc/vision/calibration/calibration_server_lib.h"
#include "frc/vision/calibration/charuco_detector.h"
#include "frc/vision/calibration/charuco_rendering.h"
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

// A command's arguments.
struct Args {
  int camera = 0;
  int target_captures = 0;
  std::optional<BoardSpec> board;
  std::string board_name;
  std::string camera_id;
  bool force = false;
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
  Args &Board(const BoardSpec &value) {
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
  Args &Force() {
    force = true;
    return *this;
  }
};

// Draws a board as the true camera sees it.
class BoardRenderer {
 public:
  explicit BoardRenderer(const BoardSpec &spec)
      : board_(MakeCharucoBoard(spec)) {}

  // The board at a pose, board to camera.
  cv::Mat Render(const cv::Vec3d &rvec, const cv::Vec3d &tvec) const {
    return RenderBoard(board_, TrueCameraMatrix(), cv::Size(kWidth, kHeight),
                       rvec, tvec)
        .image;
  }

 private:
  cv::Ptr<cv::aruco::CharucoBoard> board_;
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
        renderer_(BoardSpec{}) {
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
    // Watchers only see what's sent once they're running.
    factory_.RunFor(std::chrono::milliseconds(100));
  }

  // The camera's calibration, a little off.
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
      board = PackBoardSpec(fbb, *args.board);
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
                        .tag_size = 0.1651,
                        .camera_settings_file = tmp_ / "camera_settings.json",
                        .good_px = good_px_,
                    });
  }

  // The latest status.
  const calibration::Status &Status() {
    status_fetcher_.Fetch();
    EXPECT_NE(status_fetcher_.get(), nullptr);
    return *status_fetcher_;
  }

  const calibration::Session &Session() {
    // Long enough for the next one.
    factory_.RunFor(std::chrono::milliseconds(1100));
    session_fetcher_.Fetch();
    EXPECT_NE(session_fetcher_.get(), nullptr);
    return *session_fetcher_;
  }

  // Holds the board still at each of `count` poses, long enough to capture.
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

  // Runs until the solve finishes: it's on another thread, in real time.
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
  // Collecting stops at the captures asked for unless a test asks for it to
  // go on until the worst is good.
  double good_px_ = 1000.0;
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

TEST_F(CalibrationServerTest, IdleUntilStarted) {
  factory_.RunFor(std::chrono::seconds(1));
  EXPECT_EQ(Status().state(), SessionState::IDLE);
  EXPECT_EQ(Status().verdict(), FrameVerdict::NOT_COLLECTING);
  Command(CommandAction::CAPTURE);
  EXPECT_NE(Status().error()->string_view(), "");
}

// The captures asked for are the least: collecting goes on, for where the lens
// is least known, until that's good.
TEST_F(CalibrationServerTest, CollectsUntilTheWorstIsGood) {
  good_px_ = 1e-6;
  RestartServer();
  Command(CommandAction::START, Args().Target(10));
  ShowPoses(16);
  EXPECT_GT(Status().captures(), 10);
  EXPECT_NE(Status().verdict(), FrameVerdict::TARGET_REACHED);
  EXPECT_EQ(Status().target_captures(), 10);
  EXPECT_NEAR(Status().good_px(), 1e-6, 1e-12);
  EXPECT_EQ(Status().max_captures(), 500);
  EXPECT_GT(Status().worst_uncertainty_px(), Status().uncertainty_px());
}

// FLASH stores the solve in the camera's flash through camera_reader, and says
// how it went.
TEST_F(CalibrationServerTest, FlashesTheSolveThroughCameraReader) {
  // camera_reader with a KAYETON camera: it keeps what it's asked to store,
  // and says so.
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
  // The session's camera_id and the solve, not the robot's parts.
  ASSERT_TRUE(stored.has_value());
  EXPECT_EQ(stored->message().camera_id()->string_view(), "25-01");
  ASSERT_TRUE(stored->message().has_calibration());
  EXPECT_EQ(stored->message().calibration()->intrinsics()->size(), 9u);
  EXPECT_FALSE(stored->message().calibration()->has_fixed_extrinsics());
  EXPECT_FALSE(stored->message().calibration()->has_node_name());
  EXPECT_GT(stored->message().write_timestamp_ns(), 0);
  // And it says what the camera has now.
  EXPECT_EQ(Status().stored_camera_id()->string_view(), "25-01");
  EXPECT_TRUE(Status().has_stored_calibration_timestamp());

  // A camera without flash says so.
  kayeton = false;
  send_status();
  Command(CommandAction::FLASH, Args().Force());
  EXPECT_THAT(Status().error()->string_view(),
              ::testing::HasSubstr("isn't a KAYETON camera"));
}

// The page's state is kept with the session, for every page to show, until
// the next session.
TEST_F(CalibrationServerTest, KeepsThePagesState) {
  Command(CommandAction::START, Args().Target(10));
  EXPECT_EQ(Session().page_state()->string_view(), "");
  Command(CommandAction::SET_PAGE_STATE,
          Args().PageState(R"({"step":"coverage"})"));
  EXPECT_EQ(Status().error()->string_view(), "");
  EXPECT_EQ(Session().page_state()->string_view(), R"({"step":"coverage"})");
  // Too big to keep.
  Command(CommandAction::SET_PAGE_STATE,
          Args().PageState(std::string(1500, 'x')));
  EXPECT_NE(Status().error()->string_view(), "");
  EXPECT_EQ(Session().page_state()->string_view(), R"({"step":"coverage"})");
  // A new session starts with none.
  Command(CommandAction::CANCEL);
  Command(CommandAction::START, Args().Target(10));
  EXPECT_EQ(Session().page_state()->string_view(), "");
}

TEST_F(CalibrationServerTest, CalibratesSavesAndRemembers) {
  Command(CommandAction::START, Args().Target(12));
  EXPECT_EQ(Status().state(), SessionState::COLLECTING);
  EXPECT_EQ(Status().error()->string_view(), "");
  {
    const calibration::Session &session = Session();
    EXPECT_EQ(session.camera(), 0);
    EXPECT_EQ(session.camera_id()->string_view(), "25-01");
    EXPECT_EQ(BoardSpecFromFlatbuffer(*session.board()), BoardSpec{});
    EXPECT_GE(session.boards()->size(), BoardPresets().size());
    EXPECT_TRUE(session.has_current());
    EXPECT_EQ(session.target_captures(), 12);
    ASSERT_TRUE(session.has_board_image_path());
    EXPECT_TRUE(std::filesystem::exists(tmp_ / "www/calibration/board.png"));
  }

  // No board: no corners.
  image_ = cv::Mat(kHeight, kWidth, CV_8UC1, cv::Scalar(128));
  factory_.RunFor(std::chrono::milliseconds(300));
  EXPECT_EQ(Status().verdict(), FrameVerdict::TOO_FEW_CORNERS);

  const int sequence = Status().session_sequence();
  ShowPoses(16);
  EXPECT_EQ(Status().captures(), 12);
  EXPECT_GT(Status().session_sequence(), sequence);
  EXPECT_EQ(Status().verdict(), FrameVerdict::TARGET_REACHED);
  // How well the lens is known, and where to put the board next.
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
    // The corners, then the target's outline, dashed.
    const auto *points = annotations_fetcher_->points();
    ASSERT_EQ(points->size(), 2u);
    EXPECT_GT(points->Get(0)->points()->size(), 15u);
    EXPECT_EQ(points->Get(1)->type(),
              foxglove::PointsAnnotationType::LINE_LIST);
    EXPECT_GT(points->Get(1)->points()->size(), 8u);
  }
  // Skipped, the target moves somewhere else.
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
    ASSERT_EQ(session.captures()->size(), 12u);
    EXPECT_GE(session.captures()->Get(0)->corners()->size(), 15u);
    // Each capture shrank the uncertainty.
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

  // Solved in the background, unasked, while still collecting.
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::minutes(1)) {
      factory_.RunFor(std::chrono::milliseconds(200));
      session_fetcher_.Fetch();
      if (session_fetcher_.get() != nullptr && session_fetcher_->has_solve() &&
          session_fetcher_->solve()->captures() == 12) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const calibration::Session &session = Session();
    ASSERT_TRUE(session.has_solve());
    EXPECT_EQ(session.solve()->captures(), 12);
    EXPECT_LT(session.solve()->reprojection_error(), 0.05);
    EXPECT_NE(Status().state(), SessionState::SOLVING);
  }

  // The board can't change under the captures.
  Command(CommandAction::SET_BOARD, Args().Board(BoardPresets()[1].spec));
  EXPECT_NE(Status().error()->string_view(), "");

  // The captures' images, to calibrate from offline.
  Command(CommandAction::EXPORT_IMAGES);
  EXPECT_EQ(Status().error()->string_view(), "");
  {
    const calibration::Session &session = Session();
    EXPECT_EQ(session.images_exported(), 12);
    const std::filesystem::path zip =
        tmp_ / "www" /
        std::filesystem::path(session.images_download_path()->string_view())
            .filename();
    EXPECT_EQ(session.images_download_path()->string_view().substr(0, 13),
              "/calibration/");
    ASSERT_TRUE(
        std::filesystem::exists(tmp_ / "www" / "calibration" / zip.filename()));
    // 12 PNGs of 1600x1304, compressed: tens of kilobytes each even of these
    // synthetic images.
    EXPECT_GT(std::filesystem::file_size(tmp_ / "www" / "calibration" /
                                         zip.filename()),
              12u * 20000u);
  }

  Command(CommandAction::UNDO);
  EXPECT_EQ(Status().captures(), 11);

  // Nothing in view while it solves, or the view undone would be captured
  // again.
  image_ = cv::Mat(kHeight, kWidth, CV_8UC1, cv::Scalar(128));
  Command(CommandAction::SOLVE);
  WaitForSolve();
  EXPECT_EQ(Status().state(), SessionState::SOLVED);
  {
    const calibration::Session &session = Session();
    ASSERT_TRUE(session.has_solve());
    const calibration::Solve &solve = *session.solve();
    EXPECT_EQ(solve.error()->string_view(), "");
    // Its corners are found to a few hundredths of a pixel, so the solve
    // fits them as well.
    EXPECT_LT(solve.reprojection_error(), 0.05);
    EXPECT_EQ(solve.captures(), 11);
    ASSERT_EQ(solve.capture_errors()->size(), 11u);
    ASSERT_EQ(solve.residuals()->size(), 11u);
    const auto *intrinsics = solve.calibration()->intrinsics();
    EXPECT_NEAR(intrinsics->Get(0), 1000.0, 10.0);
    EXPECT_NEAR(intrinsics->Get(2), 805.0, 10.0);
    EXPECT_NEAR(intrinsics->Get(5), 650.0, 10.0);
    EXPECT_EQ(BoardSpecFromFlatbuffer(*solve.calibration()->board()),
              BoardSpec{});
    // New calibrations are Kannala-Brandt's.
    EXPECT_EQ(solve.calibration()->distortion_model(),
              calibration::DistortionModel::KANNALA_BRANDT);
    EXPECT_EQ(solve.calibration()->dist_coeffs()->size(), 4u);
  }

  // Validate the current and solved calibrations on new frames: the solved
  // one, from these very images, fits; the current one, a little off, less.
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
    // Straightness, then rigidity's distance and angle.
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

  // Solved isn't the end: a view that helps is still captured, and it's
  // collecting again.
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

  // The target is remembered for next time.
  Command(CommandAction::FINISH);
  RestartServer();
  Command(CommandAction::START);
  EXPECT_EQ(Session().target_captures(), 12);
}

// A lens focused at infinity: nearer than its hyperfocal distance, the board
// is out of focus, so it isn't captured, and targets stay beyond it.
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
  // 3 mm at f/1.1, 2 pixels of 3 um: 1.367 m.
  factory_.RunFor(std::chrono::milliseconds(300));
  EXPECT_NEAR(Status().hyperfocal_m(), 1.3666, 1e-3);

  // Square on, a meter away: too close.
  image_ = renderer_.Render(cv::Vec3d(0, 0, 0), cv::Vec3d(-0.28, -0.18, 1.0));
  factory_.RunFor(std::chrono::milliseconds(800));
  EXPECT_EQ(Status().verdict(), FrameVerdict::TOO_CLOSE);
  EXPECT_NEAR(Status().nearest_m(), 1.0, 0.05);
  EXPECT_EQ(Status().captures(), 0);
  // Two meters: captured.
  image_ = renderer_.Render(cv::Vec3d(0, 0, 0), cv::Vec3d(-0.28, -0.18, 2.0));
  factory_.RunFor(std::chrono::milliseconds(800));
  EXPECT_EQ(Status().captures(), 1);

  // The session says the lens, and it's kept for the camera.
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

  // Focused at the hyperfocal distance, it's in focus from half of it: a
  // meter away is fine.
  set_lens(1.1, 1.37);
  EXPECT_EQ(Status().error()->string_view(), "");
  factory_.RunFor(std::chrono::milliseconds(300));
  EXPECT_NEAR(Status().in_focus_near_m(), 1.3666 * 1.37 / (1.3666 + 1.37),
              1e-3);
  EXPECT_FALSE(Status().has_in_focus_far_m());
  image_ = renderer_.Render(cv::Vec3d(0, 0, 0), cv::Vec3d(-0.28, -0.18, 1.0));
  factory_.RunFor(std::chrono::milliseconds(800));
  EXPECT_NE(Status().verdict(), FrameVerdict::TOO_CLOSE);

  // Focused at 0.6 m, it's sharp only to 1.07 m: 2 m is too far.
  set_lens(1.1, 0.6);
  factory_.RunFor(std::chrono::milliseconds(300));
  EXPECT_NEAR(Status().in_focus_far_m(), 1.3666 * 0.6 / (1.3666 - 0.6), 1e-3);
  image_ = renderer_.Render(cv::Vec3d(0, 0, 0), cv::Vec3d(-0.28, -0.18, 2.0));
  factory_.RunFor(std::chrono::milliseconds(800));
  EXPECT_EQ(Status().verdict(), FrameVerdict::TOO_FAR);

  // Nonsense is refused.
  set_lens(0.0);
  EXPECT_NE(Status().error()->string_view(), "");
}

// Focusing: the targets in each frame, their blur and the least seen, the
// print's measured size, and the focus kept for the camera.
TEST_F(CalibrationServerTest, Focusing) {
  // The sheets to print are there from the start.
  EXPECT_TRUE(
      std::filesystem::exists(tmp_ / "www/calibration/focus_target_1.pdf"));
  EXPECT_TRUE(
      std::filesystem::exists(tmp_ / "www/calibration/focus_target_5.pdf"));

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

  // Sheet 0 squarely in front of the camera, 1.2 m away, blurred some.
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
  // Blurred again, the best is still the sharpest seen, until reset.
  show(2.0);
  EXPECT_NEAR(Status().targets()->Get(0)->best_blur_px(), sharper, 1e-6);
  Command(CommandAction::RESET_BEST);
  factory_.RunFor(std::chrono::milliseconds(500));
  EXPECT_GT(Status().targets()->Get(0)->best_blur_px(), sharper);
  // camera_streamer draws the sheet and its blur circle.
  ASSERT_TRUE(annotations_fetcher_.Fetch());
  EXPECT_EQ(annotations_fetcher_->points()->size(), 3u);

  // Calibrating's commands are refused while focusing.
  Command(CommandAction::CAPTURE);
  EXPECT_NE(Status().error()->string_view(), "");

  // The print's size, and the focus record, are kept.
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
    const auto corners =
        builder.fbb()->CreateVector(std::vector<double>{1.4, 1.5, 1.4, 1.6});
    calibration::FocusRecord::Builder record(*builder.fbb());
    record.add_focus_m(1.65);
    record.add_blur_limit_px(2.0);
    record.add_centre_blur_px(1.1);
    record.add_corner_blur_px(corners);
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
  EXPECT_EQ(session.focus()->corner_blur_px()->size(), 4u);
}

TEST_F(CalibrationServerTest, BoardsAndRefusals) {
  Command(CommandAction::START);
  // A board too big for its dictionary.
  Command(CommandAction::SET_BOARD,
          Args().Board(BoardSpec{20, 20, 0.04, 0.03, "DICT_5X5_100"}));
  EXPECT_NE(Status().error()->string_view(), "");

  const BoardSpec mine{10, 7, 0.05, 0.035, "DICT_4X4_50"};
  Command(CommandAction::SET_BOARD, Args().Board(mine));
  EXPECT_EQ(Status().error()->string_view(), "");
  EXPECT_EQ(BoardSpecFromFlatbuffer(*Session().board()), mine);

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

  // Another session on the same camera starts on the last board used, and
  // the saved board survives a restart.
  RestartServer();
  Command(CommandAction::START);
  {
    const calibration::Session &session = Session();
    EXPECT_EQ(BoardSpecFromFlatbuffer(*session.board()), mine);
    EXPECT_EQ(session.boards()->size(), BoardPresets().size() + 1);
  }

  // A camera it doesn't have.
  Command(CommandAction::START, Args().Camera(3));
  EXPECT_NE(Status().error()->string_view(), "");

  // A camera id that isn't YY-NN.
  Command(CommandAction::SET_CAMERA_ID, Args().CameraId("cam 1"));
  EXPECT_NE(Status().error()->string_view(), "");
  Command(CommandAction::SET_CAMERA_ID, Args().CameraId("26-03"));
  EXPECT_EQ(Status().error()->string_view(), "");
  EXPECT_EQ(Session().camera_id()->string_view(), "26-03");
}

// A KAYETON camera, as far as tuning needs: answers the settings it's sent
// with raw Bayer frames of two tags, under warm light, at the gain it's set
// to, while they ask for RAW.
class TuningTest : public CalibrationServerTest {
 protected:
  static constexpr std::array<double, 3> kLight = {0.85, 1.0, 0.45};

  TuningTest()
      : raw_sender_(test_loop_->MakeSender<CameraImage>("/camera0")),
        settings_fetcher_(
            test_loop_->MakeFetcher<CameraStreamSettings>("/camera0")),
        preview_fetcher_(
            test_loop_->MakeFetcher<CameraImage>("/camera0/gray")) {
    // The scene, in reflectance: gray, and two tags on white.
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
    // The loop's already running: the base class ran it.
    raw_timer_->Schedule(test_loop_->monotonic_now(),
                         std::chrono::milliseconds(33));
    factory_.RunFor(std::chrono::milliseconds(100));
  }

  void SendRaw() {
    // At the settings last sent, as a camera keeps streaming.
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

// Tags clipped far over (14x where 4x would do) only say they're at least so
// bright: SOLVE_GAIN solves again from each gain it sets, measured there,
// until it stops changing, so one press is enough.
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
  ASSERT_GT(tuning::AnalogGainOfCode(Status().tuning()->settings()->analog_gain_code()),
            10.0);
  // Tag white clips.
  EXPECT_GT(Status().tuning()->white_fraction()->Get(1), 0.99);

  TuneCommand(CommandAction::SOLVE_GAIN);
  factory_.RunFor(std::chrono::seconds(5));
  const double gain = tuning::AnalogGainOfCode(
      Status().tuning()->settings()->analog_gain_code());
  EXPECT_LE(120 * gain * 0.8, 0.7 * 978 + 1);
  EXPECT_GT(120 * gain * 0.8, 0.6 * 978);
}

// Tuning: raw from the camera, the tags measured, the gain, white balance and
// white level solved from them, saved on the robot, and the camera back to
// processed images after.
TEST_F(TuningTest, TunesFromTheTags) {
  TuneCommand(CommandAction::START);
  EXPECT_EQ(Status().state(), SessionState::TUNING);
  // The tags are measured once frames are at the gain sent.
  factory_.RunFor(std::chrono::milliseconds(800));
  settings_fetcher_.Fetch();
  ASSERT_NE(settings_fetcher_.get(), nullptr);
  EXPECT_EQ(settings_fetcher_->kayeton()->video_type(), KayetonVideoType::RAW);

  const calibration::TuningStatus *tuning = Status().tuning();
  ASSERT_NE(tuning, nullptr);
  EXPECT_TRUE(tuning->raw());
  ASSERT_EQ(tuning->tags()->size(), 2u);
  // 4x: tag white green is 42 + 120 * 4 * 0.8, 426, of 1020.
  EXPECT_NEAR(tuning->white_fraction()->Get(1), (426 - 42) / 978.0, 0.02);
  EXPECT_EQ(tuning->histogram()->size(), 192u);

  // The preview, full size, in color: under the warm light (red 0.85, blue
  // 0.45 of green), before white balance, the gray background is short of
  // blue but near neutral in red; with red and blue swapped, V would be far
  // below 128 too.
  const auto background_uv = [this]() {
    preview_fetcher_.Fetch();
    EXPECT_NE(preview_fetcher_.get(), nullptr);
    const int cols = preview_fetcher_->cols(), rows = preview_fetcher_->rows();
    const uint8_t *data = preview_fetcher_->data()->data();
    // (1400, 100), well away from the tags, in the half size U and V planes.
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

  // White balance: 64 * green / each.
  TuneCommand(CommandAction::SOLVE_WHITE_BALANCE);
  factory_.RunFor(std::chrono::milliseconds(300));
  tuning = Status().tuning();
  EXPECT_NEAR(tuning->settings()->white_balance()->Get(0), 64 / 0.85, 1.5);
  EXPECT_EQ(tuning->settings()->white_balance()->Get(1), 64);
  EXPECT_NEAR(tuning->settings()->white_balance()->Get(2), 64 / 0.45, 2.5);
  // And the preview's gray is gray.
  {
    const auto [u, v] = background_uv();
    EXPECT_NEAR(u, 128, 3);
    EXPECT_NEAR(v, 128, 3);
  }

  // The gain: tag white green at most 70% of the range.
  TuneCommand(CommandAction::SOLVE_GAIN);
  factory_.RunFor(std::chrono::milliseconds(900));
  tuning = Status().tuning();
  const double gain =
      tuning::AnalogGainOfCode(tuning->settings()->analog_gain_code());
  EXPECT_LE(120 * gain * 0.8, 0.7 * 978 + 1);
  EXPECT_GT(120 * gain * 0.8, 0.6 * 978);
  EXPECT_LE(tuning->white_fraction()->Get(1), 0.71);

  // The white level: tag white at 205.
  TuneCommand(CommandAction::SOLVE_WHITE_LEVEL);
  factory_.RunFor(std::chrono::milliseconds(300));
  tuning = Status().tuning();
  EXPECT_NEAR(255 * tuning::SrgbEncode(120 * gain * 0.8 /
                                       tuning->settings()->white_level()),
              205, 2);

  // Saved: the robot's shutter and gain, the camera's own.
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

  // Finishing: the camera's saved settings, processed.
  TuneCommand(CommandAction::FINISH);
  settings_fetcher_.Fetch();
  ASSERT_NE(settings_fetcher_.get(), nullptr);
  EXPECT_NE(settings_fetcher_->kayeton()->video_type(), KayetonVideoType::RAW);
  EXPECT_NEAR(settings_fetcher_->kayeton()->analog_gain(), gain, 1e-3);
  EXPECT_EQ(settings_fetcher_->kayeton()->white_balance()->green(), 64);
}

// A camera without raw images can't be tuned, and says so.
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
