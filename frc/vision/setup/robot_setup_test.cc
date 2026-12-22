#include <filesystem>
#include <map>
#include <memory>

#include "absl/strings/str_cat.h"
#include "gtest/gtest.h"

#include "aos/events/simulated_event_loop.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/testing/path.h"
#include "aos/testing/tmpdir.h"
#include "aos/util/file.h"
#include "frc/vision/setup/robot_setup_lib.h"

namespace frc::vision::testing {

using aos::starter::Command;
using aos::starter::State;

class RobotSetupTest : public ::testing::Test {
 protected:
  RobotSetupTest()
      : config_(aos::configuration::ReadConfig(aos::testing::ArtifactPath(
            "frc/vision/setup/robot_setup_test_config.json"))),
        factory_(&config_.message()),
        setup_file_(aos::testing::TestTmpDir() + "/robot_setup.json"),
        test_loop_(factory_.MakeEventLoop("test")),
        setup_sender_(test_loop_->MakeSender<RobotSetup>("/robot_setup")),
        starter_sender_(test_loop_->MakeSender<aos::starter::Status>("/aos")),
        constants_sender_(
            test_loop_->MakeSender<CameraConstants>("/constants")),
        status_(test_loop_->MakeFetcher<RobotSetupStatus>("/robot_setup")) {
    std::filesystem::remove(setup_file_);
    // Acts like starterd.  It ignores STOP if stops_ is false, and
    // vision_constants_sender doesn't send anything if sends_constants_ is
    // false.
    test_loop_->MakeWatcher(
        "/aos", [this](const aos::starter::StarterRpc &rpc) {
          const std::string name = rpc.name()->str();
          commands_.push_back(absl::StrCat(
              aos::starter::EnumNameCommand(rpc.command()), " ", name));
          if (name == "vision_constants_sender") {
            if (sends_constants_) SendConstants();
          } else if (rpc.command() == Command::STOP) {
            if (stops_) apps_[name] = State::STOPPED;
          } else {
            apps_[name] = State::RUNNING;
          }
          SendStarterStatus();
        });
    test_loop_->OnRun([this]() { SendStarterStatus(); });
  }

  void SendStarterStatus() {
    auto builder = starter_sender_.MakeBuilder();
    std::vector<flatbuffers::Offset<aos::starter::ApplicationStatus>> statuses;
    for (const auto &[name, state] : apps_) {
      const auto name_offset = builder.fbb()->CreateString(name);
      aos::starter::ApplicationStatus::Builder status(*builder.fbb());
      status.add_name(name_offset);
      status.add_state(state);
      statuses.push_back(status.Finish());
    }
    const auto offset = builder.fbb()->CreateVector(statuses);
    aos::starter::Status::Builder status(*builder.fbb());
    status.add_statuses(offset);
    builder.CheckOk(builder.Send(status.Finish()));
  }

  void SendConstants() {
    auto builder = constants_sender_.MakeBuilder();
    builder.CheckOk(
        builder.Send(builder.MakeBuilder<CameraConstants>().Finish()));
  }

  void Start(std::optional<std::string> robotname = std::nullopt) {
    server_loop_ = factory_.MakeEventLoop("robot_setup");
    server_ = std::make_unique<RobotSetupServer>(
        server_loop_.get(),
        aos::FlatbufferDetachedBuffer<CameraConstantsList>(
            aos::JsonToFlatbuffer<CameraConstantsList>(R"json({"constants": [
              {"team": 1868, "robot_name": "a", "data": {"calibration": [
                {"node_name": "", "camera_number": 0}]}}]})json")),
        RobotSetupServer::Options{
            .setup_file = setup_file_,
            .robotname = robotname,
            .team = 1868,
            .detect_cameras = [this]() { return cameras_; },
            .constants_users = {"camera_reader0", "camera_reader1",
                                "localizer_main"}});
  }

  void Set(std::string_view json) {
    setup_sender_.CheckOk(
        setup_sender_.Send(aos::FlatbufferDetachedBuffer<RobotSetup>(
            aos::JsonToFlatbuffer<RobotSetup>(json))));
  }

  const RobotSetupStatus &Status() {
    status_.Fetch();
    return *status_;
  }

  aos::FlatbufferDetachedBuffer<aos::Configuration> config_;
  aos::SimulatedEventLoopFactory factory_;
  const std::string setup_file_;
  std::unique_ptr<aos::EventLoop> test_loop_;
  aos::Sender<RobotSetup> setup_sender_;
  aos::Sender<aos::starter::Status> starter_sender_;
  aos::Sender<CameraConstants> constants_sender_;
  aos::Fetcher<RobotSetupStatus> status_;
  std::unique_ptr<aos::EventLoop> server_loop_;
  std::unique_ptr<RobotSetupServer> server_;

  std::vector<std::optional<CameraModel>> cameras_ = {
      CameraModel::KAYETON_AR0234, std::nullopt};
  std::map<std::string, State> apps_ = {{"camera_reader0", State::RUNNING},
                                        {"camera_reader1", State::STOPPED},
                                        {"localizer_main", State::WAITING}};
  bool stops_ = true;
  bool sends_constants_ = true;
  std::vector<std::string> commands_;
};

TEST_F(RobotSetupTest, SaysWhatTheRobotIs) {
  Start("a\n");
  factory_.RunFor(std::chrono::seconds(2));
  const RobotSetupStatus &status = Status();
  EXPECT_EQ(status.team(), 1868u);
  EXPECT_EQ(status.robot_name()->string_view(), "a");
  EXPECT_EQ(status.name_source(), RobotNameSource::ROBOTNAME_FILE);
  EXPECT_TRUE(status.committed());
  EXPECT_EQ(status.camera_model(), CameraModel::KAYETON_AR0234);
  ASSERT_EQ(status.cameras()->size(), 2u);
  EXPECT_TRUE(status.cameras()->Get(0)->connected());
  EXPECT_TRUE(status.cameras()->Get(0)->has_calibration());
  EXPECT_FALSE(status.cameras()->Get(0)->has_position());
  EXPECT_FALSE(status.cameras()->Get(1)->connected());
  EXPECT_FALSE(status.cameras()->Get(1)->has_calibration());
  EXPECT_FALSE(status.restarting());
  EXPECT_TRUE(commands_.empty());
}

// A new setup is saved, and the programs which were running are restarted in
// order.
TEST_F(RobotSetupTest, SavesAndRestarts) {
  Start();
  factory_.RunFor(std::chrono::seconds(2));
  EXPECT_EQ(Status().name_source(), RobotNameSource::NONE);
  EXPECT_FALSE(Status().committed());

  Set(R"({"robot_name": "new", "camera_model": "ARDUCAM_OV2311"})");
  factory_.RunFor(std::chrono::seconds(2));
  EXPECT_EQ(commands_, (std::vector<std::string>{
                           "STOP camera_reader0", "STOP localizer_main",
                           "RESTART vision_constants_sender",
                           "START camera_reader0", "START localizer_main"}));
  EXPECT_EQ(Status().robot_name()->string_view(), "new");
  EXPECT_EQ(Status().name_source(), RobotNameSource::SAVED);
  EXPECT_FALSE(Status().committed());
  EXPECT_FALSE(Status().restarting());
  EXPECT_EQ(Status().error()->string_view(), "");
  const auto saved = ReadRobotSetup(setup_file_);
  ASSERT_TRUE(saved.has_value());
  EXPECT_EQ(saved->message().robot_name()->string_view(), "new");
  EXPECT_EQ(saved->message().camera_model(), CameraModel::ARDUCAM_OV2311);
}

// With two setups in a row, the second has to wait to send the constants.
TEST_F(RobotSetupTest, SetTwiceQuickly) {
  Start();
  factory_.RunFor(std::chrono::seconds(2));
  Set(R"({"robot_name": "new"})");
  factory_.RunFor(std::chrono::milliseconds(400));
  EXPECT_FALSE(Status().restarting());
  Set(R"({"robot_name": "a"})");
  // The channel can hold another message after its storage duration, which is 5
  // s here.
  factory_.RunFor(std::chrono::seconds(4));
  EXPECT_TRUE(Status().restarting());
  factory_.RunFor(std::chrono::seconds(3));
  EXPECT_FALSE(Status().restarting());
  EXPECT_EQ(Status().error()->string_view(), "");
  EXPECT_EQ(Status().robot_name()->string_view(), "a");
  EXPECT_EQ(commands_.size(), 10u);
}

// The saved name is used after a restart, instead of the one in the robotname
// file.
TEST_F(RobotSetupTest, KeepsWhatWasSaved) {
  aos::util::WriteStringToFileOrDie(setup_file_, R"({"robot_name": "a"})");
  Start("other");
  factory_.RunFor(std::chrono::seconds(2));
  EXPECT_EQ(Status().robot_name()->string_view(), "a");
  EXPECT_EQ(Status().name_source(), RobotNameSource::SAVED);
  EXPECT_TRUE(Status().committed());
}

TEST_F(RobotSetupTest, RefusesABadName) {
  Start("a");
  factory_.RunFor(std::chrono::seconds(1));
  for (const std::string_view json :
       {R"({})", R"({"robot_name": ""})", R"({"robot_name": "../a"})",
        R"({"robot_name": "a b"})"}) {
    Set(json);
    factory_.RunFor(std::chrono::seconds(1));
    EXPECT_NE(Status().error()->string_view(), "") << json;
    EXPECT_FALSE(Status().restarting());
  }
  EXPECT_FALSE(std::filesystem::exists(setup_file_));
  EXPECT_TRUE(commands_.empty());
}

// Programs which were stopped are started again, even if they don't stop in
// time and the constants are never sent.
TEST_F(RobotSetupTest, StartsAgainWithoutConstants) {
  stops_ = false;
  sends_constants_ = false;
  Start();
  factory_.RunFor(std::chrono::seconds(1));
  Set(R"({"robot_name": "a"})");
  factory_.RunFor(std::chrono::seconds(5));
  EXPECT_TRUE(Status().restarting());
  // A setup which is sent during a restart is ignored.
  Set(R"({"robot_name": "b"})");
  factory_.RunFor(std::chrono::seconds(30));
  EXPECT_FALSE(Status().restarting());
  EXPECT_EQ(Status().robot_name()->string_view(), "a");
  EXPECT_NE(Status().error()->string_view(), "");
  ASSERT_EQ(commands_.size(), 5u);
  EXPECT_EQ(commands_[3], "START camera_reader0");
  EXPECT_EQ(commands_[4], "START localizer_main");
}

}  // namespace frc::vision::testing
