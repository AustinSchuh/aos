#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <vector>

#include "absl/strings/str_cat.h"
#include "gtest/gtest.h"
#include "nlohmann/json.hpp"

#include "aos/configuration.h"
#include "aos/events/simulated_event_loop.h"
#include "aos/testing/tmpdir.h"
#include "frc/vision/camera/image_logger_lib.h"

namespace frc::vision::testing {

namespace fs = std::filesystem;
using std::chrono::seconds;

class ImageLoggerTest : public ::testing::Test {
 protected:
  ImageLoggerTest()
      : config_(aos::configuration::ReadConfig("frc/vision/aos_config.json")),
        factory_(&config_.message()),
        node_(aos::configuration::GetNode(&config_.message(), "orin")),
        dir_(fs::path(aos::testing::TestTmpDir()) / "image_logs"),
        sender_loop_(factory_.MakeEventLoop("driver_station", node_)),
        joystick_sender_(sender_loop_->MakeSender<frc::JoystickState>("/frc")),
        filesystem_sender_(
            sender_loop_->MakeSender<aos::util::FilesystemStatus>("/aos")),
        logger_loop_(factory_.MakeEventLoop("image_logger", node_)) {
    fs::remove_all(dir_);
    fs::create_directories(dir_);
    sender_loop_->AddPhasedLoop([this](int) { SendJoystickState(); },
                                std::chrono::milliseconds(20));
    logger_ = std::make_unique<ImageLogger>(
        logger_loop_.get(),
        ImageLogger::Options{
            .rotate_every = 5.0,
            .disabled_time = 10.0,
            .next_log_name = [this]() -> std::optional<std::string> {
              if (!disk_) return std::nullopt;
              return absl::StrCat(dir_.string(), "/image_log-00", ++count_,
                                  "_x");
            },
            .on_rename = [this](const std::string &name) { link_ = name; }});
  }

  void SendJoystickState() {
    auto builder = joystick_sender_.MakeBuilder();
    const auto event_name = builder.fbb()->CreateString("test");
    frc::JoystickState::Builder state(*builder.fbb());
    state.add_enabled(enabled_);
    state.add_match_type(match_ > 0 ? frc::MatchType::kQualification
                                    : frc::MatchType::kNone);
    state.add_match_number(match_);
    state.add_replay_number(match_ > 0 ? 1 : 0);
    if (match_ > 0) state.add_alliance(frc::Alliance::kRed);
    if (match_ > 0) state.add_event_name(event_name);
    builder.CheckOk(builder.Send(state.Finish()));
  }

  void SendFreeSpace(uint64_t gib) {
    auto builder = filesystem_sender_.MakeBuilder();
    const auto path = builder.fbb()->CreateString("/");
    aos::util::Filesystem::Builder filesystem(*builder.fbb());
    filesystem.add_path(path);
    filesystem.add_free_space(gib << 30);
    const auto list = builder.fbb()->CreateVector(
        std::vector<flatbuffers::Offset<aos::util::Filesystem>>{
            filesystem.Finish()});
    aos::util::FilesystemStatus::Builder status(*builder.fbb());
    status.add_filesystems(list);
    builder.CheckOk(builder.Send(status.Finish()));
  }

  // The names in `folder` of the logs.
  std::set<std::string> List(std::string_view folder) {
    std::set<std::string> names;
    if (fs::exists(dir_ / folder)) {
      for (const auto &entry : fs::directory_iterator(dir_ / folder)) {
        names.insert(entry.path().filename().string());
      }
    }
    return names;
  }

  aos::FlatbufferDetachedBuffer<aos::Configuration> config_;
  aos::SimulatedEventLoopFactory factory_;
  const aos::Node *node_;
  const fs::path dir_;
  std::unique_ptr<aos::EventLoop> sender_loop_;
  aos::Sender<frc::JoystickState> joystick_sender_;
  aos::Sender<aos::util::FilesystemStatus> filesystem_sender_;
  std::unique_ptr<aos::EventLoop> logger_loop_;
  std::unique_ptr<ImageLogger> logger_;

  bool enabled_ = false;
  int match_ = 0;
  bool disk_ = true;
  int count_ = 0;
  std::string link_;
};

using Names = std::set<std::string>;

// One log covers auto, the gap and teleop, and closes a while after.
TEST_F(ImageLoggerTest, LogsWhileEnabledAndAWhileAfter) {
  factory_.RunFor(seconds(5));
  EXPECT_FALSE(logger_->logging());
  EXPECT_EQ(List("expected"), Names{});

  enabled_ = true;
  factory_.RunFor(seconds(15));
  EXPECT_TRUE(logger_->logging());
  EXPECT_EQ(List("expected"), Names{"image_log-001_x.json"});
  EXPECT_EQ(List("finished"), Names{});

  enabled_ = false;
  factory_.RunFor(seconds(3));
  enabled_ = true;
  factory_.RunFor(seconds(20));
  enabled_ = false;
  factory_.RunFor(seconds(9));
  EXPECT_TRUE(logger_->logging());
  factory_.RunFor(seconds(2));
  EXPECT_FALSE(logger_->logging());
  EXPECT_EQ(List("expected"), Names{"image_log-001_x.json"});
  EXPECT_EQ(List("finished"), Names{"image_log-001_x.json"});

  // The next run is another log.
  enabled_ = true;
  factory_.RunFor(seconds(1));
  EXPECT_EQ(List("expected"),
            (Names{"image_log-001_x.json", "image_log-002_x.json"}));
}

// The log, its entries and the link follow the match's name.
TEST_F(ImageLoggerTest, NamesTheLogForItsMatch) {
  match_ = 12;
  enabled_ = true;
  factory_.RunFor(seconds(12));
  const std::string name = "image_log-001_x-test-q12";
  EXPECT_TRUE(fs::is_directory(dir_ / name));
  EXPECT_FALSE(fs::exists(dir_ / "image_log-001_x"));
  EXPECT_EQ(link_, name);
  EXPECT_EQ(List("expected"), Names{name + ".json"});

  // Starter stops it partway.
  logger_.reset();
  EXPECT_EQ(List("finished"), Names{name + ".json"});

  // It says what it has: 12 s of JoystickState 50 times a second, and nothing
  // for channels nothing was sent on.
  std::ifstream file(dir_ / "finished" / (name + ".json"));
  const nlohmann::json finished = nlohmann::json::parse(file);
  EXPECT_NEAR(finished["seconds"].get<double>(), 12.0, 0.1);
  EXPECT_EQ(finished["alliance"], "red");
  uint64_t joystick_states = 0;
  for (const nlohmann::json &channel : finished["channels"]) {
    EXPECT_NE(channel["type"], "frc.vision.CameraImage");
    if (channel["type"] == "frc.JoystickState") {
      joystick_states = channel["count"].get<uint64_t>();
    }
  }
  EXPECT_NEAR(joystick_states, 600, 5);
}

TEST_F(ImageLoggerTest, NeedsSpaceAndSomewhereToLog) {
  SendFreeSpace(50);
  enabled_ = true;
  factory_.RunFor(seconds(5));
  EXPECT_FALSE(logger_->logging());
  // robot_server is what says this log is missing.
  EXPECT_EQ(List("expected"), Names{});

  disk_ = false;
  SendFreeSpace(51);
  factory_.RunFor(seconds(1));
  EXPECT_FALSE(logger_->logging());
  disk_ = true;
  factory_.RunFor(seconds(1));
  EXPECT_TRUE(logger_->logging());

  // Running out closes the log properly.
  SendFreeSpace(50);
  factory_.RunFor(seconds(1));
  EXPECT_FALSE(logger_->logging());
  EXPECT_EQ(List("finished"), Names{"image_log-001_x.json"});
}

}  // namespace frc::vision::testing
