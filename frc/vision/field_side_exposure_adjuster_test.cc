#include <fstream>
#include <sstream>

#include "gtest/gtest.h"

#include "aos/events/simulated_event_loop.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/testing/path.h"
#include "aos/testing/tmpdir.h"
#include "frc/vision/field_side_exposure_adjuster_lib.h"

namespace frc::vision::testing {
namespace {

class ExposureAdjusterTest : public ::testing::Test {
 protected:
  ExposureAdjusterTest()
      : config_(aos::configuration::ReadConfig(aos::testing::ArtifactPath(
            "frc/vision/field_side_exposure_adjuster_test_config.json"))),
        factory_(&config_.message()),
        settings_file_(aos::testing::TestTmpDir() + "/camera_settings.json"),
        www_file_(aos::testing::TestTmpDir() + "/www/camera_settings.json"),
        test_loop_(factory_.MakeEventLoop("test")),
        page_sender_(
            test_loop_->MakeSender<CameraStreamSettings>("/camera_settings")),
        joystick_sender_(test_loop_->MakeSender<JoystickState>("/frc")),
        camera0_(test_loop_->MakeFetcher<CameraStreamSettings>("/camera0")),
        camera1_(test_loop_->MakeFetcher<CameraStreamSettings>("/camera1")) {
    std::filesystem::remove(settings_file_);
    std::filesystem::remove(www_file_);
  }

  // Sends constants with 1600x1304 images, an exposure of 6 ms and a gain of 1.
  void SendConstants() {
    auto sender = test_loop_->MakeSender<CameraConstants>("/constants");
    auto builder = sender.MakeBuilder();
    CameraStreamSettings::Builder settings(*builder.fbb());
    settings.add_image_width(1600);
    settings.add_image_height(1304);
    settings.add_exposure_100us(60);
    settings.add_gain(1);
    const auto offset = settings.Finish();
    CameraConstants::Builder constants(*builder.fbb());
    constants.add_default_camera_stream_settings(offset);
    builder.CheckOk(builder.Send(constants.Finish()));
  }

  std::string WwwFile() {
    std::ifstream file(www_file_);
    std::stringstream contents;
    contents << file.rdbuf();
    return contents.str();
  }

  // Creates a new adjuster, like restarting the program does.
  void Start() {
    adjuster_.reset();
    adjuster_loop_ = factory_.MakeEventLoop("field_side_exposure_adjuster");
    adjuster_ = std::make_unique<ExposureAdjuster>(
        adjuster_loop_.get(),
        ExposureAdjuster::Options{.settings_file = settings_file_,
                                  .red_exposure = 30,
                                  .blue_exposure = 40,
                                  .www_file = www_file_});
  }

  void SetFromPage(std::optional<uint32_t> exposure,
                   std::optional<uint32_t> gain) {
    auto builder = page_sender_.MakeBuilder();
    builder.fbb()->ForceDefaults(true);
    CameraStreamSettings::Builder settings =
        builder.MakeBuilder<CameraStreamSettings>();
    if (exposure) settings.add_exposure_100us(*exposure);
    if (gain) settings.add_gain(*gain);
    builder.CheckOk(builder.Send(settings.Finish()));
  }

  void SetAlliance(Alliance alliance) {
    auto builder = joystick_sender_.MakeBuilder();
    JoystickState::Builder state = builder.MakeBuilder<JoystickState>();
    state.add_alliance(alliance);
    builder.CheckOk(builder.Send(state.Finish()));
  }

  void RunFor(std::chrono::milliseconds duration) { factory_.RunFor(duration); }

  aos::FlatbufferDetachedBuffer<aos::Configuration> config_;
  aos::SimulatedEventLoopFactory factory_;
  const std::string settings_file_;
  const std::string www_file_;
  std::unique_ptr<aos::EventLoop> test_loop_;
  aos::Sender<CameraStreamSettings> page_sender_;
  aos::Sender<JoystickState> joystick_sender_;
  aos::Fetcher<CameraStreamSettings> camera0_;
  aos::Fetcher<CameraStreamSettings> camera1_;
  std::unique_ptr<aos::EventLoop> adjuster_loop_;
  std::unique_ptr<ExposureAdjuster> adjuster_;
};

// With nothing saved, no alliance and no constants, nothing is sent, so the
// cameras keep the settings they have.
TEST_F(ExposureAdjusterTest, SendsNothingUntilTold) {
  Start();
  RunFor(std::chrono::milliseconds(2500));
  EXPECT_FALSE(camera0_.Fetch());
  EXPECT_FALSE(std::filesystem::exists(www_file_));
}

// With nothing saved and no alliance, the cameras get the constants' settings.
TEST_F(ExposureAdjusterTest, SendsTheConstants) {
  SendConstants();
  Start();
  RunFor(std::chrono::milliseconds(1500));
  ASSERT_TRUE(camera0_.Fetch());
  EXPECT_EQ(camera0_->image_width(), 1600u);
  EXPECT_EQ(camera0_->exposure_100us(), 60u);
  EXPECT_EQ(camera0_->gain(), 1u);
  // Nothing is saved, so there's nothing to check in.
  EXPECT_FALSE(std::filesystem::exists(www_file_));
}

// Until an exposure is saved, the alliance's is used.
TEST_F(ExposureAdjusterTest, AllianceExposure) {
  Start();
  SetAlliance(Alliance::kRed);
  RunFor(std::chrono::milliseconds(1500));
  ASSERT_TRUE(camera0_.Fetch());
  EXPECT_EQ(camera0_->exposure_100us(), 30u);
  EXPECT_FALSE(camera0_->has_gain());
}

// The page's exposure and gain are sent to every camera at once, and saved.
// After a restart, they are still used, instead of the alliance's.
TEST_F(ExposureAdjusterTest, SavesWhatThePageSets) {
  Start();
  RunFor(std::chrono::milliseconds(100));
  SetFromPage(55, 3);
  RunFor(std::chrono::milliseconds(10));
  for (auto *camera : {&camera0_, &camera1_}) {
    ASSERT_TRUE(camera->Fetch());
    EXPECT_EQ((*camera)->exposure_100us(), 55u);
    EXPECT_EQ((*camera)->gain(), 3u);
  }
  ASSERT_TRUE(std::filesystem::exists(settings_file_));

  // Setting only the gain keeps the exposure.
  SetFromPage(std::nullopt, 7);
  RunFor(std::chrono::milliseconds(10));
  ASSERT_TRUE(camera1_.Fetch());
  EXPECT_EQ(camera1_->exposure_100us(), 55u);
  EXPECT_EQ(camera1_->gain(), 7u);

  Start();
  EXPECT_EQ(adjuster_->exposure_100us(), 55u);
  EXPECT_EQ(adjuster_->gain(), 7u);
  SetAlliance(Alliance::kBlue);
  RunFor(std::chrono::milliseconds(1500));
  ASSERT_TRUE(camera0_.Fetch());
  EXPECT_EQ(camera0_->exposure_100us(), 55u);
}

// An exposure of 0 is auto.  It's sent and saved as a 0, not left out.
TEST_F(ExposureAdjusterTest, SavesAuto) {
  Start();
  RunFor(std::chrono::milliseconds(100));
  SetFromPage(0, std::nullopt);
  RunFor(std::chrono::milliseconds(10));
  ASSERT_TRUE(camera0_.Fetch());
  EXPECT_TRUE(camera0_->has_exposure_100us());
  EXPECT_EQ(camera0_->exposure_100us(), 0u);
  EXPECT_FALSE(camera0_->has_gain());

  Start();
  EXPECT_EQ(adjuster_->exposure_100us(), 0u);
  EXPECT_EQ(adjuster_->gain(), std::nullopt);
}

// While an exposure is saved, the robot's settings are written to www_file to
// check in, with the saved exposure merged over the constants.  Forgetting the
// saved exposure removes the file.
TEST_F(ExposureAdjusterTest, OffersWhatsSavedAndForgetsIt) {
  SendConstants();
  Start();
  RunFor(std::chrono::milliseconds(100));
  SetFromPage(25, std::nullopt);
  RunFor(std::chrono::milliseconds(10));
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> offered =
      aos::JsonToFlatbuffer<CameraStreamSettings>(WwwFile());
  ASSERT_FALSE(offered.span().empty()) << WwwFile();
  EXPECT_EQ(offered.message().image_width(), 1600u);
  EXPECT_EQ(offered.message().image_height(), 1304u);
  EXPECT_EQ(offered.message().exposure_100us(), 25u);
  EXPECT_EQ(offered.message().gain(), 1u);
  // The cameras get all of the constants' settings, not only the exposure and
  // gain.  camera_reader replaces all of its settings with each message.
  ASSERT_TRUE(camera0_.Fetch());
  EXPECT_EQ(camera0_->image_width(), 1600u);
  EXPECT_EQ(camera0_->image_height(), 1304u);
  EXPECT_EQ(camera0_->exposure_100us(), 25u);
  EXPECT_EQ(camera0_->gain(), 1u);

  // An empty message goes back to the constants' settings.
  SetFromPage(std::nullopt, std::nullopt);
  RunFor(std::chrono::milliseconds(10));
  EXPECT_FALSE(std::filesystem::exists(settings_file_));
  EXPECT_FALSE(std::filesystem::exists(www_file_));
  EXPECT_EQ(adjuster_->exposure_100us(), std::nullopt);
  ASSERT_TRUE(camera0_.Fetch());
  EXPECT_EQ(camera0_->exposure_100us(), 60u);
}

// Each camera gets its own settings from the constants, with the exposure
// merged over them.
TEST_F(ExposureAdjusterTest, SendsEachCameraItsOwn) {
  {
    auto sender = test_loop_->MakeSender<CameraConstants>("/constants");
    auto builder = sender.MakeBuilder();
    const flatbuffers::Offset<CameraConstants> offset =
        aos::JsonToFlatbuffer<CameraConstants>(R"json({
      "default_camera_stream_settings": {"image_width": 1600, "exposure_100us": 60,
                                         "kayeton": {"analog_gain": 4.0}},
      "camera_stream_settings": [
        {"camera_number": 1, "settings": {"kayeton": {"srgb_white_level": 1190}}}
      ]
    })json",
                                               builder.fbb());
    builder.CheckOk(builder.Send(offset));
  }
  Start();
  RunFor(std::chrono::milliseconds(100));
  SetFromPage(25, std::nullopt);
  RunFor(std::chrono::milliseconds(10));
  ASSERT_TRUE(camera0_.Fetch());
  ASSERT_TRUE(camera1_.Fetch());
  EXPECT_EQ(camera0_->exposure_100us(), 25u);
  EXPECT_EQ(camera1_->exposure_100us(), 25u);
  EXPECT_FLOAT_EQ(camera0_->kayeton()->analog_gain(), 4.0f);
  EXPECT_FALSE(camera0_->kayeton()->has_srgb_white_level());
  EXPECT_FLOAT_EQ(camera1_->kayeton()->analog_gain(), 4.0f);
  EXPECT_FLOAT_EQ(camera1_->kayeton()->srgb_white_level(), 1190.0f);
}

}  // namespace
}  // namespace frc::vision::testing
