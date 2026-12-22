#include "frc/vision/setup/robot_constants.h"

#include <filesystem>

#include "gtest/gtest.h"

#include "aos/configuration.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/testing/path.h"
#include "aos/testing/tmpdir.h"
#include "aos/util/file.h"
#include "frc/vision/setup/wait_for_calibrations.h"

namespace frc::vision::testing {

aos::FlatbufferDetachedBuffer<CameraConstantsList> List() {
  return aos::JsonToFlatbuffer<CameraConstantsList>(R"json({
    "constants": [
      {"team": 1868, "robot_name": "a", "data": {
        "calibration": [
          {"node_name": "orin", "camera_number": 0, "fixed_extrinsics": {"data": [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]}},
          {"node_name": "orin", "camera_number": 1}
        ],
        "default_camera_stream_settings": {"image_width": 1600}}}
    ],
    "camera_model_settings": [
      {"model": "KAYETON_AR0234", "settings": {"image_width": 1920}},
      {"model": "UNKNOWN", "settings": {"image_width": 1280}}
    ]
  })json");
}

TEST(RobotNameTest, SavedWinsOverTheFile) {
  const aos::FlatbufferDetachedBuffer<RobotSetup> saved =
      aos::JsonToFlatbuffer<RobotSetup>(R"({"robot_name": "saved"})");
  RobotName name = ChooseRobotName(&saved.message(), "file\n");
  EXPECT_EQ(name.name, "saved");
  EXPECT_EQ(name.source, RobotNameSource::SAVED);

  name = ChooseRobotName(nullptr, "file\n");
  EXPECT_EQ(name.name, "file");
  EXPECT_EQ(name.source, RobotNameSource::ROBOTNAME_FILE);

  for (const std::optional<std::string> &file :
       {std::optional<std::string>(), std::optional<std::string>(" \n")}) {
    name = ChooseRobotName(nullptr, file);
    EXPECT_EQ(name.name, "");
    EXPECT_EQ(name.source, RobotNameSource::NONE);
  }
}

TEST(RobotSetupFileTest, RoundTrips) {
  const std::string path = aos::testing::TestTmpDir() + "/robot_setup.json";
  std::filesystem::remove(path);
  EXPECT_FALSE(ReadRobotSetup(path).has_value());

  const aos::FlatbufferDetachedBuffer<RobotSetup> setup =
      aos::JsonToFlatbuffer<RobotSetup>(
          R"({"robot_name": "a", "camera_model": "ARDUCAM_OV2311"})");
  ASSERT_TRUE(WriteRobotSetup(path, setup.message()));
  const auto read = ReadRobotSetup(path);
  ASSERT_TRUE(read.has_value());
  EXPECT_EQ(read->message().robot_name()->string_view(), "a");
  EXPECT_EQ(read->message().camera_model(), CameraModel::ARDUCAM_OV2311);

  aos::util::WriteStringToFileOrDie(path, "not JSON");
  EXPECT_FALSE(ReadRobotSetup(path).has_value());
}

TEST(CameraModelTest, DetectedWinsOnceItSaysWhatItIs) {
  const aos::FlatbufferDetachedBuffer<RobotSetup> saved =
      aos::JsonToFlatbuffer<RobotSetup>(
          R"({"camera_model": "ARDUCAM_OV2311"})");
  const RobotSetup *const setup = &saved.message();
  EXPECT_EQ(
      ChooseCameraModel({std::nullopt, CameraModel::KAYETON_AR0234}, setup),
      CameraModel::KAYETON_AR0234);
  EXPECT_EQ(ChooseCameraModel({CameraModel::ARDUCAM_GENERIC}, setup),
            CameraModel::ARDUCAM_OV2311);
  EXPECT_EQ(ChooseCameraModel({std::nullopt}, setup),
            CameraModel::ARDUCAM_OV2311);
  EXPECT_EQ(ChooseCameraModel({CameraModel::ARDUCAM_GENERIC}, nullptr),
            CameraModel::UNKNOWN);
}

TEST(CameraModelTest, NothingPluggedIn) {
  EXPECT_EQ(DetectCameras({"/dev/no_such_camera"}),
            std::vector<std::optional<CameraModel>>{std::nullopt});
}

TEST(ConstantsForRobotTest, ItsEntry) {
  const auto list = List();
  const auto constants =
      ConstantsForRobot(list.message(), 1868, "a", CameraModel::KAYETON_AR0234);
  EXPECT_EQ(constants.message().default_camera_stream_settings()->image_width(),
            1600u);
  EXPECT_EQ(constants.message().calibration()->size(), 2u);
}

// Without an entry, a robot gets the settings for its camera model, and no
// calibrations.
TEST(ConstantsForRobotTest, NoEntry) {
  const auto list = List();
  const auto width = [&](uint32_t team, std::string_view name,
                         CameraModel model) {
    const auto constants = ConstantsForRobot(list.message(), team, name, model);
    EXPECT_EQ(constants.message().calibration()->size(), 0u);
    return constants.message().default_camera_stream_settings()->image_width();
  };
  EXPECT_EQ(width(3310, "a", CameraModel::KAYETON_AR0234), 1920u);
  EXPECT_EQ(width(1868, "b", CameraModel::KAYETON_AR0234), 1920u);
  EXPECT_EQ(width(1868, "", CameraModel::UNKNOWN), 1280u);
  EXPECT_EQ(width(1868, "", CameraModel::ARDUCAM_OV2311), 1280u);
}

// The deployed constants have settings for a robot without an entry, with any
// model of camera.
TEST(ConstantsForRobotTest, DeployedDefaults) {
  const auto list = aos::JsonFileToFlatbuffer<CameraConstantsList>(
      aos::testing::ArtifactPath("frc/vision/constants.json"));
  for (const CameraModel model : EnumValuesCameraModel()) {
    const auto constants = ConstantsForRobot(list.message(), 9999, "", model);
    const CameraStreamSettings *settings =
        constants.message().default_camera_stream_settings();
    EXPECT_GT(settings->image_width(), 0u) << EnumNameCameraModel(model);
    EXPECT_GT(settings->image_height(), 0u) << EnumNameCameraModel(model);
    EXPECT_EQ(settings->has_kayeton(), model == CameraModel::KAYETON_AR0234);
  }
}

// Every robot's constants fit in the /constants channel.
TEST(ConstantsForRobotTest, DeployedFit) {
  const aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::configuration::ReadConfig(
          aos::testing::ArtifactPath("frc/vision/aos_config.json"));
  const aos::Channel *const channel = aos::configuration::GetChannel(
      config, "/constants", CameraConstants::GetFullyQualifiedName(), "",
      aos::configuration::GetNode(&config.message(), "orin"));
  ASSERT_NE(channel, nullptr);
  const auto list = aos::JsonFileToFlatbuffer<CameraConstantsList>(
      aos::testing::ArtifactPath("frc/vision/constants.json"));
  for (const TeamAndCameraConstants *robot : *list.message().constants()) {
    const std::string_view name = robot->robot_name()->string_view();
    const auto constants = ConstantsForRobot(list.message(), robot->team(),
                                             name, CameraModel::UNKNOWN);
    EXPECT_LE(constants.span().size(), static_cast<size_t>(channel->max_size()))
        << robot->team() << " " << name;
    // Nothing is lost when copying the entry.
    EXPECT_EQ(aos::FlatbufferToJson(constants),
              aos::FlatbufferToJson(robot->data()))
        << robot->team() << " " << name;
  }
}

TEST(MissingCalibrationsTest, SaysWhatIsMissing) {
  const auto list = List();
  const CameraConstants &constants =
      *list.message().constants()->Get(0)->data();
  const auto missing = [&](std::vector<int> cameras, CalibrationNeeds needs) {
    return MissingCalibrations(constants, "orin", cameras, needs).value_or("");
  };
  EXPECT_EQ(missing({0, 1}, CalibrationNeeds::kIntrinsics), "");
  EXPECT_EQ(missing({0}, CalibrationNeeds::kPosition), "");
  EXPECT_EQ(missing({0, 1, 2}, CalibrationNeeds::kPosition),
            "camera 1's fixed_extrinsics, camera 2's calibration");
  const auto none =
      ConstantsForRobot(list.message(), 1, "", CameraModel::UNKNOWN);
  EXPECT_EQ(MissingCalibrations(none.message(), "orin", {0},
                                CalibrationNeeds::kIntrinsics),
            "camera 0's calibration");
}

}  // namespace frc::vision::testing
