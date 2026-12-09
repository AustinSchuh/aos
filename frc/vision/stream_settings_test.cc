#include "frc/vision/stream_settings.h"

#include "gtest/gtest.h"

#include "aos/json_to_flatbuffer.h"

namespace frc::vision::testing {
namespace {

template <typename T>
std::string ToJson(const T &buffer) {
  return aos::FlatbufferToJson(&buffer.message());
}

std::string Merged(std::string_view defaults, std::string_view over) {
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> d =
      aos::JsonToFlatbuffer<CameraStreamSettings>(defaults);
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> o =
      aos::JsonToFlatbuffer<CameraStreamSettings>(over);
  return ToJson(MergeStreamSettings(&d.message(), &o.message()));
}

std::string Json(std::string_view json) {
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> buffer =
      aos::JsonToFlatbuffer<CameraStreamSettings>(json);
  return ToJson(buffer);
}

// The fields which the camera sets replace the robot's, and the others are
// kept.
TEST(MergeStreamSettingsTest, CameraOverRobot) {
  EXPECT_EQ(
      Merged(
          R"json({"image_width": 1600, "image_height": 1200, "exposure_100us": 15,
                     "frame_period": {"numerator": 1, "denominator": 60},
                     "kayeton": {"shutter_us": 1500, "analog_gain": 4.0,
                                 "white_balance": {"red": 64, "green": 64, "blue": 64},
                                 "srgb_white_level": 900, "jpeg_quality": 95}})json",
          R"json({"kayeton": {"white_balance": {"red": 72, "green": 64, "blue": 166},
                                 "srgb_white_level": 1190, "noise_filter": "OFF"}})json"),
      Json(R"json({"image_width": 1600, "image_height": 1200,
                   "frame_period": {"numerator": 1, "denominator": 60}, "exposure_100us": 15,
                   "kayeton": {"white_balance": {"red": 72, "green": 64, "blue": 166},
                               "srgb_white_level": 1190, "jpeg_quality": 95,
                               "noise_filter": "OFF", "shutter_us": 1500,
                               "analog_gain": 4.0}})json"));
}

// Vectors are replaced, not appended to.
TEST(MergeStreamSettingsTest, VectorsReplace) {
  EXPECT_EQ(
      Merged(
          R"json({"kayeton": {"color_matrix": [1, 0, 0, 0, 1, 0, 0, 0, 1]}})json",
          R"json({"kayeton": {"color_matrix": [2, -1, 0, 0, 1, 0, 0, -1, 2]}})json"),
      Json(
          R"json({"kayeton": {"color_matrix": [2, -1, 0, 0, 1, 0, 0, -1, 2]}})json"));
}

// A camera's tone curve replaces the robot's, even if they are set in different
// ways.
TEST(MergeStreamSettingsTest, ToneCurveReplacesWhole) {
  EXPECT_EQ(Merged(R"json({"kayeton": {"linear_tone_gain": 0.5}})json",
                   R"json({"kayeton": {"srgb_white_level": 1190}})json"),
            Json(R"json({"kayeton": {"srgb_white_level": 1190}})json"));
  EXPECT_EQ(
      Merged(R"json({"kayeton": {"srgb_white_level": 900}})json",
             R"json({"kayeton": {"noise_filter": "OFF"}})json"),
      Json(
          R"json({"kayeton": {"srgb_white_level": 900, "noise_filter": "OFF"}})json"));
}

// A field set to 0 stays set.  An exposure of 0 means auto, not "use the
// robot's".
TEST(MergeStreamSettingsTest, ZeroStaysSet) {
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> d =
      aos::JsonToFlatbuffer<CameraStreamSettings>(
          R"json({"exposure_100us": 15})json");
  flatbuffers::FlatBufferBuilder fbb;
  fbb.ForceDefaults(true);
  CameraStreamSettings::Builder builder(fbb);
  builder.add_exposure_100us(0);
  fbb.Finish(builder.Finish());
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> o(fbb.Release());
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> merged =
      MergeStreamSettings(&d.message(), &o.message());
  EXPECT_TRUE(merged.message().has_exposure_100us());
  EXPECT_EQ(merged.message().exposure_100us(), 0u);
  EXPECT_FALSE(merged.message().has_gain());
}

TEST(MergeStreamSettingsTest, EitherMayBeMissing) {
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> d =
      aos::JsonToFlatbuffer<CameraStreamSettings>(R"json({"gain": 2})json");
  EXPECT_EQ(ToJson(MergeStreamSettings(&d.message(), nullptr)),
            Json(R"json({"gain": 2})json"));
  EXPECT_EQ(ToJson(MergeStreamSettings(nullptr, &d.message())),
            Json(R"json({"gain": 2})json"));
  EXPECT_EQ(ToJson(MergeStreamSettings(nullptr, nullptr)), Json("{}"));
}

// MergeStreamSettings handles each field by name.  If this fails, a field was
// added.  Add it to MergeStreamSettings, and update these counts.
TEST(MergeStreamSettingsTest, KnowsEveryField) {
  EXPECT_EQ(CameraStreamSettings::MiniReflectTypeTable()->num_elems, 11u);
  EXPECT_EQ(KayetonIspSettings::MiniReflectTypeTable()->num_elems, 15u);
  EXPECT_EQ(TimePerFrame::MiniReflectTypeTable()->num_elems, 2u);
}

TEST(StreamSettingsForTest, PicksTheCamera) {
  const aos::FlatbufferDetachedBuffer<CameraConstants> constants =
      aos::JsonToFlatbuffer<CameraConstants>(R"json({
    "default_camera_stream_settings": {"image_width": 1600, "kayeton": {"analog_gain": 4.0}},
    "camera_stream_settings": [
      {"camera_number": 0, "settings": {"kayeton": {"srgb_white_level": 1190}}},
      {"camera_number": 2, "settings": {"kayeton": {"srgb_white_level": 800}}}
    ]
  })json");
  EXPECT_EQ(ToJson(StreamSettingsFor(constants.message(), 2)),
            Json(R"json({"image_width": 1600,
                         "kayeton": {"srgb_white_level": 800, "analog_gain": 4.0}})json"));
  EXPECT_EQ(
      ToJson(StreamSettingsFor(constants.message(), 1)),
      Json(
          R"json({"image_width": 1600, "kayeton": {"analog_gain": 4.0}})json"));
}

TEST(CameraNumberOfChannelTest, Parses) {
  EXPECT_EQ(CameraNumberOfChannel("/camera0"), 0);
  EXPECT_EQ(CameraNumberOfChannel("/camera12/gray"), 12);
  EXPECT_EQ(CameraNumberOfChannel("/camera"), std::nullopt);
  EXPECT_EQ(CameraNumberOfChannel("/cameras"), std::nullopt);
  EXPECT_EQ(CameraNumberOfChannel("/camera1x"), std::nullopt);
  EXPECT_EQ(CameraNumberOfChannel("/frc"), std::nullopt);
}

}  // namespace
}  // namespace frc::vision::testing
