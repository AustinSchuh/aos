#include "frc/vision/camera/stored_camera_info.h"

#include <cstring>
#include <optional>
#include <string>
#include <string_view>

#include "absl/strings/str_cat.h"
#include "gmock/gmock.h"
#include "gtest/gtest.h"

#include "aos/json_to_flatbuffer.h"
#include "aos/util/status.h"

namespace frc::vision::testing {
namespace {

using ::frc::vision::calibration::CameraCalibration;
using ::testing::HasSubstr;

// Returns the error message of `result`, or "" if it isn't an error.
template <typename T>
std::string ErrorMessage(const aos::Result<T> &result) {
  return aos::HasError(result) ? std::string(result.error().message()) : "";
}

// Returns a complete calibration, with the robot's parts and the camera's.
aos::FlatbufferDetachedBuffer<CameraCalibration> MakeCalibration() {
  return aos::JsonToFlatbuffer<CameraCalibration>(R"json({
    "node_name": "orin1",
    "team_number": 1868,
    "camera_number": 2,
    "fixed_extrinsics": {"data": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]},
    "camera_id": "26-01",
    "intrinsics": [1000, 0, 800, 0, 1000, 600, 0, 0, 1],
    "dist_coeffs": [0.1, -0.2, 0.01, 0.002],
    "distortion_model": "KANNALA_BRANDT",
    "calibration_timestamp": 1795766000000000000,
    "reprojection_error": 0.3,
    "board": {"squares_x": 9, "squares_y": 7, "square_length": 0.04,
              "marker_length": 0.03, "dictionary": "DICT_5X5_100"}
  })json");
}

// Tests that the camera's id, the time it was written, and the camera's parts
// of the calibration all survive encoding and decoding.
TEST(StoredCameraInfoTest, RoundTripsTheCamerasPart) {
  const aos::FlatbufferDetachedBuffer<CameraCalibration> calibration =
      MakeCalibration();
  aos::Result<aos::FlatbufferDetachedBuffer<StoredCameraInfo>> info =
      MakeStoredCameraInfo(calibration.message(), 1795766100000000000);
  ASSERT_TRUE(aos::HasValue(info)) << info.error();
  aos::Result<std::vector<uint8_t>> encoded =
      EncodeStoredCameraInfo(info->span());
  ASSERT_TRUE(aos::HasValue(encoded)) << encoded.error();
  ASSERT_EQ(
      std::string_view(reinterpret_cast<const char *>(encoded->data()), 8),
      "AOSCINFO");
  // Pad it to a whole flash block.
  encoded->resize(KayetonCamera::kUserDataBlockSize, 0xff);

  aos::Result<std::optional<aos::FlatbufferVector<StoredCameraInfo>>> decoded =
      DecodeStoredCameraInfo(*encoded);
  ASSERT_TRUE(aos::HasValue(decoded)) << decoded.error();
  ASSERT_TRUE(decoded->has_value());
  EXPECT_EQ((*decoded)->message().camera_id()->string_view(), "26-01");
  EXPECT_EQ((*decoded)->message().write_timestamp_ns(), 1795766100000000000);
  const aos::FlatbufferDetachedBuffer<CameraCalibration> expected =
      aos::JsonToFlatbuffer<CameraCalibration>(R"json({
    "intrinsics": [1000, 0, 800, 0, 1000, 600, 0, 0, 1],
    "dist_coeffs": [0.1, -0.2, 0.01, 0.002],
    "calibration_timestamp": 1795766000000000000,
    "camera_id": "26-01",
    "reprojection_error": 0.3,
    "board": {"squares_x": 9, "squares_y": 7, "square_length": 0.04,
              "marker_length": 0.03, "dictionary": "DICT_5X5_100"},
    "distortion_model": "KANNALA_BRANDT"
  })json");
  EXPECT_EQ(aos::FlatbufferToJson((*decoded)->message().calibration()),
            aos::FlatbufferToJson(&expected.message()));
}

TEST(StoredCameraInfoTest, ErasedIsNotFound) {
  const aos::Result<std::optional<aos::FlatbufferVector<StoredCameraInfo>>>
      decoded = DecodeStoredCameraInfo(
          std::vector<uint8_t>(KayetonCamera::kUserDataBlockSize, 0xff));
  ASSERT_TRUE(aos::HasValue(decoded)) << decoded.error();
  EXPECT_FALSE(decoded->has_value());
}

TEST(StoredCameraInfoTest, CorruptionIsDetected) {
  const aos::FlatbufferDetachedBuffer<CameraCalibration> calibration =
      MakeCalibration();
  std::vector<uint8_t> encoded = *EncodeStoredCameraInfo(
      MakeStoredCameraInfo(calibration.message(), 0)->span());

  std::vector<uint8_t> flipped = encoded;
  flipped.back() ^= 1;
  EXPECT_THAT(ErrorMessage(DecodeStoredCameraInfo(flipped)),
              HasSubstr("Data loss"));

  std::vector<uint8_t> bad_magic = encoded;
  bad_magic[0] = 'X';
  EXPECT_THAT(ErrorMessage(DecodeStoredCameraInfo(bad_magic)),
              HasSubstr("Data loss"));

  std::vector<uint8_t> truncated(encoded.begin(), encoded.end() - 4);
  EXPECT_THAT(ErrorMessage(DecodeStoredCameraInfo(truncated)),
              HasSubstr("Data loss"));
}

TEST(StoredCameraInfoTest, NeedsIntrinsics) {
  const aos::FlatbufferDetachedBuffer<CameraCalibration> calibration =
      aos::JsonToFlatbuffer<CameraCalibration>(R"json({
    "camera_id": "26-01"
  })json");
  EXPECT_THAT(ErrorMessage(MakeStoredCameraInfo(calibration.message(), 0)),
              HasSubstr("9 intrinsics"));
}

// The camera_id is the camera's identity, so it must be there, as YY-NN.
TEST(StoredCameraInfoTest, NeedsACameraId) {
  for (const std::string_view camera_id :
       {"", R"json("camera_id": "kayeton-26-01",)json"}) {
    const aos::FlatbufferDetachedBuffer<CameraCalibration> calibration =
        aos::JsonToFlatbuffer<CameraCalibration>(absl::StrCat(
            "{", camera_id,
            R"json("intrinsics": [1000, 0, 800, 0, 1000, 600, 0, 0, 1]})json"));
    ASSERT_FALSE(calibration.span().empty());
    EXPECT_THAT(ErrorMessage(MakeStoredCameraInfo(calibration.message(), 0)),
                HasSubstr("camera_id"))
        << camera_id;
  }
}

// An older format only stored the intrinsics, and started with "AOSINTRN".
// Tests that it isn't read as camera info.
TEST(StoredCameraInfoTest, OldIntrinsicsAreSomethingElse) {
  std::vector<uint8_t> old(KayetonCamera::kUserDataBlockSize, 0);
  std::memcpy(old.data(), "AOSINTRN", 8);
  EXPECT_THAT(ErrorMessage(DecodeStoredCameraInfo(old)),
              HasSubstr("Something other than camera info"));
}

}  // namespace
}  // namespace frc::vision::testing
