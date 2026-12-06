#include "frc/vision/camera/stored_intrinsics.h"

#include <optional>
#include <string>

#include "absl/strings/str_cat.h"
#include "gmock/gmock.h"
#include "gtest/gtest.h"

#include "aos/json_to_flatbuffer.h"
#include "aos/util/status.h"

namespace frc::vision::testing {
namespace {

using ::frc::vision::calibration::CameraCalibration;
using ::testing::HasSubstr;

// Returns the error message of result, or "" if it isn't an error.
template <typename T>
std::string ErrorMessage(const aos::Result<T> &result) {
  return aos::HasError(result) ? std::string(result.error().message()) : "";
}

// A whole calibration, with what belongs to the robot as well as the camera.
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

// Only the camera's own parts are stored, and they come back.
TEST(StoredIntrinsicsTest, RoundTripsTheCamerasPart) {
  const aos::FlatbufferDetachedBuffer<CameraCalibration> calibration =
      MakeCalibration();
  aos::Result<std::vector<uint8_t>> encoded =
      EncodeStoredIntrinsics(calibration.message());
  ASSERT_TRUE(aos::HasValue(encoded)) << encoded.error();
  // Pad like a flash block.
  encoded->resize(KayetonCamera::kUserDataBlockSize, 0xff);

  aos::Result<std::optional<aos::FlatbufferVector<CameraCalibration>>> decoded =
      DecodeStoredIntrinsics(*encoded);
  ASSERT_TRUE(aos::HasValue(decoded)) << decoded.error();
  ASSERT_TRUE(decoded->has_value());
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
  EXPECT_EQ(aos::FlatbufferToJson(&(*decoded)->message()),
            aos::FlatbufferToJson(&expected.message()));
}

TEST(StoredIntrinsicsTest, ErasedIsNotFound) {
  const aos::Result<std::optional<aos::FlatbufferVector<CameraCalibration>>>
      decoded = DecodeStoredIntrinsics(
          std::vector<uint8_t>(KayetonCamera::kUserDataBlockSize, 0xff));
  ASSERT_TRUE(aos::HasValue(decoded)) << decoded.error();
  EXPECT_FALSE(decoded->has_value());
}

TEST(StoredIntrinsicsTest, CorruptionIsDetected) {
  const aos::FlatbufferDetachedBuffer<CameraCalibration> calibration =
      MakeCalibration();
  std::vector<uint8_t> encoded = *EncodeStoredIntrinsics(calibration.message());

  std::vector<uint8_t> flipped = encoded;
  flipped.back() ^= 1;
  EXPECT_THAT(ErrorMessage(DecodeStoredIntrinsics(flipped)),
              HasSubstr("Data loss"));

  std::vector<uint8_t> bad_magic = encoded;
  bad_magic[0] = 'X';
  EXPECT_THAT(ErrorMessage(DecodeStoredIntrinsics(bad_magic)),
              HasSubstr("Data loss"));

  std::vector<uint8_t> truncated(encoded.begin(), encoded.end() - 4);
  EXPECT_THAT(ErrorMessage(DecodeStoredIntrinsics(truncated)),
              HasSubstr("Data loss"));
}

TEST(StoredIntrinsicsTest, NeedsIntrinsics) {
  const aos::FlatbufferDetachedBuffer<CameraCalibration> calibration =
      aos::JsonToFlatbuffer<CameraCalibration>(R"json({
    "camera_id": "26-01"
  })json");
  EXPECT_THAT(ErrorMessage(EncodeStoredIntrinsics(calibration.message())),
              HasSubstr("9 intrinsics"));
}

// The camera_id is the camera's identity, so it must be there, as YY-NN.
TEST(StoredIntrinsicsTest, NeedsACameraId) {
  for (const std::string_view camera_id :
       {"", R"json("camera_id": "kayeton-26-01",)json"}) {
    const aos::FlatbufferDetachedBuffer<CameraCalibration> calibration =
        aos::JsonToFlatbuffer<CameraCalibration>(absl::StrCat(
            "{", camera_id,
            R"json("intrinsics": [1000, 0, 800, 0, 1000, 600, 0, 0, 1]})json"));
    ASSERT_FALSE(calibration.span().empty());
    EXPECT_THAT(ErrorMessage(EncodeStoredIntrinsics(calibration.message())),
                HasSubstr("camera_id"))
        << camera_id;
  }
}

}  // namespace
}  // namespace frc::vision::testing
