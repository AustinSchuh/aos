#include "frc/vision/detection/camera_own_calibration.h"

#include "gtest/gtest.h"

#include "aos/json_to_flatbuffer.h"

namespace frc::vision::testing {
namespace {

// Tests that the intrinsics, distortion and ID are the camera's, and that the
// mount is the robot's.
TEST(CameraOwnCalibrationTest, TakesTheCamerasPartsAndTheRobotsMount) {
  const aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> robots =
      aos::JsonToFlatbuffer<calibration::CameraCalibration>(R"({
    "node_name": "orin", "team_number": 1868, "camera_number": 0,
    "intrinsics": [951, 0, 777, 0, 951, 676, 0, 0, 1],
    "dist_coeffs": [-1.0, 5.7, 0.001, 0.0, -32.4, -1.2, 5.7, -31.1,
                    0, 0, 0, 0, 0, 0],
    "fixed_extrinsics": {"data": [0, 0.34, 0.94, -0.02, -1, 0, 0, 0,
                                  0, -0.94, 0.34, 0.73, 0, 0, 0, 1]},
    "camera_id": "26-15", "calibration_timestamp": 1734457016480,
    "reprojection_error": 0.37
  })");
  const aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> own =
      aos::JsonToFlatbuffer<calibration::CameraCalibration>(R"({
    "intrinsics": [1108.9, 0, 967.0, 0, 1107.5, 560.3, 0, 0, 1],
    "dist_coeffs": [-0.124, 0.040, -0.023, 0.005],
    "distortion_model": "KANNALA_BRANDT",
    "camera_id": "26-00", "calibration_timestamp": 1796644633429067368,
    "reprojection_error": 0.227,
    "board": {"squares_x": 14, "squares_y": 9, "square_length": 0.04,
              "marker_length": 0.03, "dictionary": "DICT_5X5_100"}
  })");
  const auto merged = WithCamerasOwn(robots.message(), own.message());
  const calibration::CameraCalibration &m = merged.message();
  ASSERT_EQ(m.intrinsics()->size(), 9u);
  EXPECT_FLOAT_EQ(m.intrinsics()->Get(0), 1108.9f);
  EXPECT_FLOAT_EQ(m.intrinsics()->Get(5), 560.3f);
  // The coefficients are replaced, not appended to.
  ASSERT_EQ(m.dist_coeffs()->size(), 4u);
  EXPECT_FLOAT_EQ(m.dist_coeffs()->Get(0), -0.124f);
  EXPECT_EQ(m.distortion_model(), calibration::DistortionModel::KANNALA_BRANDT);
  EXPECT_EQ(m.camera_id()->string_view(), "26-00");
  EXPECT_EQ(m.calibration_timestamp(), 1796644633429067368);
  EXPECT_FLOAT_EQ(m.reprojection_error(), 0.227f);
  ASSERT_TRUE(m.has_board());
  EXPECT_EQ(m.board()->squares_x(), 14);
  // These are from the robot.
  EXPECT_EQ(m.node_name()->string_view(), "orin");
  EXPECT_EQ(m.team_number(), 1868);
  EXPECT_EQ(m.camera_number(), 0);
  ASSERT_TRUE(m.has_fixed_extrinsics());
  EXPECT_FLOAT_EQ(m.fixed_extrinsics()->data()->Get(11), 0.73f);
}

}  // namespace
}  // namespace frc::vision::testing
