#include "frc/vision/detection/camera_own_calibration.h"

#include <utility>

namespace frc::vision {

aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> WithCamerasOwn(
    const calibration::CameraCalibration &robots,
    const calibration::CameraCalibration &own) {
  calibration::CameraCalibrationT merged;
  robots.UnPackTo(&merged);
  calibration::CameraCalibrationT camera;
  own.UnPackTo(&camera);
  // Replace each field by hand, because aos::MergeFlatBuffers would append the
  // vectors to each other.
  merged.intrinsics = std::move(camera.intrinsics);
  merged.dist_coeffs = std::move(camera.dist_coeffs);
  merged.distortion_model = camera.distortion_model;
  merged.camera_id = std::move(camera.camera_id);
  merged.calibration_timestamp = camera.calibration_timestamp;
  merged.reprojection_error = camera.reprojection_error;
  merged.board = std::move(camera.board);
  flatbuffers::FlatBufferBuilder fbb;
  fbb.Finish(calibration::CameraCalibration::Pack(fbb, &merged));
  return aos::FlatbufferDetachedBuffer<calibration::CameraCalibration>(
      fbb.Release());
}

}  // namespace frc::vision
