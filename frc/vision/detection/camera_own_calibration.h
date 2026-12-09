#ifndef FRC_VISION_DETECTION_CAMERA_OWN_CALIBRATION_H_
#define FRC_VISION_DETECTION_CAMERA_OWN_CALIBRATION_H_

#include "aos/flatbuffers.h"
#include "frc/vision/calibration_generated.h"

namespace frc::vision {

// Returns `robots` with the parts which belong to the camera replaced by
// `own`'s.
//
// `robots` is the calibration from the robot's constants, and `own` is the one
// from the camera's flash.  The parts from `own` are the intrinsics,
// dist_coeffs, distortion_model, camera_id, calibration_timestamp,
// reprojection_error and board.  Everything else, like where the camera is
// mounted, is from `robots`.
aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> WithCamerasOwn(
    const calibration::CameraCalibration &robots,
    const calibration::CameraCalibration &own);

}  // namespace frc::vision

#endif  // FRC_VISION_DETECTION_CAMERA_OWN_CALIBRATION_H_
