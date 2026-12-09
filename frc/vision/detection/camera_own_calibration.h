#ifndef FRC_VISION_DETECTION_CAMERA_OWN_CALIBRATION_H_
#define FRC_VISION_DETECTION_CAMERA_OWN_CALIBRATION_H_

#include "aos/flatbuffers.h"
#include "frc/vision/calibration_generated.h"

namespace frc::vision {

// `robots`, the constants' calibration of a camera, with the parts that
// belong to the camera itself (intrinsics, dist_coeffs, distortion_model,
// camera_id, calibration_timestamp, reprojection_error and board) from `own`,
// what the camera keeps in its flash.  What belongs to the robot, like where
// the camera is mounted, stays `robots`'.
aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> WithCamerasOwn(
    const calibration::CameraCalibration &robots,
    const calibration::CameraCalibration &own);

}  // namespace frc::vision

#endif  // FRC_VISION_DETECTION_CAMERA_OWN_CALIBRATION_H_
