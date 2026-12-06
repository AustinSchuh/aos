#ifndef FRC_VISION_CAMERA_STORED_INTRINSICS_H_
#define FRC_VISION_CAMERA_STORED_INTRINSICS_H_

#include <cstdint>
#include <optional>
#include <vector>

#include "absl/types/span.h"

#include "aos/flatbuffers.h"
#include "aos/util/status.h"
#include "frc/vision/calibration_generated.h"
#include "frc/vision/camera/kayeton_camera.h"

namespace frc::vision {

// Stores a camera's intrinsics in its own user data flash, so they follow the
// camera from robot to robot, and with them its identity: the camera has no
// unique serial number, so until it's calibrated it has none.  Only what
// belongs to the camera and lens is stored: a CameraCalibration's intrinsics,
// dist_coeffs, distortion_model, camera_id, calibration_timestamp,
// reprojection_error and board.  Everything else about a camera (where it is on
// the robot, its stream settings) lives in the robot's config.
//
// Layout, at the start of user data block kStoredIntrinsicsBlock:
//   bytes 0-7    "AOSINTRN"
//   bytes 8-11   format version (1), little endian
//   bytes 12-15  flatbuffer length, little endian
//   bytes 16-19  CRC32C of the flatbuffer, little endian
//   bytes 20-23  0
//   bytes 24-    the CameraCalibration flatbuffer
inline constexpr uint32_t kStoredIntrinsicsBlock = 0;

// Returns the parts of calibration which belong to the camera, as above.
aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> IntrinsicsOf(
    const calibration::CameraCalibration &calibration);

// Returns the bytes to store for calibration's intrinsics.  It needs 9
// intrinsics and a camera_id (YY-NN, as calibration_server gives them), since
// that's what identifies the camera.
[[nodiscard]] aos::Result<std::vector<uint8_t>> EncodeStoredIntrinsics(
    const calibration::CameraCalibration &calibration);

// Parses stored bytes.  Returns std::nullopt if nothing was ever stored
// (erased flash), and an error if the bytes are corrupt or something else.
[[nodiscard]] aos::Result<
    std::optional<aos::FlatbufferVector<calibration::CameraCalibration>>>
DecodeStoredIntrinsics(absl::Span<const uint8_t> data);

// Writes calibration's intrinsics to camera, and reads them back to check.
[[nodiscard]] aos::Status WriteStoredIntrinsics(
    KayetonCamera *camera, const calibration::CameraCalibration &calibration);
// Reads and decodes what camera has stored, like DecodeStoredIntrinsics.
[[nodiscard]] aos::Result<
    std::optional<aos::FlatbufferVector<calibration::CameraCalibration>>>
ReadStoredIntrinsics(KayetonCamera *camera);

}  // namespace frc::vision

#endif  // FRC_VISION_CAMERA_STORED_INTRINSICS_H_
