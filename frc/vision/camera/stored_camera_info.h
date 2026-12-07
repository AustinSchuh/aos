#ifndef FRC_VISION_CAMERA_STORED_CAMERA_INFO_H_
#define FRC_VISION_CAMERA_STORED_CAMERA_INFO_H_

#include <cstdint>
#include <optional>
#include <vector>

#include "absl/types/span.h"

#include "aos/flatbuffers.h"
#include "aos/util/status.h"
#include "frc/vision/calibration_generated.h"
#include "frc/vision/camera/kayeton_camera.h"
#include "frc/vision/stored_camera_info_generated.h"

namespace frc::vision {

// Stores a camera's identity and intrinsics in its own user data flash, so
// they follow the camera from robot to robot: a StoredCameraInfo.  The camera
// has no unique serial number, so until an id is stored it has none.  Only
// what belongs to the camera and lens is stored (see IntrinsicsOf);
// everything else about a camera (where it is on the robot, its stream
// settings) lives in the robot's config.
//
// Layout, at the start of user data block kStoredCameraInfoBlock:
//   bytes 0-7    "AOSCINFO"
//   bytes 8-11   format version (1), little endian
//   bytes 12-15  flatbuffer length, little endian
//   bytes 16-19  CRC32C of the flatbuffer, little endian
//   bytes 20-23  0
//   bytes 24-    the StoredCameraInfo flatbuffer
inline constexpr uint32_t kStoredCameraInfoBlock = 0;

// Returns the parts of calibration which belong to the camera: intrinsics,
// dist_coeffs, distortion_model, camera_id, calibration_timestamp,
// reprojection_error and board.
aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> IntrinsicsOf(
    const calibration::CameraCalibration &calibration);

// Returns what to store for calibration, written at write_timestamp_ns on the
// realtime clock.  It needs 9 intrinsics and a camera_id (YY-NN, as
// calibration_server gives them), since that's what identifies the camera.
[[nodiscard]] aos::Result<aos::FlatbufferDetachedBuffer<StoredCameraInfo>>
MakeStoredCameraInfo(const calibration::CameraCalibration &calibration,
                     int64_t write_timestamp_ns);

// Returns the bytes to store for flatbuffer, a serialized StoredCameraInfo.
[[nodiscard]] aos::Result<std::vector<uint8_t>> EncodeStoredCameraInfo(
    absl::Span<const uint8_t> flatbuffer);

// Parses stored bytes.  Returns std::nullopt if nothing was ever stored
// (erased flash), and an error if the bytes are corrupt or something else.
[[nodiscard]] aos::Result<
    std::optional<aos::FlatbufferVector<StoredCameraInfo>>>
DecodeStoredCameraInfo(absl::Span<const uint8_t> data);

// Writes flatbuffer (a serialized StoredCameraInfo) to camera, and reads it
// back to check it's what was written.  The block is erased first, so this
// replaces whatever was stored.
[[nodiscard]] aos::Status WriteStoredCameraInfo(
    KayetonCamera *camera, absl::Span<const uint8_t> flatbuffer);
// Reads and decodes what camera has stored, like DecodeStoredCameraInfo.
[[nodiscard]] aos::Result<
    std::optional<aos::FlatbufferVector<StoredCameraInfo>>>
ReadStoredCameraInfo(KayetonCamera *camera);

}  // namespace frc::vision

#endif  // FRC_VISION_CAMERA_STORED_CAMERA_INFO_H_
