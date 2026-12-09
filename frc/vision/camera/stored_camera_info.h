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

// Stores a StoredCameraInfo, a camera's id and intrinsics, in the camera's own
// flash.  That way they stay with the camera when it moves to another robot.
//
// The camera doesn't have a unique serial number, so the stored id is its only
// identity.  Only what belongs to the camera and lens is stored.  Where the
// camera is on the robot, and its stream settings, are in the robot's config.

// The user data block it's stored in.
inline constexpr uint32_t kStoredCameraInfoBlock = 0;

// Returns only the parts of `calibration` which belong to the camera and lens.
// These are intrinsics, dist_coeffs, distortion_model, camera_id,
// calibration_timestamp, reprojection_error and board.
aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> IntrinsicsOf(
    const calibration::CameraCalibration &calibration);

// Returns the StoredCameraInfo to store for `calibration`.
// `write_timestamp_ns` is the current time on the realtime clock.
//
// Returns an error if `calibration` doesn't have 9 intrinsics, or a camera_id
// in the YY-NN form that calibration_server gives them.
[[nodiscard]] aos::Result<aos::FlatbufferDetachedBuffer<StoredCameraInfo>>
MakeStoredCameraInfo(const calibration::CameraCalibration &calibration,
                     int64_t write_timestamp_ns);

// Returns the bytes to write to flash for `flatbuffer`, a serialized
// StoredCameraInfo.  Returns an error if it isn't valid, or if it doesn't fit
// in a block.
[[nodiscard]] aos::Result<std::vector<uint8_t>> EncodeStoredCameraInfo(
    absl::Span<const uint8_t> flatbuffer);

// Parses the bytes read from flash.  Returns nullopt if the flash is erased, so
// nothing is stored.  Returns an error if the bytes are corrupt, or are
// something else.
[[nodiscard]] aos::Result<
    std::optional<aos::FlatbufferVector<StoredCameraInfo>>>
DecodeStoredCameraInfo(absl::Span<const uint8_t> data);

// Writes `flatbuffer`, a serialized StoredCameraInfo, to `camera`.  This
// replaces what was stored.  It reads the bytes back, and returns an error if
// they aren't what was written.
[[nodiscard]] aos::Status WriteStoredCameraInfo(
    KayetonCamera *camera, absl::Span<const uint8_t> flatbuffer);
// Reads what is stored on `camera`.  Returns the same as
// DecodeStoredCameraInfo, or an error if reading fails.
[[nodiscard]] aos::Result<
    std::optional<aos::FlatbufferVector<StoredCameraInfo>>>
ReadStoredCameraInfo(KayetonCamera *camera);

}  // namespace frc::vision

#endif  // FRC_VISION_CAMERA_STORED_CAMERA_INFO_H_
