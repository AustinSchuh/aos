#ifndef FRC_VISION_STREAM_SETTINGS_H_
#define FRC_VISION_STREAM_SETTINGS_H_

#include <optional>
#include <string>
#include <string_view>

#include "aos/flatbuffers.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_settings_generated.h"

namespace frc::vision {

// Returns `defaults` with the fields which are set in `over` replaced by those.
// Either may be null.
//
// frame_period and kayeton are also merged field by field.  Smaller tables
// (white_balance and sensor_color_gains) and vectors (gamma_table and
// color_matrix) are replaced as a whole.
//
// There are four ways to set the tone curve, which are linear_tone_gain,
// gamma_table, srgb_tone_gain and srgb_white_level.  If `over` sets any of
// them, none of them are kept from `defaults`.
//
// A field counts as set even if it's set to its default value.  An
// exposure_100us of 0 means auto exposure, which isn't the same as not being
// set.
aos::FlatbufferDetachedBuffer<CameraStreamSettings> MergeStreamSettings(
    const CameraStreamSettings *defaults, const CameraStreamSettings *over);

// Returns `settings` without exposure_100us and gain.  `settings` may be null.
aos::FlatbufferDetachedBuffer<CameraStreamSettings> WithoutExposureAndGain(
    const CameraStreamSettings *settings);

// Returns `settings` without exposure_100us and gain, and without the KAYETON
// shutter_us and analog_gain which override them.  `settings` may be null.
aos::FlatbufferDetachedBuffer<CameraStreamSettings> WithoutAnyExposureOrGain(
    const CameraStreamSettings *settings);

// Returns the settings for camera `camera_number` from the constants.  These
// are the defaults, with the camera's own camera_stream_settings merged over
// them.
aos::FlatbufferDetachedBuffer<CameraStreamSettings> StreamSettingsFor(
    const CameraConstants &constants, int camera_number);

// Returns the settings for camera `camera_number`, with the ones saved on the
// robot merged over the constants.  They are merged in this order, and later
// ones win: the constants' defaults, the constants' for this camera, the saved
// ones for the robot, and the saved ones for this camera.  `constants` and
// `saved` may be null.
aos::FlatbufferDetachedBuffer<CameraStreamSettings> SavedStreamSettingsFor(
    const CameraConstants *constants, const SavedCameraSettings *saved,
    int camera_number);

// Returns `saved` with `robot` merged over its robot settings.  `saved` may be
// null.
aos::FlatbufferDetachedBuffer<SavedCameraSettings> WithRobotSettings(
    const SavedCameraSettings *saved, const CameraStreamSettings &robot);

// Returns `saved` with `camera` merged over its settings for camera
// `camera_number`.  `saved` may be null.
aos::FlatbufferDetachedBuffer<SavedCameraSettings> WithCameraSettings(
    const SavedCameraSettings *saved, int camera_number,
    const CameraStreamSettings &camera);

// Returns `saved` with its settings for camera `camera_number` replaced by
// `camera`.
aos::FlatbufferDetachedBuffer<SavedCameraSettings> ReplaceCameraSettings(
    const SavedCameraSettings &saved, int camera_number,
    const CameraStreamSettings &camera);

// Returns `saved` with its robot settings replaced by `robot`, or removed if
// `robot` is null.  The cameras' settings are kept.
aos::FlatbufferDetachedBuffer<SavedCameraSettings> ReplaceRobotSettings(
    const SavedCameraSettings &saved, const CameraStreamSettings *robot);

// Returns true if there are no settings in `saved`, or no fields set in
// `settings`.  `settings` may be null.
bool IsEmpty(const SavedCameraSettings &saved);
bool IsEmpty(const CameraStreamSettings *settings);

// Reads SavedCameraSettings JSON from `path`.  Returns nullopt if the file
// doesn't exist or can't be parsed.
std::optional<aos::FlatbufferDetachedBuffer<SavedCameraSettings>>
ReadSavedCameraSettings(const std::string &path);

// Writes `saved` to `path` as JSON, or removes the file if `saved` is empty.
// Returns false if that failed.
bool WriteSavedCameraSettings(const std::string &path,
                              const SavedCameraSettings &saved);

// Returns the camera number from a channel name.  This is 2 for "/camera2" and
// "/camera2/gray".  Returns nullopt if it isn't a camera's channel.
std::optional<int> CameraNumberOfChannel(std::string_view channel);

}  // namespace frc::vision

#endif  // FRC_VISION_STREAM_SETTINGS_H_
