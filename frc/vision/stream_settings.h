#ifndef FRC_VISION_STREAM_SETTINGS_H_
#define FRC_VISION_STREAM_SETTINGS_H_

#include <optional>
#include <string>
#include <string_view>

#include "aos/flatbuffers.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_settings_generated.h"

namespace frc::vision {

// Returns `defaults` with every field `over` sets replaced by `over`'s.
// Either may be null.
//
// Tables inside (frame_period, kayeton) merge field by field the same way,
// except that small tables which are one setting (white_balance,
// sensor_color_gains) and vectors (gamma_table, color_matrix) are replaced
// whole.  The tone curve's four ways of being set (linear_tone_gain,
// gamma_table, srgb_tone_gain and srgb_white_level) replace each other: if
// `over` sets any of them, none of the defaults' are kept.
//
// A field which is set keeps being set, even to its default value: an
// exposure_100us of 0 means auto exposure, not "not set".
aos::FlatbufferDetachedBuffer<CameraStreamSettings> MergeStreamSettings(
    const CameraStreamSettings *defaults, const CameraStreamSettings *over);

// `settings` (may be null) without its exposure_100us and gain.
aos::FlatbufferDetachedBuffer<CameraStreamSettings> WithoutExposureAndGain(
    const CameraStreamSettings *settings);

// Camera `camera_number`'s settings: the constants' defaults with its
// camera_stream_settings over them.
aos::FlatbufferDetachedBuffer<CameraStreamSettings> StreamSettingsFor(
    const CameraConstants &constants, int camera_number);

// Camera `camera_number`'s settings with what's saved on the robot over the
// constants': the constants' defaults, the camera's own constants, then the
// saved robot's and the saved camera's.  `constants` and `saved` may be null.
aos::FlatbufferDetachedBuffer<CameraStreamSettings> SavedStreamSettingsFor(
    const CameraConstants *constants, const SavedCameraSettings *saved,
    int camera_number);

// `saved` (may be null) with `robot` merged over its robot settings.
aos::FlatbufferDetachedBuffer<SavedCameraSettings> WithRobotSettings(
    const SavedCameraSettings *saved, const CameraStreamSettings &robot);

// `saved` (may be null) with `camera` merged over camera `camera_number`'s.
aos::FlatbufferDetachedBuffer<SavedCameraSettings> WithCameraSettings(
    const SavedCameraSettings *saved, int camera_number,
    const CameraStreamSettings &camera);

// `saved` with camera `camera_number`'s settings replaced by `camera`.
aos::FlatbufferDetachedBuffer<SavedCameraSettings> ReplaceCameraSettings(
    const SavedCameraSettings &saved, int camera_number,
    const CameraStreamSettings &camera);

// `saved` with its robot settings replaced by `robot` (null for none),
// keeping the cameras'.
aos::FlatbufferDetachedBuffer<SavedCameraSettings> ReplaceRobotSettings(
    const SavedCameraSettings &saved, const CameraStreamSettings *robot);

// Whether `saved` holds anything, and whether `settings` (may be null) sets
// anything.
bool IsEmpty(const SavedCameraSettings &saved);
bool IsEmpty(const CameraStreamSettings *settings);

// Reads saved settings from `path`: SavedCameraSettings JSON, or the older
// CameraStreamSettings JSON of just the exposure and gain, which becomes the
// robot's.  nullopt if there's no file or it's neither.
std::optional<aos::FlatbufferDetachedBuffer<SavedCameraSettings>>
ReadSavedCameraSettings(const std::string &path);

// Writes `saved` to `path` as JSON, beside it and renamed over it so a crash
// never leaves half, or removes it if `saved` holds nothing.  Returns false if
// it couldn't.
bool WriteSavedCameraSettings(const std::string &path,
                              const SavedCameraSettings &saved);

// The camera number in a camera channel's name, like 2 in "/camera2" or
// "/camera2/gray", or nullopt if it isn't one.
std::optional<int> CameraNumberOfChannel(std::string_view channel);

}  // namespace frc::vision

#endif  // FRC_VISION_STREAM_SETTINGS_H_
