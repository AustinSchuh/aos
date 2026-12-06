#ifndef FRC_VISION_STREAM_SETTINGS_H_
#define FRC_VISION_STREAM_SETTINGS_H_

#include <optional>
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

// Camera `camera_number`'s settings: the constants' defaults with its
// camera_stream_settings over them.
aos::FlatbufferDetachedBuffer<CameraStreamSettings> StreamSettingsFor(
    const CameraConstants &constants, int camera_number);

// The camera number in a camera channel's name, like 2 in "/camera2" or
// "/camera2/gray", or nullopt if it isn't one.
std::optional<int> CameraNumberOfChannel(std::string_view channel);

}  // namespace frc::vision

#endif  // FRC_VISION_STREAM_SETTINGS_H_
