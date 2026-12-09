#include "frc/vision/stream_settings.h"

#include <algorithm>
#include <cctype>

#include "absl/strings/match.h"
#include "absl/strings/numbers.h"

#include "aos/flatbuffer_merge.h"

namespace frc::vision {
namespace {

// Returns the table to take a field from.  This is `over` if the field is set
// there, or else `defaults` if it's set there, or else nullptr.  `has` returns
// whether a table sets the field.
template <typename T, typename Has>
const T *Pick(const T *defaults, const T *over, Has has) {
  if (over != nullptr && has(*over)) {
    return over;
  }
  if (defaults != nullptr && has(*defaults)) {
    return defaults;
  }
  return nullptr;
}

flatbuffers::Offset<TimePerFrame> MergeFramePeriod(
    const TimePerFrame *defaults, const TimePerFrame *over,
    flatbuffers::FlatBufferBuilder *fbb) {
  const TimePerFrame *numerator = Pick(
      defaults, over, [](const TimePerFrame &t) { return t.has_numerator(); });
  const TimePerFrame *denominator =
      Pick(defaults, over,
           [](const TimePerFrame &t) { return t.has_denominator(); });
  TimePerFrame::Builder builder(*fbb);
  if (numerator != nullptr) builder.add_numerator(numerator->numerator());
  if (denominator != nullptr)
    builder.add_denominator(denominator->denominator());
  return builder.Finish();
}

bool SetsToneCurve(const KayetonIspSettings &k) {
  return k.has_linear_tone_gain() || k.has_gamma_table() ||
         k.has_srgb_tone_gain() || k.has_srgb_white_level();
}

flatbuffers::Offset<KayetonIspSettings> MergeKayeton(
    const KayetonIspSettings *defaults, const KayetonIspSettings *over,
    flatbuffers::FlatBufferBuilder *fbb) {
  // Take all of the tone curve's fields from the same table.
  const KayetonIspSettings *tone =
      over != nullptr && SetsToneCurve(*over)           ? over
      : defaults != nullptr && SetsToneCurve(*defaults) ? defaults
                                                        : nullptr;
  auto pick = [&](auto has) { return Pick(defaults, over, has); };
  const KayetonIspSettings *video_type =
      pick([](const KayetonIspSettings &k) { return k.has_video_type(); });
  const KayetonIspSettings *white_balance =
      pick([](const KayetonIspSettings &k) { return k.has_white_balance(); });
  const KayetonIspSettings *jpeg_quality =
      pick([](const KayetonIspSettings &k) { return k.has_jpeg_quality(); });
  const KayetonIspSettings *noise_filter =
      pick([](const KayetonIspSettings &k) { return k.has_noise_filter(); });
  const KayetonIspSettings *disable_sharpening = pick(
      [](const KayetonIspSettings &k) { return k.has_disable_sharpening(); });
  const KayetonIspSettings *color_matrix =
      pick([](const KayetonIspSettings &k) { return k.has_color_matrix(); });
  const KayetonIspSettings *shutter_us =
      pick([](const KayetonIspSettings &k) { return k.has_shutter_us(); });
  const KayetonIspSettings *analog_gain =
      pick([](const KayetonIspSettings &k) { return k.has_analog_gain(); });
  const KayetonIspSettings *digital_gain =
      pick([](const KayetonIspSettings &k) { return k.has_digital_gain(); });
  const KayetonIspSettings *sensor_color_gains = pick(
      [](const KayetonIspSettings &k) { return k.has_sensor_color_gains(); });

  // Nested tables and vectors have to be built before the table which holds
  // them.
  const auto white_balance_offset =
      white_balance != nullptr
          ? aos::RecursiveCopyFlatBuffer(white_balance->white_balance(), fbb)
          : flatbuffers::Offset<KayetonWhiteBalance>();
  const auto sensor_color_gains_offset =
      sensor_color_gains != nullptr
          ? aos::RecursiveCopyFlatBuffer(
                sensor_color_gains->sensor_color_gains(), fbb)
          : flatbuffers::Offset<KayetonColorGains>();
  const auto gamma_table_offset =
      tone != nullptr && tone->has_gamma_table()
          ? fbb->CreateVector(tone->gamma_table()->data(),
                              tone->gamma_table()->size())
          : flatbuffers::Offset<flatbuffers::Vector<uint16_t>>();
  const auto color_matrix_offset =
      color_matrix != nullptr
          ? fbb->CreateVector(color_matrix->color_matrix()->data(),
                              color_matrix->color_matrix()->size())
          : flatbuffers::Offset<flatbuffers::Vector<float>>();

  KayetonIspSettings::Builder builder(*fbb);
  if (video_type != nullptr) builder.add_video_type(video_type->video_type());
  if (white_balance != nullptr) builder.add_white_balance(white_balance_offset);
  if (tone != nullptr) {
    if (tone->has_linear_tone_gain()) {
      builder.add_linear_tone_gain(tone->linear_tone_gain());
    }
    if (tone->has_gamma_table()) builder.add_gamma_table(gamma_table_offset);
    if (tone->has_srgb_tone_gain()) {
      builder.add_srgb_tone_gain(tone->srgb_tone_gain());
    }
    if (tone->has_srgb_white_level()) {
      builder.add_srgb_white_level(tone->srgb_white_level());
    }
  }
  if (jpeg_quality != nullptr) {
    builder.add_jpeg_quality(jpeg_quality->jpeg_quality());
  }
  if (noise_filter != nullptr) {
    builder.add_noise_filter(noise_filter->noise_filter());
  }
  if (disable_sharpening != nullptr) {
    builder.add_disable_sharpening(disable_sharpening->disable_sharpening());
  }
  if (color_matrix != nullptr) builder.add_color_matrix(color_matrix_offset);
  if (shutter_us != nullptr) builder.add_shutter_us(shutter_us->shutter_us());
  if (analog_gain != nullptr) {
    builder.add_analog_gain(analog_gain->analog_gain());
  }
  if (digital_gain != nullptr) {
    builder.add_digital_gain(digital_gain->digital_gain());
  }
  if (sensor_color_gains != nullptr) {
    builder.add_sensor_color_gains(sensor_color_gains_offset);
  }
  return builder.Finish();
}

}  // namespace

aos::FlatbufferDetachedBuffer<CameraStreamSettings> MergeStreamSettings(
    const CameraStreamSettings *defaults, const CameraStreamSettings *over) {
  flatbuffers::FlatBufferBuilder fbb;
  // Keep fields which are set to 0.
  fbb.ForceDefaults(true);
  auto pick = [&](auto has) { return Pick(defaults, over, has); };
  using S = CameraStreamSettings;
  const S *image_width = pick([](const S &s) { return s.has_image_width(); });
  const S *image_height = pick([](const S &s) { return s.has_image_height(); });
  const S *exposure = pick([](const S &s) { return s.has_exposure_100us(); });
  const S *gain = pick([](const S &s) { return s.has_gain(); });
  const S *sharpness = pick([](const S &s) { return s.has_sharpness(); });
  const S *brightness = pick([](const S &s) { return s.has_brightness(); });
  const S *contrast = pick([](const S &s) { return s.has_contrast(); });
  const S *saturation = pick([](const S &s) { return s.has_saturation(); });
  const S *gamma = pick([](const S &s) { return s.has_gamma(); });

  const bool frame_period =
      (defaults != nullptr && defaults->has_frame_period()) ||
      (over != nullptr && over->has_frame_period());
  const auto frame_period_offset =
      frame_period
          ? MergeFramePeriod(
                defaults != nullptr ? defaults->frame_period() : nullptr,
                over != nullptr ? over->frame_period() : nullptr, &fbb)
          : flatbuffers::Offset<TimePerFrame>();
  const bool kayeton = (defaults != nullptr && defaults->has_kayeton()) ||
                       (over != nullptr && over->has_kayeton());
  const auto kayeton_offset =
      kayeton
          ? MergeKayeton(defaults != nullptr ? defaults->kayeton() : nullptr,
                         over != nullptr ? over->kayeton() : nullptr, &fbb)
          : flatbuffers::Offset<KayetonIspSettings>();

  S::Builder builder(fbb);
  if (image_width != nullptr)
    builder.add_image_width(image_width->image_width());
  if (image_height != nullptr) {
    builder.add_image_height(image_height->image_height());
  }
  if (frame_period) builder.add_frame_period(frame_period_offset);
  if (exposure != nullptr)
    builder.add_exposure_100us(exposure->exposure_100us());
  if (gain != nullptr) builder.add_gain(gain->gain());
  if (sharpness != nullptr) builder.add_sharpness(sharpness->sharpness());
  if (brightness != nullptr) builder.add_brightness(brightness->brightness());
  if (contrast != nullptr) builder.add_contrast(contrast->contrast());
  if (saturation != nullptr) builder.add_saturation(saturation->saturation());
  if (gamma != nullptr) builder.add_gamma(gamma->gamma());
  if (kayeton) builder.add_kayeton(kayeton_offset);
  fbb.Finish(builder.Finish());
  return aos::FlatbufferDetachedBuffer<CameraStreamSettings>(fbb.Release());
}

aos::FlatbufferDetachedBuffer<CameraStreamSettings> StreamSettingsFor(
    const CameraConstants &constants, int camera_number) {
  const CameraStreamSettings *over = nullptr;
  if (constants.has_camera_stream_settings()) {
    for (const CameraStreamSettingsOverride *camera :
         *constants.camera_stream_settings()) {
      if (camera->camera_number() == camera_number) {
        over = camera->settings();
      }
    }
  }
  return MergeStreamSettings(constants.default_camera_stream_settings(), over);
}

std::optional<int> CameraNumberOfChannel(std::string_view channel) {
  constexpr std::string_view kPrefix = "/camera";
  if (!absl::StartsWith(channel, kPrefix)) {
    return std::nullopt;
  }
  channel.remove_prefix(kPrefix.size());
  const size_t digits =
      std::find_if(
          channel.begin(), channel.end(),
          [](char c) { return !std::isdigit(static_cast<unsigned char>(c)); }) -
      channel.begin();
  if (digits == 0 || (digits < channel.size() && channel[digits] != '/')) {
    return std::nullopt;
  }
  int number;
  if (!absl::SimpleAtoi(channel.substr(0, digits), &number)) {
    return std::nullopt;
  }
  return number;
}

}  // namespace frc::vision
