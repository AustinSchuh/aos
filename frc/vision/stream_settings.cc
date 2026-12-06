#include "frc/vision/stream_settings.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

#include "absl/strings/match.h"
#include "absl/strings/numbers.h"

#include "aos/flatbuffer_merge.h"
#include "aos/json_to_flatbuffer.h"

namespace frc::vision {
namespace {

// The table to take a field from: `over`'s if it sets it, else `defaults`'s.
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
  // The tone curve comes whole from whichever sets it, `over` first.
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
  const KayetonIspSettings *color_double_gain = pick(
      [](const KayetonIspSettings &k) { return k.has_color_double_gain(); });
  const KayetonIspSettings *sensor_color_gains = pick(
      [](const KayetonIspSettings &k) { return k.has_sensor_color_gains(); });

  // Tables and vectors first: they can't be made while building the table.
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
  if (color_double_gain != nullptr) {
    builder.add_color_double_gain(color_double_gain->color_double_gain());
  }
  if (sensor_color_gains != nullptr) {
    builder.add_sensor_color_gains(sensor_color_gains_offset);
  }
  return builder.Finish();
}

}  // namespace

namespace {

aos::FlatbufferDetachedBuffer<CameraStreamSettings> Merge(
    const CameraStreamSettings *defaults, const CameraStreamSettings *over,
    bool keep_exposure_and_gain) {
  flatbuffers::FlatBufferBuilder fbb;
  // Set fields stay set, 0 included.
  fbb.ForceDefaults(true);
  auto pick = [&](auto has) { return Pick(defaults, over, has); };
  using S = CameraStreamSettings;
  const S *image_width = pick([](const S &s) { return s.has_image_width(); });
  const S *image_height = pick([](const S &s) { return s.has_image_height(); });
  const S *exposure =
      keep_exposure_and_gain
          ? pick([](const S &s) { return s.has_exposure_100us(); })
          : nullptr;
  const S *gain = keep_exposure_and_gain
                      ? pick([](const S &s) { return s.has_gain(); })
                      : nullptr;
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

}  // namespace

aos::FlatbufferDetachedBuffer<CameraStreamSettings> MergeStreamSettings(
    const CameraStreamSettings *defaults, const CameraStreamSettings *over) {
  return Merge(defaults, over, /*keep_exposure_and_gain=*/true);
}

aos::FlatbufferDetachedBuffer<CameraStreamSettings> WithoutExposureAndGain(
    const CameraStreamSettings *settings) {
  return Merge(settings, nullptr, /*keep_exposure_and_gain=*/false);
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

namespace {

const CameraStreamSettings *CameraOf(const SavedCameraSettings *saved,
                                     int camera_number) {
  if (saved == nullptr || !saved->has_cameras()) return nullptr;
  const CameraStreamSettings *found = nullptr;
  for (const CameraStreamSettingsOverride *camera : *saved->cameras()) {
    if (camera->camera_number() == camera_number) found = camera->settings();
  }
  return found;
}

// A SavedCameraSettings of `robot` and each of `cameras`.
aos::FlatbufferDetachedBuffer<SavedCameraSettings> Build(
    const CameraStreamSettings *robot,
    const std::vector<std::pair<int, const CameraStreamSettings *>> &cameras) {
  flatbuffers::FlatBufferBuilder fbb;
  fbb.ForceDefaults(true);
  const auto robot_offset = robot != nullptr
                                ? aos::CopyFlatBuffer(robot, &fbb)
                                : flatbuffers::Offset<CameraStreamSettings>();
  std::vector<flatbuffers::Offset<CameraStreamSettingsOverride>> offsets;
  for (const auto &[number, settings] : cameras) {
    const auto settings_offset = aos::CopyFlatBuffer(settings, &fbb);
    CameraStreamSettingsOverride::Builder camera(fbb);
    camera.add_camera_number(number);
    camera.add_settings(settings_offset);
    offsets.push_back(camera.Finish());
  }
  const auto cameras_offset =
      offsets.empty()
          ? flatbuffers::Offset<flatbuffers::Vector<
                flatbuffers::Offset<CameraStreamSettingsOverride>>>()
          : fbb.CreateVector(offsets);
  SavedCameraSettings::Builder builder(fbb);
  if (robot != nullptr) builder.add_robot(robot_offset);
  if (!offsets.empty()) builder.add_cameras(cameras_offset);
  fbb.Finish(builder.Finish());
  return aos::FlatbufferDetachedBuffer<SavedCameraSettings>(fbb.Release());
}

std::vector<std::pair<int, const CameraStreamSettings *>> Cameras(
    const SavedCameraSettings *saved) {
  std::vector<std::pair<int, const CameraStreamSettings *>> out;
  if (saved != nullptr && saved->has_cameras()) {
    for (const CameraStreamSettingsOverride *camera : *saved->cameras()) {
      if (camera->settings() != nullptr) {
        out.emplace_back(camera->camera_number(), camera->settings());
      }
    }
  }
  return out;
}

}  // namespace

aos::FlatbufferDetachedBuffer<CameraStreamSettings> SavedStreamSettingsFor(
    const CameraConstants *constants, const SavedCameraSettings *saved,
    int camera_number) {
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> from_constants =
      constants != nullptr ? StreamSettingsFor(*constants, camera_number)
                           : MergeStreamSettings(nullptr, nullptr);
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> robot =
      MergeStreamSettings(&from_constants.message(),
                          saved != nullptr ? saved->robot() : nullptr);
  return MergeStreamSettings(&robot.message(), CameraOf(saved, camera_number));
}

aos::FlatbufferDetachedBuffer<SavedCameraSettings> WithRobotSettings(
    const SavedCameraSettings *saved, const CameraStreamSettings &robot) {
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> merged =
      MergeStreamSettings(saved != nullptr ? saved->robot() : nullptr, &robot);
  return Build(&merged.message(), Cameras(saved));
}

aos::FlatbufferDetachedBuffer<SavedCameraSettings> WithCameraSettings(
    const SavedCameraSettings *saved, int camera_number,
    const CameraStreamSettings &camera) {
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> merged =
      MergeStreamSettings(CameraOf(saved, camera_number), &camera);
  std::vector<std::pair<int, const CameraStreamSettings *>> cameras;
  for (const auto &entry : Cameras(saved)) {
    if (entry.first != camera_number) cameras.push_back(entry);
  }
  cameras.emplace_back(camera_number, &merged.message());
  std::sort(cameras.begin(), cameras.end(),
            [](const auto &a, const auto &b) { return a.first < b.first; });
  return Build(saved != nullptr ? saved->robot() : nullptr, cameras);
}

aos::FlatbufferDetachedBuffer<SavedCameraSettings> ReplaceCameraSettings(
    const SavedCameraSettings &saved, int camera_number,
    const CameraStreamSettings &camera) {
  std::vector<std::pair<int, const CameraStreamSettings *>> cameras;
  for (const auto &entry : Cameras(&saved)) {
    if (entry.first != camera_number) cameras.push_back(entry);
  }
  cameras.emplace_back(camera_number, &camera);
  std::sort(cameras.begin(), cameras.end(),
            [](const auto &a, const auto &b) { return a.first < b.first; });
  return Build(saved.robot(), cameras);
}

aos::FlatbufferDetachedBuffer<SavedCameraSettings> ReplaceRobotSettings(
    const SavedCameraSettings &saved, const CameraStreamSettings *robot) {
  return Build(robot, Cameras(&saved));
}

bool IsEmpty(const CameraStreamSettings *settings) {
  if (settings == nullptr) return true;
  const flatbuffers::TypeTable *type =
      CameraStreamSettings::MiniReflectTypeTable();
  const flatbuffers::Table *table =
      reinterpret_cast<const flatbuffers::Table *>(settings);
  for (size_t i = 0; i < type->num_elems; ++i) {
    if (table->CheckField(flatbuffers::FieldIndexToOffset(
            static_cast<flatbuffers::voffset_t>(i)))) {
      return false;
    }
  }
  return true;
}

bool IsEmpty(const SavedCameraSettings &saved) {
  return IsEmpty(saved.robot()) &&
         (!saved.has_cameras() || saved.cameras()->size() == 0);
}

std::optional<aos::FlatbufferDetachedBuffer<SavedCameraSettings>>
ReadSavedCameraSettings(const std::string &path) {
  if (!std::filesystem::exists(path)) return std::nullopt;
  std::ifstream file(path);
  std::stringstream json;
  json << file.rdbuf();
  const std::string text = json.str();
  {
    aos::FlatbufferDetachedBuffer<SavedCameraSettings> saved =
        aos::JsonToFlatbuffer<SavedCameraSettings>(text);
    if (!saved.span().empty()) return std::move(saved);
  }
  // The older file: the exposure and gain alone.
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> robot =
      aos::JsonToFlatbuffer<CameraStreamSettings>(text);
  if (robot.span().empty()) return std::nullopt;
  return Build(&robot.message(), {});
}

bool WriteSavedCameraSettings(const std::string &path,
                              const SavedCameraSettings &saved) {
  std::error_code error;
  if (IsEmpty(saved)) {
    std::filesystem::remove(path, error);
    return !error;
  }
  const std::string temporary = path + ".tmp";
  {
    std::ofstream file(temporary, std::ios::trunc);
    file << aos::FlatbufferToJson(&saved, {.multi_line = true}) << "\n";
    if (!file) return false;
  }
  std::filesystem::rename(temporary, path, error);
  return !error;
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
