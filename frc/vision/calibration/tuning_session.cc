#include "frc/vision/calibration/tuning_session.h"

#include <algorithm>
#include <cmath>

#include "absl/log/absl_log.h"
#include "absl/strings/str_cat.h"
#include "opencv2/imgproc.hpp"

#include "aos/configuration.h"
#include "aos/flatbuffer_merge.h"
#include "aos/json_to_flatbuffer.h"
#include "frc/vision/stream_settings.h"
#include "frc/vision/util/charuco_lib.h"

namespace frc::vision {
namespace {

using calibration::CommandAction;

// The AR0234's factory color matrix, from KayetonCamera::kFactoryColorMatrix.
constexpr tuning::ColorMatrix kFactory = {{
    {109 / 64.0, -39 / 64.0, -6 / 64.0},
    {-16 / 64.0, 92 / 64.0, -12 / 64.0},
    {-1 / 64.0, -38 / 64.0, 103 / 64.0},
}};

// How long it takes for a change in the gain to show up in the frames.
constexpr std::chrono::milliseconds kSettle{600};
// How often to find and measure the tags.  Finding them takes most of the CPU
// time, and they barely move while a camera is being tuned.
constexpr std::chrono::milliseconds kFindTagsEvery{500};
// How many more times to solve for the gain after SOLVE_GAIN.  It stops early
// once the gain doesn't change.
constexpr int kGainPasses = 4;
// A plain camera needs more, because each one only gets closer to the right
// gain.
constexpr int kPlainGainPasses = 10;
// The target for the white of a plain camera's tags, out of 255, and how close
// is good enough.  This is the same target that the white level uses for
// KAYETON cameras.
constexpr double kPlainWhite = 205;
constexpr double kPlainWhiteNear = 10;
// How many frames VERIFY looks at, and how many it measures the noise in.
constexpr int kVerifyFrames = 200;
constexpr int kNoiseFrames = 60;
// How long to look for a chart before giving up.
constexpr std::chrono::seconds kChartSearch{5};
// How long to draw the patches of a chart after it's captured.  This shows the
// user what was found.  They put the chart away after that.
constexpr std::chrono::seconds kChartShown{3};

// Returns the gain of an analog gain code.
double Gain(int code) { return tuning::AnalogGainOfCode(code); }

// Returns the corners of `tag`, scaled by `factor` around its center.
std::vector<cv::Point> Scaled(const tuning::Tag &tag, double factor) {
  cv::Point2f middle(0, 0);
  for (const cv::Point2f &c : tag.corners) middle += c;
  middle *= 0.25f;
  std::vector<cv::Point> out;
  for (const cv::Point2f &c : tag.corners) {
    out.push_back(middle + (c - middle) * static_cast<float>(factor));
  }
  return out;
}

// Measures the white ring and black border of `tag` in a normal image.  `gray`
// only has one channel, so its means, from 0 to 255, are copied to all four
// Bayer channels.  Only the means and the size of the tag are set.
tuning::TagMeasurement MeasurePlainTag(const cv::Mat &gray,
                                       const tuning::Tag &tag) {
  tuning::TagMeasurement measured;
  measured.tag = tag;
  for (int c = 0; c < 4; ++c) {
    measured.side_px += cv::norm(tag.corners[c] - tag.corners[(c + 1) % 4]) / 4;
  }
  const auto mean = [&](double inner, double outer) {
    cv::Mat mask(gray.size(), CV_8UC1, cv::Scalar(0));
    cv::fillConvexPoly(mask, Scaled(tag, outer), cv::Scalar(255));
    cv::fillConvexPoly(mask, Scaled(tag, inner), cv::Scalar(0));
    return cv::mean(gray, mask)[0];
  };
  // These are the same bands that tuning::MeasureTag() uses.
  const double white = mean(1.06, 1.18), black = mean(0.78, 0.94);
  for (int c = 0; c < 4; ++c) {
    measured.white[c].mean = white;
    measured.black[c].mean = black;
  }
  return measured;
}

// Returns stream settings with a plain camera's shutter and gain.
flatbuffers::Offset<CameraStreamSettings> PlainSettings(
    const TuningSession::Settings &settings,
    flatbuffers::FlatBufferBuilder *fbb) {
  CameraStreamSettings::Builder builder(*fbb);
  builder.add_exposure_100us(settings.shutter_us / 100);
  builder.add_gain(settings.gain);
  return builder.Finish();
}

}  // namespace

TuningSession::TuningSession(
    aos::EventLoop *event_loop, Options options,
    aos::Fetcher<CameraConstants> *constants,
    std::map<int, aos::Sender<foxglove::ImageAnnotations>> *annotation_senders)
    : event_loop_(event_loop),
      options_(std::move(options)),
      constants_(constants),
      annotation_senders_(annotation_senders) {
  for (int camera : options_.cameras) {
    const std::string channel = absl::StrCat("/camera", camera);
    // Only cameras with settings and image channels can be tuned.
    const auto has = [&](std::string_view name, std::string_view type) {
      return aos::configuration::GetChannel(event_loop_->configuration(), name,
                                            type, "", event_loop_->node(),
                                            /*quiet=*/true) != nullptr;
    };
    if (!has(channel, CameraStreamSettings::GetFullyQualifiedName()) ||
        !has(channel, CameraImage::GetFullyQualifiedName()) ||
        !has(absl::StrCat(channel, "/gray"),
             CameraImage::GetFullyQualifiedName())) {
      continue;
    }
    cameras_.emplace(
        camera,
        Camera{
            .settings_sender =
                event_loop_->MakeSender<CameraStreamSettings>(channel),
            .preview_sender = event_loop_->MakeSender<CameraImage>(
                absl::StrCat(channel, "/gray")),
            .raw_fetcher = event_loop_->MakeFetcher<CameraImage>(channel),
            .gray_fetcher = event_loop_->MakeFetcher<CameraImage>(
                absl::StrCat(channel, "/gray")),
        });
  }
  noise_timer_ = event_loop_->AddTimer([this]() { NoiseTick(); });
  noise_timer_->set_name("tuning_noise");
}

aos::FlatbufferDetachedBuffer<CameraStreamSettings>
TuningSession::SavedSettings(int camera) const {
  constants_->Fetch();
  const std::optional<aos::FlatbufferDetachedBuffer<SavedCameraSettings>>
      saved = options_.settings_file.empty()
                  ? std::nullopt
                  : ReadSavedCameraSettings(options_.settings_file);
  return SavedStreamSettingsFor(constants_->get(),
                                saved.has_value() ? &saved->message() : nullptr,
                                camera);
}

TuningSession::Settings TuningSession::SettingsOf(const CameraStreamSettings &s,
                                                  bool plain) {
  // A plain camera ignores the KAYETON settings.
  const KayetonIspSettings *k = plain ? nullptr : s.kayeton();
  Settings settings;
  settings.gain = s.gain();
  settings.shutter_us =
      k != nullptr && k->has_shutter_us()
          ? k->shutter_us()
          : (s.exposure_100us() > 0 ? s.exposure_100us() * 100 : 1500);
  settings.analog_gain_code = tuning::AnalogGainCodeOf(
      k != nullptr && k->has_analog_gain() ? k->analog_gain()
      : s.has_gain() && s.gain() > 0       ? s.gain()
                                           : 4.0);
  if (k != nullptr && k->has_white_balance()) {
    settings.white_balance = {k->white_balance()->red(),
                              k->white_balance()->green(),
                              k->white_balance()->blue()};
  }
  if (k != nullptr && k->has_srgb_white_level()) {
    settings.white_level = k->srgb_white_level();
  } else if (k != nullptr && k->has_srgb_tone_gain() &&
             k->srgb_tone_gain() > 0) {
    settings.white_level = 255.0 / k->srgb_tone_gain();
  }
  if (k != nullptr && k->has_color_matrix() && k->color_matrix()->size() == 9) {
    tuning::ColorMatrix m;
    for (int i = 0; i < 9; ++i) m[i / 3][i % 3] = k->color_matrix()->Get(i);
    settings.color_matrix = m;
  }
  settings.noise_filter = k != nullptr && k->has_noise_filter()
                              ? static_cast<int>(k->noise_filter())
                              : 0;
  settings.sharpness = k != nullptr && k->disable_sharpening() ? 0
                       : s.has_sharpness()                     ? s.sharpness()
                                                               : 0;
  return settings;
}

bool TuningSession::Unsaved() const {
  if (!saved_settings_.has_value()) return true;
  const Settings &a = settings_, &b = *saved_settings_;
  if (plain_.has_value()) {
    return a.shutter_us != b.shutter_us || a.gain != b.gain;
  }
  return a.shutter_us != b.shutter_us ||
         a.analog_gain_code != b.analog_gain_code ||
         a.white_balance != b.white_balance ||
         // The saved white level is a float, so it doesn't match exactly.
         std::abs(a.white_level - b.white_level) > 1e-4 * b.white_level ||
         a.color_matrix != b.color_matrix || a.noise_filter != b.noise_filter ||
         a.sharpness != b.sharpness;
}

void TuningSession::Start(int camera, std::optional<Plain> plain) {
  ABSL_CHECK(cameras_.contains(camera)) << camera;
  camera_ = camera;
  plain_ = plain;
  // Start from the camera's saved settings.
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> saved =
      SavedSettings(*camera_);
  settings_ = SettingsOf(saved.message(), plain_.has_value());
  saved_settings_ = settings_;
  if (plain_.has_value()) {
    settings_.gain =
        std::clamp(settings_.gain, plain_->gain_min, plain_->gain_max);
    // The camera was setting its own exposure, so any fixed exposure is a
    // change that can be saved.
    if (saved.message().exposure_100us() == 0) saved_settings_.reset();
  }
  raw_ = !plain_.has_value();
  black_ = tuning::kDefaultBlack;
  black_measured_ = false;
  read_noise_ = 0;
  measure_black_ = false;
  tags_.clear();
  histogram_ = {};
  look_for_chart_ = false;
  chart_.reset();
  chart_capture_.reset();
  verify_.reset();
  auto_step_ = calibration::AutoStep::NONE;
  auto_gain_started_ = false;
  gain_passes_ = 0;
  sent_gain_code_ = -1;
  sent_plain_ = {0, -1};
  looked_at_ns_ = -1;
  found_tags_.clear();
  find_tags_at_ = aos::monotonic_clock::min_time;
  Changed();
  SendSettings();
}

std::optional<Exposure> TuningSession::SavedExposure(int camera,
                                                     bool plain) const {
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> saved =
      SavedSettings(camera);
  if (plain && saved.message().exposure_100us() == 0) return std::nullopt;
  const Settings settings = SettingsOf(saved.message(), plain);
  return Exposure{.shutter_us = static_cast<double>(settings.shutter_us),
                  .gain = plain ? 1.0 : Gain(settings.analog_gain_code)};
}

bool TuningSession::SendExposure(int camera, const Exposure &exposure,
                                 bool plain) {
  flatbuffers::FlatBufferBuilder fbb;
  flatbuffers::Offset<KayetonIspSettings> kayeton;
  if (!plain) {
    KayetonIspSettings::Builder k(fbb);
    k.add_shutter_us(static_cast<uint32_t>(std::lround(exposure.shutter_us)));
    k.add_analog_gain(static_cast<float>(exposure.gain));
    kayeton = k.Finish();
  }
  CameraStreamSettings::Builder settings(fbb);
  if (plain) {
    settings.add_exposure_100us(
        std::max<int>(1, std::lround(exposure.shutter_us / 100)));
  } else {
    settings.add_kayeton(kayeton);
  }
  fbb.Finish(settings.Finish());
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> over(fbb.Release());
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> saved =
      SavedSettings(camera);
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> merged =
      MergeStreamSettings(&saved.message(), &over.message());
  auto builder = cameras_.at(camera).settings_sender.MakeBuilder();
  return builder.Send(aos::CopyFlatBuffer<CameraStreamSettings>(
             &merged.message(), builder.fbb())) == aos::RawSender::Error::kOk;
}

bool TuningSession::SendSaved(int camera) {
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> saved =
      SavedSettings(camera);
  auto builder = cameras_.at(camera).settings_sender.MakeBuilder();
  return builder.Send(aos::CopyFlatBuffer<CameraStreamSettings>(
             &saved.message(), builder.fbb())) == aos::RawSender::Error::kOk;
}

void TuningSession::Stop() {
  if (!camera_.has_value()) return;
  // Return to the saved settings, and to processed images.
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> saved =
      SavedSettings(*camera_);
  auto builder = cameras_.at(*camera_).settings_sender.MakeBuilder();
  builder.CheckOk(builder.Send(aos::CopyFlatBuffer<CameraStreamSettings>(
      &saved.message(), builder.fbb())));
  camera_.reset();
}

aos::FlatbufferDetachedBuffer<CameraStreamSettings>
TuningSession::TriedSettings() const {
  flatbuffers::FlatBufferBuilder fbb;
  fbb.ForceDefaults(true);
  if (plain_.has_value()) {
    fbb.Finish(PlainSettings(settings_, &fbb));
    const aos::FlatbufferDetachedBuffer<CameraStreamSettings> tried(
        fbb.Release());
    const aos::FlatbufferDetachedBuffer<CameraStreamSettings> saved =
        SavedSettings(*camera_);
    return MergeStreamSettings(&saved.message(), &tried.message());
  }
  const auto white_balance = CreateKayetonWhiteBalance(
      fbb, settings_.white_balance[0], settings_.white_balance[1],
      settings_.white_balance[2]);
  // Always set the matrix, even if it's the factory one.  Otherwise, the saved
  // matrix would be merged in, and the camera would use a different one than
  // this expects.
  std::vector<float> values;
  for (const auto &row : Matrix()) {
    for (double v : row) values.push_back(static_cast<float>(v));
  }
  const auto matrix = fbb.CreateVector(values);
  KayetonIspSettings::Builder k(fbb);
  if (raw_) k.add_video_type(KayetonVideoType::RAW);
  k.add_shutter_us(settings_.shutter_us);
  k.add_analog_gain(static_cast<float>(Gain(settings_.analog_gain_code)));
  k.add_white_balance(white_balance);
  k.add_srgb_white_level(static_cast<float>(settings_.white_level));
  k.add_color_matrix(matrix);
  k.add_noise_filter(static_cast<KayetonNoiseFilter>(
      std::clamp(settings_.noise_filter, 0, 2)));
  k.add_disable_sharpening(settings_.sharpness == 0);
  const auto kayeton = k.Finish();
  CameraStreamSettings::Builder builder(fbb);
  if (settings_.sharpness != 0) builder.add_sharpness(settings_.sharpness);
  builder.add_kayeton(kayeton);
  fbb.Finish(builder.Finish());
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> tried(
      fbb.Release());
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> saved =
      SavedSettings(*camera_);
  return MergeStreamSettings(&saved.message(), &tried.message());
}

void TuningSession::SendSettings() {
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> tried =
      TriedSettings();
  auto builder = cameras_.at(*camera_).settings_sender.MakeBuilder();
  // The channel only takes a few messages a second.  If this can't be sent, the
  // next tick tries again.
  if (builder.Send(aos::CopyFlatBuffer<CameraStreamSettings>(
          &tried.message(), builder.fbb())) != aos::RawSender::Error::kOk) {
    return;
  }
  send_due_ = false;
  last_sent_ = event_loop_->monotonic_now();
  // Frames only show the new gain after kSettle, so remember when it changed.
  if (settings_.analog_gain_code != sent_gain_code_) {
    sent_gain_code_ = settings_.analog_gain_code;
    gain_sent_at_ = last_sent_;
  }
  if (const std::pair<uint32_t, int> plain(settings_.shutter_us,
                                           settings_.gain);
      plain_.has_value() && plain != sent_plain_) {
    sent_plain_ = plain;
    gain_sent_at_ = last_sent_;
  }
}

void TuningSession::Changed() {
  // Wait for the next tick to send it.  That way, dragging a slider sends at
  // most one message per tick.
  send_due_ = true;
}

tuning::ColorMatrix TuningSession::Matrix() const {
  return settings_.color_matrix.value_or(kFactory);
}

std::string TuningSession::HandleCommand(const calibration::Command &command) {
  if (!camera_.has_value()) return "Not tuning";
  const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
  // A plain camera only supports some of the commands.
  if (plain_.has_value()) {
    switch (command.action()) {
      case CommandAction::SET_TUNING:
      case CommandAction::VERIFY:
      case CommandAction::SAVE_TUNING:
        break;
      case CommandAction::SOLVE_GAIN:
      case CommandAction::AUTO_TUNE: {
        if (tags_.empty()) return "No tags to set the gain from";
        gain_passes_ = kPlainGainPasses;
        return "";
      }
      case CommandAction::START:
      case CommandAction::SET_BOARD:
      case CommandAction::SET_TARGET:
      case CommandAction::SAVE_BOARD:
      case CommandAction::DELETE_BOARD:
      case CommandAction::CAPTURE:
      case CommandAction::UNDO:
      case CommandAction::DROP:
      case CommandAction::SOLVE:
      case CommandAction::SAVE:
      case CommandAction::FINISH:
      case CommandAction::CANCEL:
      case CommandAction::SET_CAMERA_ID:
      case CommandAction::SKIP_TARGET:
      case CommandAction::VALIDATE:
      case CommandAction::STOP_VALIDATING:
      case CommandAction::EXPORT_IMAGES:
      case CommandAction::SET_LENS:
      case CommandAction::SET_PRINT_SCALE:
      case CommandAction::RESET_BEST:
      case CommandAction::SAVE_FOCUS:
      case CommandAction::SET_TUNING_RAW:
      case CommandAction::SOLVE_WHITE_BALANCE:
      case CommandAction::SOLVE_WHITE_LEVEL:
      case CommandAction::FIT_COLOR:
      case CommandAction::CAPTURE_CHART:
      case CommandAction::FORGET_CHART:
      case CommandAction::MEASURE_BLACK:
      case CommandAction::FORGET_BLACK:
      case CommandAction::FLASH:
      case CommandAction::SET_PAGE_STATE:
      case CommandAction::COLLECT:
        return "This camera only has a shutter and a gain";
    }
  }
  switch (command.action()) {
    case CommandAction::SET_TUNING: {
      const calibration::TuningSettings *t = command.tuning();
      if (t == nullptr) return "SET_TUNING needs tuning";
      if (t->has_shutter_us()) {
        settings_.shutter_us = std::clamp<uint32_t>(t->shutter_us(), 50, 16000);
        if (plain_.has_value()) {
          // V4L2's exposure is in units of 100 us, so round to that.
          settings_.shutter_us =
              std::max<uint32_t>(1, (settings_.shutter_us + 50) / 100) * 100;
        }
      }
      if (t->has_gain() && plain_.has_value()) {
        settings_.gain =
            std::clamp(t->gain(), plain_->gain_min, plain_->gain_max);
        gain_passes_ = 0;
      }
      if (t->has_analog_gain_code()) {
        settings_.analog_gain_code = std::clamp(t->analog_gain_code(), 0, 63);
      }
      if (t->has_white_balance() && t->white_balance()->size() == 3) {
        for (int i = 0; i < 3; ++i) {
          settings_.white_balance[i] =
              std::clamp(t->white_balance()->Get(i), 1, 511);
        }
      }
      if (t->has_white_level()) {
        settings_.white_level = std::clamp(t->white_level(), 50.0, 8000.0);
      }
      if (t->has_color_matrix()) {
        if (t->color_matrix()->size() == 9) {
          tuning::ColorMatrix m;
          for (int i = 0; i < 9; ++i)
            m[i / 3][i % 3] = t->color_matrix()->Get(i);
          settings_.color_matrix = m;
        } else {
          settings_.color_matrix.reset();
        }
      }
      if (t->has_noise_filter()) {
        settings_.noise_filter = std::clamp(t->noise_filter(), 0, 2);
      }
      if (t->has_sharpness()) {
        settings_.sharpness = std::clamp(t->sharpness(), 0, 255);
      }
      Changed();
      return "";
    }
    case CommandAction::SET_TUNING_RAW:
      raw_ = command.raw();
      if (raw_) verify_.reset();
      Changed();
      return "";
    case CommandAction::SOLVE_GAIN: {
      std::string error = SolveGain();
      if (!error.empty()) return error;
      // Tick() solves again once the tags are measured at this gain, until it
      // stops changing.
      gain_passes_ = kGainPasses;
      return "";
    }
    case CommandAction::SOLVE_WHITE_BALANCE: {
      const std::optional<std::array<int, 3>> wb =
          tuning::SolveWhiteBalance(tags_, black_);
      if (!wb.has_value()) return "No unclipped tag white to balance on";
      settings_.white_balance = *wb;
      Changed();
      return "";
    }
    case CommandAction::SOLVE_WHITE_LEVEL: {
      if (!raw_) return "Set the white level in raw";
      // The tags were measured at tags_gain_, so scale the level to the current
      // gain.
      std::optional<double> level =
          tuning::SolveWhiteLevel(tags_, black_, settings_.white_balance, 205);
      if (!level.has_value()) return "No tags to set the white level from";
      settings_.white_level =
          *level * Gain(settings_.analog_gain_code) / tags_gain_;
      Changed();
      return "";
    }
    case CommandAction::CAPTURE_CHART:
      if (!raw_) return "Capture the chart in raw";
      look_for_chart_ = true;
      chart_deadline_ = now + kChartSearch;
      return "";
    case CommandAction::FORGET_CHART:
      chart_.reset();
      chart_capture_.reset();
      return "";
    case CommandAction::FIT_COLOR: {
      if (!chart_capture_.has_value()) return "No chart captured";
      // Predict what the camera would see of the chart with the current
      // exposure and white balance.  Then fit the matrix that maps it to the
      // chart's true colors.
      const double exposure =
          settings_.shutter_us * Gain(settings_.analog_gain_code);
      const double scale = exposure / chart_capture_->exposure;
      std::vector<std::array<double, 3>> camera, reference;
      std::vector<double> weights;
      for (int p = 0; p < 24; ++p) {
        std::array<double, 3> c;
        for (int i = 0; i < 3; ++i) {
          c[i] = chart_capture_->patches[p][i] * scale *
                 settings_.white_balance[i] / 64.0;
        }
        camera.push_back(c);
        std::array<double, 3> r;
        for (int i = 0; i < 3; ++i) {
          r[i] = tuning::SrgbDecode(tuning::kColorChecker[p][i] / 255.0);
        }
        reference.push_back(r);
        // The grays count for 4 times as much as the colors.
        weights.push_back(p >= 18 ? 4 : 1);
      }
      // Scale the brightness so that the white patch matches.
      const double k = reference[18][1] / std::max(1e-6, camera[18][1]);
      for (auto &c : camera) {
        for (double &v : c) v *= k;
      }
      settings_.color_matrix = tuning::RoundForIsp(
          tuning::FitColorMatrix(camera, reference, weights));
      Changed();
      return "";
    }
    case CommandAction::MEASURE_BLACK:
      if (!raw_) return "Measure black in raw";
      measure_black_ = true;
      last_raw_.clear();
      return "";
    case CommandAction::FORGET_BLACK:
      black_ = tuning::kDefaultBlack;
      black_measured_ = false;
      read_noise_ = 0;
      return "";
    case CommandAction::VERIFY:
      raw_ = false;
      StartVerify();
      Changed();
      return "";
    case CommandAction::AUTO_TUNE:
      if (!raw_) {
        raw_ = true;
        Changed();
      }
      auto_step_ = calibration::AutoStep::GAIN;
      auto_at_ = now + kSettle;
      return "";
    case CommandAction::SAVE_TUNING: {
      if (options_.settings_file.empty()) return "Nowhere to save";
      std::optional<aos::FlatbufferDetachedBuffer<SavedCameraSettings>> saved =
          ReadSavedCameraSettings(options_.settings_file);
      if (plain_.has_value()) {
        // Save the shutter and gain as the robot's settings.  A plain camera
        // has nothing else.
        flatbuffers::FlatBufferBuilder fbb;
        fbb.ForceDefaults(true);
        fbb.Finish(PlainSettings(settings_, &fbb));
        const aos::FlatbufferDetachedBuffer<CameraStreamSettings>
            robot_settings(fbb.Release());
        saved =
            WithRobotSettings(saved.has_value() ? &saved->message() : nullptr,
                              robot_settings.message());
        if (!WriteSavedCameraSettings(options_.settings_file,
                                      saved->message())) {
          return absl::StrCat("Couldn't write ", options_.settings_file);
        }
        saved_settings_ = settings_;
        return "";
      }
      // Save the shutter and gain as the robot's settings, because all of the
      // cameras share them.
      {
        flatbuffers::FlatBufferBuilder fbb;
        fbb.ForceDefaults(true);
        KayetonIspSettings::Builder k(fbb);
        k.add_shutter_us(settings_.shutter_us);
        k.add_analog_gain(static_cast<float>(Gain(settings_.analog_gain_code)));
        const auto kayeton = k.Finish();
        CameraStreamSettings::Builder robot(fbb);
        robot.add_kayeton(kayeton);
        fbb.Finish(robot.Finish());
        const aos::FlatbufferDetachedBuffer<CameraStreamSettings>
            robot_settings(fbb.Release());
        saved =
            WithRobotSettings(saved.has_value() ? &saved->message() : nullptr,
                              robot_settings.message());
      }
      // Replace the camera's own settings with everything else.
      {
        flatbuffers::FlatBufferBuilder fbb;
        fbb.ForceDefaults(true);
        const auto white_balance = CreateKayetonWhiteBalance(
            fbb, settings_.white_balance[0], settings_.white_balance[1],
            settings_.white_balance[2]);
        flatbuffers::Offset<flatbuffers::Vector<float>> matrix;
        if (settings_.color_matrix.has_value()) {
          std::vector<float> values;
          for (const auto &row : *settings_.color_matrix) {
            for (double v : row) values.push_back(static_cast<float>(v));
          }
          matrix = fbb.CreateVector(values);
        }
        KayetonIspSettings::Builder k(fbb);
        k.add_white_balance(white_balance);
        k.add_srgb_white_level(static_cast<float>(settings_.white_level));
        if (settings_.color_matrix.has_value()) k.add_color_matrix(matrix);
        k.add_noise_filter(
            static_cast<KayetonNoiseFilter>(settings_.noise_filter));
        k.add_disable_sharpening(settings_.sharpness == 0);
        const auto kayeton = k.Finish();
        CameraStreamSettings::Builder camera(fbb);
        if (settings_.sharpness != 0) camera.add_sharpness(settings_.sharpness);
        camera.add_kayeton(kayeton);
        fbb.Finish(camera.Finish());
        const aos::FlatbufferDetachedBuffer<CameraStreamSettings>
            camera_settings(fbb.Release());
        saved = ReplaceCameraSettings(saved->message(), *camera_,
                                      camera_settings.message());
      }
      if (!WriteSavedCameraSettings(options_.settings_file, saved->message())) {
        return absl::StrCat("Couldn't write ", options_.settings_file);
      }
      // Remember the most gain that this camera can use, so that the other
      // cameras stay under it.
      const std::optional<int> most =
          tuning::MostGainCode(tags_, black_, tags_gain_, 0.7);
      if (most.has_value()) gain_limits_[*camera_] = *most;
      saved_settings_ = settings_;
      return "";
    }
    case CommandAction::START:
    case CommandAction::SET_BOARD:
    case CommandAction::SET_TARGET:
    case CommandAction::SAVE_BOARD:
    case CommandAction::DELETE_BOARD:
    case CommandAction::CAPTURE:
    case CommandAction::UNDO:
    case CommandAction::DROP:
    case CommandAction::SOLVE:
    case CommandAction::SAVE:
    case CommandAction::FINISH:
    case CommandAction::CANCEL:
    case CommandAction::SET_CAMERA_ID:
    case CommandAction::SKIP_TARGET:
    case CommandAction::VALIDATE:
    case CommandAction::STOP_VALIDATING:
    case CommandAction::EXPORT_IMAGES:
    case CommandAction::SET_LENS:
    case CommandAction::SET_PRINT_SCALE:
    case CommandAction::RESET_BEST:
    case CommandAction::SAVE_FOCUS:
    case CommandAction::FLASH:
    case CommandAction::SET_PAGE_STATE:
    case CommandAction::COLLECT:
      return "Not a tuning command";
  }
}

std::string TuningSession::SolveGain() {
  const std::optional<int> most =
      tuning::MostGainCode(tags_, black_, tags_gain_, 0.7);
  if (!most.has_value()) return "No tags to set the gain from";
  // Stay under the limits of the other cameras, because they share the gain.
  int code = *most;
  for (const auto &[camera, limit] : gain_limits_) {
    if (camera != *camera_ && Gain(limit) < Gain(code)) {
      code = limit;
    }
  }
  if (code != settings_.analog_gain_code) {
    settings_.analog_gain_code = code;
    Changed();
  }
  return "";
}

std::string TuningSession::StepPlainGain() {
  if (tags_.empty()) return "No tags to set the gain from";
  double white = 0;
  for (const tuning::TagMeasurement &tag : tags_) {
    white = std::max(white, tag.white[0].mean);
  }
  if (std::abs(white - kPlainWhite) <= kPlainWhiteNear) return "";
  // Assume that the image is sRGB encoded, and that the brightness is
  // proportional to the gain.  That's close enough to get nearer to the target
  // with each step.  If the white is clipped, we can't tell how much too bright
  // it is, so cut the gain in half.
  const double times =
      white >= 250
          ? 0.5
          : std::clamp(tuning::SrgbDecode(kPlainWhite / 255) /
                           std::max(1e-3, tuning::SrgbDecode(white / 255)),
                       0.4, 2.5);
  int gain = std::lround(std::max(1, settings_.gain) * times);
  // Always change it by at least 1, so that this doesn't get stuck.
  gain = times > 1 ? std::max(gain, settings_.gain + 1)
                   : std::min(gain, settings_.gain - 1);
  gain = std::clamp(gain, plain_->gain_min, plain_->gain_max);
  if (gain != settings_.gain) {
    settings_.gain = gain;
    Changed();
  }
  return "";
}

void TuningSession::Tick() {
  if (!camera_.has_value()) return;
  Camera &camera = cameras_.at(*camera_);
  const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
  if (send_due_ || now - last_sent_ > std::chrono::seconds(1)) SendSettings();
  // Solve for the gain again, once the tags have been measured at the gain that
  // the last solve set.
  if (plain_.has_value()) {
    if (gain_passes_ > 0 && !send_due_ && !tags_.empty() &&
        tags_plain_ == std::pair(settings_.shutter_us, settings_.gain)) {
      const int before = settings_.gain;
      if (!StepPlainGain().empty() || settings_.gain == before) {
        gain_passes_ = 0;
      } else {
        --gain_passes_;
      }
    }
  } else if (gain_passes_ > 0 && !send_due_ && !tags_.empty() &&
             tags_gain_ == Gain(settings_.analog_gain_code)) {
    const int before = settings_.analog_gain_code;
    if (!SolveGain().empty() || settings_.analog_gain_code == before) {
      gain_passes_ = 0;
    } else {
      --gain_passes_;
    }
  }
  if (raw_) {
    if (camera.raw_fetcher.Fetch() &&
        camera.raw_fetcher->format() == ImageFormat::BAYER_GRBG10) {
      LookAtRaw(*camera.raw_fetcher);
    }
  } else {
    // While the noise timer is running, it fetches every frame.  Use the last
    // one it got, so that this doesn't skip any.  Otherwise, get the newest
    // frame.
    if (!noise_active_) camera.gray_fetcher.Fetch();
    const CameraImage *image = camera.gray_fetcher.get();
    if (image != nullptr && image->monotonic_timestamp_ns() != looked_at_ns_) {
      looked_at_ns_ = image->monotonic_timestamp_ns();
      LookAtProcessed(*image);
    }
  }
  // Run the next step of AUTO_TUNE.  Each step waits until frames show the
  // change from the last one.  The steps after the gain need tags measured at
  // the new gain.  Running them one at a time also lets the page show each one.
  if (auto_step_ != calibration::AutoStep::NONE && now >= auto_at_ &&
      !tags_.empty() &&
      (auto_step_ == calibration::AutoStep::GAIN ||
       std::abs(tags_gain_ - Gain(settings_.analog_gain_code)) < 1e-6)) {
    const auto run = [this](CommandAction action) {
      flatbuffers::FlatBufferBuilder fbb;
      calibration::Command::Builder b(fbb);
      b.add_action(action);
      fbb.Finish(b.Finish());
      HandleCommand(
          *flatbuffers::GetRoot<calibration::Command>(fbb.GetBufferPointer()));
    };
    switch (auto_step_) {
      case calibration::AutoStep::GAIN:
        // Wait here until the gain stops changing.
        if (!auto_gain_started_) {
          run(CommandAction::SOLVE_GAIN);
          auto_gain_started_ = true;
        } else if (gain_passes_ == 0) {
          auto_gain_started_ = false;
          auto_step_ = calibration::AutoStep::WHITE_BALANCE;
        }
        break;
      case calibration::AutoStep::WHITE_BALANCE:
        run(CommandAction::SOLVE_WHITE_BALANCE);
        auto_step_ = chart_capture_.has_value()
                         ? calibration::AutoStep::COLOR
                         : calibration::AutoStep::WHITE_LEVEL;
        break;
      case calibration::AutoStep::COLOR:
        run(CommandAction::FIT_COLOR);
        auto_step_ = calibration::AutoStep::WHITE_LEVEL;
        break;
      case calibration::AutoStep::WHITE_LEVEL:
        run(CommandAction::SOLVE_WHITE_LEVEL);
        auto_step_ = calibration::AutoStep::NONE;
        break;
      case calibration::AutoStep::NONE:
        break;
    }
    auto_at_ = now + kSettle;
  }
}

void TuningSession::LookAtRaw(const CameraImage &image) {
  const int cols = image.cols(), rows = image.rows();
  if (!image.has_data() ||
      image.data()->size() < static_cast<size_t>(2 * cols * rows)) {
    return;
  }
  const tuning::Bayer bayer{image.data()->data(), cols, rows};
  // Frames taken before the last gain settled may still have the old gain.
  // Don't measure tags in those.
  const bool settled =
      sent_gain_code_ >= 0 &&
      aos::monotonic_clock::time_point(std::chrono::nanoseconds(
          image.monotonic_timestamp_ns())) >= gain_sent_at_ + kSettle;

  if (measure_black_) {
    // The lens is covered, so the mean is the black level.  The noise comes
    // from the difference between two frames, which has twice the variance of
    // one frame.  Only the middle of the image is used, and every other pixel,
    // so all of them are from one channel.
    if (last_raw_.empty()) {
      last_raw_.assign(image.data()->begin(), image.data()->end());
    } else {
      const tuning::Bayer last{last_raw_.data(), cols, rows};
      double sum = 0, diff2 = 0;
      int n = 0;
      for (int y = rows / 8; y < rows * 7 / 8; y += 2) {
        for (int x = cols / 8; x < cols * 7 / 8; x += 2) {
          const int a = bayer.At(x, y), b = last.At(x, y);
          sum += a;
          diff2 += static_cast<double>(a - b) * (a - b);
          ++n;
        }
      }
      black_ = sum / n;
      read_noise_ = std::sqrt(diff2 / n / 2);
      black_measured_ = true;
      measure_black_ = false;
      last_raw_.clear();
    }
  }

  // Finding the tags takes most of the CPU time, so only do it every
  // kFindTagsEvery.  Only measure the tags in the frame that they were found
  // in, so that they are where we think they are.  Keep that measurement until
  // the next time.
  const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
  if (settled && now >= find_tags_at_) {
    const cv::Mat gray =
        tuning::HalfGray(bayer, black_, tuning::kSaturated - black_);
    found_tags_ = tuning::FindTags(gray, 2.0);
    find_tags_at_ = now + kFindTagsEvery;
    tags_gain_ = Gain(sent_gain_code_);
    tags_.clear();
    for (const tuning::Tag &tag : found_tags_) {
      tags_.push_back(tuning::MeasureTag(bayer, tag));
    }
  }
  // Add up the histograms of all of the tags' rings and borders, with 16 raw
  // values to a bin.
  histogram_ = {};
  for (const tuning::TagMeasurement &tag : tags_) {
    for (const auto *regions : {&tag.white, &tag.black}) {
      for (int c = 0; c < 4; ++c) {
        const int color = c == tuning::kR ? 0 : c == tuning::kB ? 2 : 1;
        for (int v = 0; v < tuning::kLevels; ++v) {
          histogram_[color][v / 16] += (*regions)[c].histogram[v];
        }
      }
    }
  }

  if (look_for_chart_) {
    if (event_loop_->monotonic_now() > chart_deadline_) {
      look_for_chart_ = false;
    } else {
      // settings_.white_level is for the current gain, so scale it to the gain
      // that the image was taken at.
      const cv::Mat color = tuning::HalfColor(
          bayer, black_,
          settings_.white_level * tags_gain_ / Gain(settings_.analog_gain_code),
          settings_.white_balance);
      chart_ = tuning::FindChart(color, 2.0);
      if (chart_.has_value()) {
        chart_capture_ = ChartCapture{
            .patches = tuning::MeasurePatches(bayer, *chart_, black_),
            .exposure = settings_.shutter_us * tags_gain_,
        };
        chart_shown_until_ = event_loop_->monotonic_now() + kChartShown;
        look_for_chart_ = false;
      }
    }
  }

  // Send the drawing before the preview.  camera_streamer only draws it on
  // frames that are close to it in time, as they arrive.  Making the preview
  // takes longer than that, so it would be too late.
  std::vector<std::array<cv::Point2f, 4>> rings;
  for (const tuning::TagMeasurement &tag : tags_)
    rings.push_back(tag.tag.corners);
  SendAnnotations(image.monotonic_timestamp_ns(), rings);
  SendPreview(bayer, image);
}

void TuningSession::SendPreview(const tuning::Bayer &bayer,
                                const CameraImage &image) {
  // Make the preview at full size, the same way that the ISP would.  That's
  // demosaicing, white balance, the color matrix, the white level, and then the
  // sRGB curve.
  const int cols = bayer.cols, rows = bayer.rows;
  raw16_.create(rows, cols, CV_16UC1);
  for (int y = 0; y < rows; ++y) {
    uint16_t *row = raw16_.ptr<uint16_t>(y);
    const uint8_t *in = bayer.data + 2 * static_cast<size_t>(y) * cols;
    for (int x = 0; x < cols; ++x, in += 2) row[x] = in[0] * 4 + (in[1] & 3);
  }
  // OpenCV names a Bayer pattern after the second row, starting from its second
  // pixel.  So the AR0234's GRBG is called GB.
  cv::cvtColor(raw16_, bgr16_, cv::COLOR_BayerGB2BGR);
  auto builder = cameras_.at(*camera_).preview_sender.MakeBuilder();
  uint8_t *i420;
  const auto data = builder.fbb()->CreateUninitializedVector(
      static_cast<size_t>(rows) * cols * 3 / 2, 1, &i420);
  tuning::RawToI420(bgr16_, settings_.white_balance, Matrix(),
                    settings_.white_level, black_, i420);
  flatbuffers::Offset<flatbuffers::Vector<uint8_t>> uuid;
  if (image.has_capture_uuid()) {
    uuid = builder.fbb()->CreateVector(image.capture_uuid()->data(),
                                       image.capture_uuid()->size());
  }
  CameraImage::Builder out(*builder.fbb());
  out.add_rows(rows);
  out.add_cols(cols);
  out.add_data(data);
  out.add_format(ImageFormat::YUV420);
  out.add_monotonic_timestamp_ns(image.monotonic_timestamp_ns());
  if (!uuid.IsNull()) out.add_capture_uuid(uuid);
  builder.CheckOk(builder.Send(out.Finish()));
}

void TuningSession::SendAnnotations(
    int64_t monotonic_ns, const std::vector<std::array<cv::Point2f, 4>> &tags) {
  auto it = annotation_senders_->find(*camera_);
  if (it == annotation_senders_->end()) return;
  // Both the preview and the camera's images are full size, so nothing needs to
  // be scaled.
  const float scale = 1.0f;
  const auto scaled = [&](const std::vector<cv::Point2f> &points) {
    std::vector<cv::Point2f> out;
    for (const cv::Point2f &p : points) {
      out.push_back((p + cv::Point2f(0.5f, 0.5f)) * scale -
                    cv::Point2f(0.5f, 0.5f));
    }
    return out;
  };
  // Returns `corners` scaled by `factor` around their center.
  const auto ring = [](const std::array<cv::Point2f, 4> &corners,
                       double factor) {
    cv::Point2f middle(0, 0);
    for (const cv::Point2f &c : corners) middle += c;
    middle *= 0.25f;
    std::vector<cv::Point2f> out;
    for (const cv::Point2f &c : corners) {
      out.push_back(middle + (c - middle) * static_cast<float>(factor));
    }
    return out;
  };
  const aos::monotonic_clock::time_point time{
      std::chrono::nanoseconds(monotonic_ns)};
  auto builder = it->second.MakeBuilder();
  std::vector<flatbuffers::Offset<foxglove::PointsAnnotation>> annotations;
  annotations.push_back(
      BuildPointsAnnotation(builder.fbb(), time, {}, {0.0, 0.85, 0.9, 1.0}, 6.0,
                            foxglove::PointsAnnotationType::POINTS));
  // Draw a box just outside of each tag's white ring, which is between 1.06 and
  // 1.18 times the tag's size.  On a small tag, the ring is only a few pixels
  // wide, and a line on top of it would hide what is being measured.
  // camera_streamer draws a line with the thickness t about t / 3 pixels wide.
  constexpr double kThickness = 6.0;
  constexpr double kClearPx = kThickness / 3 / 2 + 0.5;
  for (const std::array<cv::Point2f, 4> &corners : tags) {
    // Half of the mean length of the tag's sides.
    double half = 0;
    for (int i = 0; i < 4; ++i) {
      half += cv::norm(corners[i] - corners[(i + 1) % 4]) / 8;
    }
    if (half <= 0) continue;
    annotations.push_back(BuildPointsAnnotation(
        builder.fbb(), time, scaled(ring(corners, 1.18 + kClearPx / half)),
        {0.0, 0.85, 0.9, 1.0}, kThickness,
        foxglove::PointsAnnotationType::LINE_LOOP));
  }
  if (chart_.has_value() && event_loop_->monotonic_now() < chart_shown_until_) {
    for (const auto &patch : chart_->patches) {
      annotations.push_back(
          BuildPointsAnnotation(builder.fbb(), time, scaled(ring(patch, 0.4)),
                                {0.94, 0.71, 0.16, 1.0}, 2.0,
                                foxglove::PointsAnnotationType::LINE_LOOP));
    }
  }
  const auto points = builder.fbb()->CreateVector(annotations);
  foxglove::ImageAnnotations::Builder overlay(*builder.fbb());
  overlay.add_points(points);
  builder.CheckOk(builder.Send(overlay.Finish()));
}

void TuningSession::LookAtProcessed(const CameraImage &image) {
  if (!image.has_data()) return;
  const bool color = image.format() == ImageFormat::YUV420;
  if (!color && image.format() != ImageFormat::MONO8) return;
  const int cols = image.cols(), rows = image.rows();
  const cv::Mat y(rows, cols, CV_8UC1,
                  const_cast<uint8_t *>(image.data()->data()));
  // When measuring, find the tags at full size.  Otherwise, use half size,
  // which is faster.  Then the boxes reach camera_streamer while it's still
  // drawing frames from about that time.
  const bool measuring = verify_.has_value() && verify_->frames < kVerifyFrames;
  std::vector<tuning::Tag> found;
  if (measuring) {
    found = tuning::FindTags(y, 1.0);
  } else {
    // These are only for drawing the boxes, and for a plain camera's gain.  So
    // only look every kFindTagsEvery, like LookAtRaw().
    const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
    if (now >= find_tags_at_) {
      cv::Mat half;
      cv::resize(y, half, cv::Size(), 0.5, 0.5, cv::INTER_AREA);
      found_tags_ = tuning::FindTags(half, 2.0);
      find_tags_at_ = now + kFindTagsEvery;
      // Only measure a plain camera's tags once the last change has settled.
      if (plain_.has_value() &&
          aos::monotonic_clock::time_point(std::chrono::nanoseconds(
              image.monotonic_timestamp_ns())) >= gain_sent_at_ + kSettle) {
        tags_plain_ = sent_plain_;
        tags_.clear();
        for (const tuning::Tag &tag : found_tags_) {
          tags_.push_back(MeasurePlainTag(y, tag));
        }
      }
    }
    found = found_tags_;
  }
  // Draw the boxes on processed images too, like on the raw ones.
  {
    std::vector<std::array<cv::Point2f, 4>> rings;
    for (const tuning::Tag &tag : found) rings.push_back(tag.corners);
    SendAnnotations(image.monotonic_timestamp_ns(), rings);
  }
  if (!measuring) return;
  Verify &v = *verify_;
  ++v.frames;
  v.detections += found.size();
  // The camera's YUV images come from JPEG, so they're full range BT.601.
  // OpenCV's I420 conversions assume that Y goes from 16 to 235.  We only need
  // the ring's mean color, so average Y, U and V over the ring, and convert
  // that here.
  cv::Mat u, v_plane;
  if (color) {
    u = cv::Mat(rows / 2, cols / 2, CV_8UC1,
                const_cast<uint8_t *>(image.data()->data()) + rows * cols);
    v_plane = cv::Mat(
        rows / 2, cols / 2, CV_8UC1,
        const_cast<uint8_t *>(image.data()->data()) + rows * cols * 5 / 4);
  }
  double brightest = -1;
  const tuning::Tag *bright_tag = nullptr;
  for (const tuning::Tag &tag : found) {
    v.corners[tag.id].push_back(tag.corners);
    // Find the mean color of the tag's white ring.
    cv::Mat mask(rows, cols, CV_8UC1, cv::Scalar(0));
    cv::fillConvexPoly(mask, Scaled(tag, 1.18), cv::Scalar(255));
    cv::fillConvexPoly(mask, Scaled(tag, 1.06), cv::Scalar(0));
    std::array<double, 3> rgb;
    const double luma = cv::mean(y, mask)[0];
    if (color) {
      cv::Mat half_mask;
      cv::resize(mask, half_mask, u.size(), 0, 0, cv::INTER_NEAREST);
      const double cb = cv::mean(u, half_mask)[0] - 128;
      const double cr = cv::mean(v_plane, half_mask)[0] - 128;
      rgb = {luma + 1.402 * cr, luma - 0.344136 * cb - 0.714136 * cr,
             luma + 1.772 * cb};
      for (double &channel : rgb) channel = std::clamp(channel, 0.0, 255.0);
    } else {
      rgb = {luma, luma, luma};
    }
    if (luma > brightest) {
      brightest = luma;
      bright_tag = &tag;
      v.tag_white = rgb;
    }
  }
  // Measure the noise on the brightest tag.  Pick the pixels in its ring and
  // its border from the first frame that has a tag.
  if (bright_tag != nullptr && v.white_pixels.empty()) {
    cv::Point2f middle(0, 0);
    for (const cv::Point2f &c : bright_tag->corners) middle += c;
    middle *= 0.25f;
    const auto poly = [&](double factor) {
      std::vector<cv::Point2f> out;
      for (const cv::Point2f &c : bright_tag->corners) {
        out.push_back(middle + (c - middle) * static_cast<float>(factor));
      }
      return out;
    };
    const auto in_band = [&](cv::Point p, double lo, double hi) {
      return cv::pointPolygonTest(poly(hi), cv::Point2f(p), false) >= 0 &&
             cv::pointPolygonTest(poly(lo), cv::Point2f(p), false) < 0;
    };
    const cv::Rect box =
        cv::boundingRect(poly(1.18)) & cv::Rect(0, 0, cols, rows);
    for (int py = box.y; py < box.y + box.height; ++py) {
      for (int px = box.x; px < box.x + box.width; ++px) {
        if (in_band({px, py}, 1.06, 1.18)) v.white_pixels.emplace_back(px, py);
        if (in_band({px, py}, 0.78, 0.94)) v.black_pixels.emplace_back(px, py);
      }
    }
    for (auto *values : {&v.white_sum, &v.white_last, &v.white_diff2}) {
      values->assign(v.white_pixels.size(), 0);
    }
    for (auto *values : {&v.black_sum, &v.black_last, &v.black_diff2}) {
      values->assign(v.black_pixels.size(), 0);
    }
  }
}

void TuningSession::StartVerify() {
  verify_ = Verify();
  // Start from the newest frame.  NoiseTick() then reads every one after it.
  cameras_.at(*camera_).gray_fetcher.Fetch();
  noise_active_ = true;
  noise_timer_->Schedule(event_loop_->monotonic_now(),
                         std::chrono::milliseconds(10));
}

void TuningSession::NoiseTick() {
  if (!camera_.has_value() || raw_ || !verify_.has_value() ||
      verify_->noise_frames >= kNoiseFrames) {
    noise_active_ = false;
    noise_timer_->Disable();
    return;
  }
  aos::Fetcher<CameraImage> &fetcher = cameras_.at(*camera_).gray_fetcher;
  // FetchNext() crashes if the next frame is already gone, and the channel only
  // keeps 100 ms of them.  If this is falling behind, skip to the newest frame.
  if (fetcher.get() != nullptr &&
      event_loop_->monotonic_now() - fetcher.context().monotonic_event_time >
          std::chrono::milliseconds(60)) {
    if (fetcher.Fetch()) {
      verify_->follows = false;
      SampleNoise(*fetcher);
    }
  }
  while (fetcher.FetchNext()) {
    SampleNoise(*fetcher);
  }
}

void TuningSession::SampleNoise(const CameraImage &image) {
  if (!verify_.has_value() || !image.has_data()) return;
  Verify &v = *verify_;
  if (v.white_pixels.empty() || v.noise_frames >= kNoiseFrames) return;
  if (image.format() != ImageFormat::YUV420 &&
      image.format() != ImageFormat::MONO8) {
    return;
  }
  const cv::Mat y(image.rows(), image.cols(), CV_8UC1,
                  const_cast<uint8_t *>(image.data()->data()));
  // Update the sums for one set of pixels.
  const auto sample = [&](const std::vector<cv::Point> &pixels,
                          std::vector<double> *sum, std::vector<double> *last,
                          std::vector<double> *diff2) {
    for (size_t i = 0; i < pixels.size(); ++i) {
      const double value = y.at<uint8_t>(pixels[i]);
      (*sum)[i] += value;
      if (v.follows) {
        (*diff2)[i] += (value - (*last)[i]) * (value - (*last)[i]);
      }
      (*last)[i] = value;
    }
  };
  sample(v.white_pixels, &v.white_sum, &v.white_last, &v.white_diff2);
  sample(v.black_pixels, &v.black_sum, &v.black_last, &v.black_diff2);
  if (v.follows) ++v.noise_diffs;
  v.follows = true;
  ++v.noise_frames;
}

std::vector<double> TuningSession::ChartErrors() const {
  std::vector<double> errors;
  if (!chart_capture_.has_value()) return errors;
  // Predict what the camera would output for each patch, with the settings
  // being tried.  This scales it to the current exposure, and applies the white
  // balance and the matrix.
  const double exposure =
      settings_.shutter_us * Gain(settings_.analog_gain_code);
  const double scale = exposure / chart_capture_->exposure;
  const tuning::ColorMatrix m = Matrix();
  std::vector<std::array<double, 3>> out;
  for (const auto &patch : chart_capture_->patches) {
    std::array<double, 3> balanced, linear;
    for (int i = 0; i < 3; ++i) {
      balanced[i] = patch[i] * scale * settings_.white_balance[i] / 64.0;
    }
    for (int i = 0; i < 3; ++i) {
      linear[i] =
          m[i][0] * balanced[0] + m[i][1] * balanced[1] + m[i][2] * balanced[2];
    }
    out.push_back(linear);
  }
  // Scale the brightness so that the white patch matches.
  const double k = tuning::SrgbDecode(tuning::kColorChecker[18][1] / 255.0) /
                   std::max(1e-6, out[18][1]);
  for (int p = 0; p < 24; ++p) {
    std::array<double, 3> encoded, reference;
    for (int i = 0; i < 3; ++i) {
      encoded[i] = 255 * tuning::SrgbEncode(out[p][i] * k);
      reference[i] = tuning::kColorChecker[p][i];
    }
    errors.push_back(tuning::DeltaE(encoded, reference));
  }
  return errors;
}

flatbuffers::Offset<calibration::TuningStatus> TuningSession::PackStatus(
    flatbuffers::FlatBufferBuilder *fbb) const {
  std::vector<double> matrix;
  if (settings_.color_matrix.has_value()) {
    for (const auto &row : *settings_.color_matrix) {
      for (double v : row) matrix.push_back(v);
    }
  }
  const auto settings = calibration::CreateTuningSettings(
      *fbb, settings_.shutter_us, settings_.analog_gain_code,
      fbb->CreateVector(std::vector<int>(settings_.white_balance.begin(),
                                         settings_.white_balance.end())),
      settings_.white_level, fbb->CreateVector(matrix), settings_.noise_filter,
      settings_.sharpness, settings_.gain);
  const auto channels = [&](const std::array<tuning::ChannelStats, 4> &stats) {
    std::vector<flatbuffers::Offset<calibration::TuningChannel>> out;
    for (const tuning::ChannelStats &s : stats) {
      out.push_back(
          calibration::CreateTuningChannel(*fbb, s.mean, s.p999, s.saturated));
    }
    return fbb->CreateVector(out);
  };
  std::vector<flatbuffers::Offset<calibration::TuningTag>> tags;
  for (const tuning::TagMeasurement &tag : tags_) {
    std::vector<double> corners;
    for (const cv::Point2f &c : tag.tag.corners) {
      corners.push_back(c.x);
      corners.push_back(c.y);
    }
    const auto corners_offset = fbb->CreateVector(corners);
    const auto white = channels(tag.white);
    const auto black = channels(tag.black);
    tags.push_back(calibration::CreateTuningTag(
        *fbb, tag.tag.id, corners_offset, tag.side_px, white, black));
  }
  const auto tags_offset = fbb->CreateVector(tags);
  std::vector<uint32_t> histogram;
  for (const auto &color : histogram_) {
    histogram.insert(histogram.end(), color.begin(), color.end());
  }
  const auto histogram_offset = fbb->CreateVector(histogram);
  // The fraction of the sensor's range that the brightest tag's white uses, for
  // red, green and blue.
  std::vector<double> fractions = {0, 0, 0};
  for (const tuning::TagMeasurement &tag : tags_) {
    for (int c = 0; c < 4; ++c) {
      const int color = c == tuning::kR ? 0 : c == tuning::kB ? 2 : 1;
      fractions[color] = std::max(
          fractions[color], std::min(1.0, (tag.white[c].p999 - black_) /
                                              (tuning::kSaturated - black_)));
    }
  }
  const auto fractions_offset = fbb->CreateVector(fractions);
  const std::optional<int> most =
      tuning::MostGainCode(tags_, black_, tags_gain_, 0.7);
  // The lowest limit out of the other cameras, or -1 if there are none.
  int robot_most = -1;
  for (const auto &[camera, limit] : gain_limits_) {
    if (camera_.has_value() && camera == *camera_) continue;
    if (robot_most < 0 || Gain(limit) < Gain(robot_most)) robot_most = limit;
  }
  const auto errors = fbb->CreateVector(ChartErrors());
  flatbuffers::Offset<calibration::TuningVerify> verify;
  if (verify_.has_value()) {
    const Verify &v = *verify_;
    // The contrast to noise ratio is
    //
    //   (white - black) / sqrt((white_sd^2 + black_sd^2) / 2)
    //
    // white and black are means over the pixels and the frames.  white_sd and
    // black_sd are the noise of the median pixel in each.  A pixel's noise
    // comes from the differences between consecutive frames, so that slow
    // motion doesn't count.  A difference has twice the variance of one frame,
    // so sd^2 = sum(difference^2) / n / 2.
    double contrast_to_noise = 0;
    if (v.noise_diffs >= 1 && !v.white_pixels.empty() &&
        !v.black_pixels.empty()) {
      const auto stats = [&](const std::vector<double> &sum,
                             const std::vector<double> &diff2) {
        std::vector<double> sd;
        double mean = 0;
        for (size_t i = 0; i < sum.size(); ++i) {
          mean += sum[i] / v.noise_frames;
          sd.push_back(std::sqrt(diff2[i] / v.noise_diffs / 2));
        }
        std::nth_element(sd.begin(), sd.begin() + sd.size() / 2, sd.end());
        return std::make_pair(mean / sum.size(), sd[sd.size() / 2]);
      };
      const auto [white, white_sd] = stats(v.white_sum, v.white_diff2);
      const auto [black, black_sd] = stats(v.black_sum, v.black_diff2);
      const double noise =
          std::sqrt((white_sd * white_sd + black_sd * black_sd) / 2);
      if (noise > 0) contrast_to_noise = (white - black) / noise;
    }
    // Measure how much the corners jitter, in a way that ignores outliers and
    // the tag swinging.
    //
    // Subtract the tag's center from its corners, which removes its motion.
    // Then estimate the standard deviation of each corner's x and y over the
    // frames, as 1.4826 times the median absolute deviation from the median.  A
    // tag's jitter is the RMS over its 4 corners of the x and y ones combined.
    // The result is the mean over the tags.
    double jitter = 0;
    int jittered = 0;
    for (const auto &[id, frames] : v.corners) {
      if (frames.size() < 10) continue;
      double sum2 = 0;
      for (int k = 0; k < 4; ++k) {
        for (int axis = 0; axis < 2; ++axis) {
          std::vector<double> shape;
          for (const auto &corners : frames) {
            cv::Point2f middle(0, 0);
            for (const cv::Point2f &c : corners) middle += c;
            middle *= 0.25f;
            const cv::Point2f d = corners[k] - middle;
            shape.push_back(axis == 0 ? d.x : d.y);
          }
          std::vector<double> sorted = shape;
          std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2,
                           sorted.end());
          const double median = sorted[sorted.size() / 2];
          std::vector<double> deviation;
          for (double s : shape) deviation.push_back(std::abs(s - median));
          std::nth_element(deviation.begin(),
                           deviation.begin() + deviation.size() / 2,
                           deviation.end());
          const double robust = 1.4826 * deviation[deviation.size() / 2];
          sum2 += robust * robust;
        }
      }
      jitter += std::sqrt(sum2 / 4);
      ++jittered;
    }
    const auto tag_white = fbb->CreateVector(
        std::vector<double>(v.tag_white.begin(), v.tag_white.end()));
    verify = calibration::CreateTuningVerify(
        *fbb, v.frames, v.frames >= kVerifyFrames, tag_white, contrast_to_noise,
        jittered > 0 ? jitter / jittered : 0,
        v.frames > 0 ? v.detections / v.frames : 0);
  }
  calibration::TuningStatus::Builder builder(*fbb);
  builder.add_raw(raw_);
  builder.add_settings(settings);
  builder.add_black(black_);
  builder.add_black_measured(black_measured_);
  builder.add_read_noise(read_noise_);
  builder.add_tags(tags_offset);
  builder.add_histogram(histogram_offset);
  builder.add_white_fraction(fractions_offset);
  builder.add_most_gain_code(most.value_or(-1));
  builder.add_robot_most_gain_code(robot_most);
  builder.add_chart_found(look_for_chart_ ? false : chart_.has_value());
  builder.add_chart_captured(chart_capture_.has_value());
  builder.add_chart_error(errors);
  if (!verify.IsNull()) builder.add_verify(verify);
  builder.add_saved(!Unsaved());
  builder.add_auto_step(auto_step_);
  builder.add_plain(plain_.has_value());
  if (plain_.has_value()) {
    builder.add_gain_min(plain_->gain_min);
    builder.add_gain_max(plain_->gain_max);
  }
  return builder.Finish();
}

}  // namespace frc::vision
