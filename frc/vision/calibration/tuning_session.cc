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

// The AR0234's factory color matrix (KayetonCamera::kFactoryColorMatrix).
constexpr tuning::ColorMatrix kFactory = {{
    {109 / 64.0, -39 / 64.0, -6 / 64.0},
    {-16 / 64.0, 92 / 64.0, -12 / 64.0},
    {-1 / 64.0, -38 / 64.0, 103 / 64.0},
}};

// How long after changing the gain the frames are at the new one.
constexpr std::chrono::milliseconds kSettle{600};
// How often to find and measure the tags while tuning: finding them is most
// of the work, and they hardly move while a camera's tuned.
constexpr std::chrono::milliseconds kFindTagsEvery{500};
// How many times more the gain is solved after SOLVE_GAIN, each from tags
// measured at the gain the last set, until it stops changing.
constexpr int kGainPasses = 4;
// Verify measures over this many frames, and the noise over the first few.
constexpr int kVerifyFrames = 200;
constexpr int kNoiseFrames = 60;
// How long to look for a chart.
constexpr std::chrono::seconds kChartSearch{5};

double Gain(int code) { return tuning::AnalogGainOfCode(code); }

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
    // Only cameras with a settings channel and raw images can be tuned.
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
TuningSession::SavedSettings() const {
  constants_->Fetch();
  const std::optional<aos::FlatbufferDetachedBuffer<SavedCameraSettings>>
      saved = options_.settings_file.empty()
                  ? std::nullopt
                  : ReadSavedCameraSettings(options_.settings_file);
  return SavedStreamSettingsFor(constants_->get(),
                                saved.has_value() ? &saved->message() : nullptr,
                                *camera_);
}

TuningSession::Settings TuningSession::SettingsOf(
    const CameraStreamSettings &s) {
  const KayetonIspSettings *k = s.kayeton();
  Settings settings;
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
  // The white level is kept as a float.
  return a.shutter_us != b.shutter_us ||
         a.analog_gain_code != b.analog_gain_code ||
         a.white_balance != b.white_balance ||
         std::abs(a.white_level - b.white_level) > 1e-4 * b.white_level ||
         a.color_matrix != b.color_matrix ||
         a.noise_filter != b.noise_filter || a.sharpness != b.sharpness;
}

void TuningSession::Start(int camera) {
  ABSL_CHECK(cameras_.contains(camera)) << camera;
  camera_ = camera;
  // From the camera's settings as they are.
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> saved =
      SavedSettings();
  settings_ = SettingsOf(saved.message());
  saved_settings_ = settings_;
  raw_ = true;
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
  found_tags_.clear();
  find_tags_at_ = aos::monotonic_clock::min_time;
  Changed();
  SendSettings();
}

void TuningSession::Stop() {
  if (!camera_.has_value()) return;
  // Back to the camera's settings as saved, processed.
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> saved =
      SavedSettings();
  auto builder = cameras_.at(*camera_).settings_sender.MakeBuilder();
  builder.CheckOk(builder.Send(aos::CopyFlatBuffer<CameraStreamSettings>(
      &saved.message(), builder.fbb())));
  camera_.reset();
}

aos::FlatbufferDetachedBuffer<CameraStreamSettings>
TuningSession::TriedSettings() const {
  flatbuffers::FlatBufferBuilder fbb;
  fbb.ForceDefaults(true);
  const auto white_balance = CreateKayetonWhiteBalance(
      fbb, settings_.white_balance[0], settings_.white_balance[1],
      settings_.white_balance[2]);
  // Always the matrix tried, the factory's if none: left out, the saved
  // settings' would fill in under it, and the camera would run a matrix the
  // session doesn't predict with.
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
      SavedSettings();
  return MergeStreamSettings(&saved.message(), &tried.message());
}

void TuningSession::SendSettings() {
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> tried =
      TriedSettings();
  auto builder = cameras_.at(*camera_).settings_sender.MakeBuilder();
  // The channel is rated for a few a second: when it's full, the next tick
  // tries again.
  if (builder.Send(aos::CopyFlatBuffer<CameraStreamSettings>(
          &tried.message(), builder.fbb())) != aos::RawSender::Error::kOk) {
    return;
  }
  send_due_ = false;
  last_sent_ = event_loop_->monotonic_now();
  if (settings_.analog_gain_code != sent_gain_code_) {
    sent_gain_code_ = settings_.analog_gain_code;
    gain_sent_at_ = last_sent_;
  }
}

void TuningSession::Changed() {
  // Sent on the next tick, so a slider dragged sends at most one a tick.
  send_due_ = true;
}

tuning::ColorMatrix TuningSession::Matrix() const {
  return settings_.color_matrix.value_or(kFactory);
}

std::string TuningSession::HandleCommand(const calibration::Command &command) {
  if (!camera_.has_value()) return "Not tuning";
  const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
  switch (command.action()) {
    case CommandAction::SET_TUNING: {
      const calibration::TuningSettings *t = command.tuning();
      if (t == nullptr) return "SET_TUNING needs tuning";
      if (t->has_shutter_us()) {
        settings_.shutter_us = std::clamp<uint32_t>(t->shutter_us(), 50, 16000);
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
      // Again once the tags are measured at it, until it stops changing.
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
      // The tags were measured at tags_gain_; the level is for the gain set.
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
        weights.push_back(p >= 18 ? 4 : 1);
      }
      // Matched in brightness at the white patch.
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
      // The robot's: its shutter and gain.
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
      // The camera's own, whole.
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
      // The most gain this camera can take, so later cameras keep under it.
      const std::optional<int> most =
          tuning::MostGainCode(tags_, black_, tags_gain_, 0.7);
      if (most.has_value()) gain_limits_[*camera_] = *most;
      saved_settings_ = settings_;
      return "";
    }
    default:
      return "Not a tuning command";
  }
}

std::string TuningSession::SolveGain() {
  const std::optional<int> most =
      tuning::MostGainCode(tags_, black_, tags_gain_, 0.7);
  if (!most.has_value()) return "No tags to set the gain from";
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

void TuningSession::Tick() {
  if (!camera_.has_value()) return;
  Camera &camera = cameras_.at(*camera_);
  const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
  if (send_due_ || now - last_sent_ > std::chrono::seconds(1)) SendSettings();
  // The gain's solves, each from tags measured at the gain the last set.
  if (gain_passes_ > 0 && !send_due_ && !tags_.empty() &&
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
    // While the noise timer reads every frame, the newest it's read; else
    // the newest.
    if (!noise_active_) camera.gray_fetcher.Fetch();
    const CameraImage *image = camera.gray_fetcher.get();
    if (image != nullptr && image->monotonic_timestamp_ns() != looked_at_ns_) {
      looked_at_ns_ = image->monotonic_timestamp_ns();
      LookAtProcessed(*image);
    }
  }
  // AUTO_TUNE, a step at a time, each once frames show the last one's change
  // (the gain needs new frames for the rest to solve from), so the page can
  // show each.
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
        // Once its solves have settled.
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
        auto_step_ = calibration::AutoStep::WHITE_LEVEL;
        break;
      case calibration::AutoStep::WHITE_LEVEL:
        run(CommandAction::SOLVE_WHITE_LEVEL);
        auto_step_ = chart_capture_.has_value() ? calibration::AutoStep::COLOR
                                                : calibration::AutoStep::NONE;
        break;
      case calibration::AutoStep::COLOR:
        run(CommandAction::FIT_COLOR);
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
  // Frames taken before the gain last sent settled were at the one before:
  // the tags keep their measurement at that gain until frames are at this.
  const bool settled =
      sent_gain_code_ >= 0 &&
      aos::monotonic_clock::time_point(
          std::chrono::nanoseconds(image.monotonic_timestamp_ns())) >=
          gain_sent_at_ + kSettle;

  if (measure_black_) {
    // Lens covered: the mean is the black, and the noise is from the
    // difference between two frames.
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

  // Finding the tags is most of the work: only now and then, and the tags
  // are measured only in the frame they were found in, so what's measured is
  // where they were.  Between, the last measurement stands.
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
  // The tags' rings and borders, together, in 64 bins per color.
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
        look_for_chart_ = false;
      }
    }
  }

  // The boxes before the picture they're for: camera_streamer draws them on
  // frames near theirs as they come, and making the picture takes longer
  // than that's near.
  std::vector<std::array<cv::Point2f, 4>> rings;
  for (const tuning::TagMeasurement &tag : tags_) rings.push_back(tag.tag.corners);
  SendAnnotations(image.monotonic_timestamp_ns(), rings);
  SendPreview(bayer, image);
}

void TuningSession::SendPreview(const tuning::Bayer &bayer,
                                const CameraImage &image) {
  // Full size, as the ISP would make it: demosaiced, white balanced, through
  // the color matrix, over the white level, sRGB encoded.
  const int cols = bayer.cols, rows = bayer.rows;
  raw16_.create(rows, cols, CV_16UC1);
  for (int y = 0; y < rows; ++y) {
    uint16_t *row = raw16_.ptr<uint16_t>(y);
    for (int x = 0; x < cols; ++x) row[x] = bayer.At(x, y);
  }
  // OpenCV names Bayer patterns by the second row's first two pixels: the
  // AR0234's GRBG is its GB.
  cv::cvtColor(raw16_, bgr16_, cv::COLOR_BayerGB2BGR);
  bgr16_.convertTo(linear_, CV_32FC3, 1.0, -black_);
  tuning::ProcessRaw(settings_.white_balance, Matrix(), settings_.white_level,
                     black_, &linear_);
  // The sRGB curve, by a table over 0 to 1.
  constexpr int kSteps = 4096;
  if (srgb_table_.empty()) {
    srgb_table_.resize(kSteps + 1);
    for (int i = 0; i <= kSteps; ++i) {
      srgb_table_[i] = static_cast<uint8_t>(std::lround(
          255 * tuning::SrgbEncode(static_cast<double>(i) / kSteps)));
    }
  }
  bgr8_.create(rows, cols, CV_8UC3);
  for (int y = 0; y < rows; ++y) {
    const float *in = linear_.ptr<float>(y);
    uint8_t *out = bgr8_.ptr<uint8_t>(y);
    for (int x = 0; x < 3 * cols; ++x) {
      const int index =
          static_cast<int>(std::clamp(in[x], 0.0f, 1.0f) * kSteps);
      out[x] = srgb_table_[index];
    }
  }
  const cv::Mat &bgr = bgr8_;
  // Full range BT.601, as the camera's JPEG frames decode, so the preview and
  // the camera's own picture look alike downstream.
  cv::Mat i420(rows * 3 / 2, cols, CV_8UC1);
  uint8_t *const y_plane = i420.data;
  uint8_t *const u_plane = y_plane + rows * cols;
  uint8_t *const v_plane = u_plane + rows * cols / 4;
  for (int py = 0; py < rows; py += 2) {
    for (int px = 0; px < cols; px += 2) {
      double b_sum = 0, g_sum = 0, r_sum = 0;
      for (int dy = 0; dy < 2; ++dy) {
        const uint8_t *in = bgr.ptr<uint8_t>(py + dy) + 3 * px;
        for (int dx = 0; dx < 2; ++dx, in += 3) {
          y_plane[(py + dy) * cols + px + dx] = static_cast<uint8_t>(
              std::lround(0.299 * in[2] + 0.587 * in[1] + 0.114 * in[0]));
          b_sum += in[0];
          g_sum += in[1];
          r_sum += in[2];
        }
      }
      const double b = b_sum / 4, g = g_sum / 4, r = r_sum / 4;
      const int at = (py / 2) * (cols / 2) + px / 2;
      u_plane[at] = static_cast<uint8_t>(std::clamp(
          std::lround(-0.168736 * r - 0.331264 * g + 0.5 * b + 128), 0L, 255L));
      v_plane[at] = static_cast<uint8_t>(std::clamp(
          std::lround(0.5 * r - 0.418688 * g - 0.081312 * b + 128), 0L, 255L));
    }
  }
  auto builder = cameras_.at(*camera_).preview_sender.MakeBuilder();
  const auto data = builder.fbb()->CreateVector(i420.data, i420.total());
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
    int64_t monotonic_ns,
    const std::vector<std::array<cv::Point2f, 4>> &tags) {
  auto it = annotation_senders_->find(*camera_);
  if (it == annotation_senders_->end()) return;
  // Drawn on the picture as sent, which is full size either way.
  const float scale = 1.0f;
  const auto scaled = [&](const std::vector<cv::Point2f> &points) {
    std::vector<cv::Point2f> out;
    for (const cv::Point2f &p : points) {
      out.push_back((p + cv::Point2f(0.5f, 0.5f)) * scale -
                    cv::Point2f(0.5f, 0.5f));
    }
    return out;
  };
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
  // Each tag's white ring, the band measured (1.06 to 1.18 of the tag), between
  // two boxes drawn just outside it: on a small tag it's only a few pixels
  // wide, so lines on its edges would cover it.  camera_streamer draws a
  // thickness t as t / 3 pixels wide.
  constexpr double kThickness = 6.0;
  constexpr double kClearPx = kThickness / 3 / 2 + 0.5;
  for (const std::array<cv::Point2f, 4> &corners : tags) {
    double half = 0;
    for (int i = 0; i < 4; ++i) {
      half += cv::norm(corners[i] - corners[(i + 1) % 4]) / 8;
    }
    if (half <= 0) continue;
    for (const double factor :
         {1.18 + kClearPx / half, 1.06 - kClearPx / half}) {
      annotations.push_back(BuildPointsAnnotation(
          builder.fbb(), time, scaled(ring(corners, factor)),
          {0.0, 0.85, 0.9, 1.0}, kThickness,
          foxglove::PointsAnnotationType::LINE_LOOP));
    }
  }
  if (chart_.has_value()) {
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
  // At full size to measure, else at half, quicker, so the boxes reach
  // camera_streamer while frames near theirs are still coming.
  const bool measuring =
      verify_.has_value() && verify_->frames < kVerifyFrames;
  std::vector<tuning::Tag> found;
  if (measuring) {
    found = tuning::FindTags(y, 1.0);
  } else {
    // Only to draw where they are: now and then, as on the raw steps.
    const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
    if (now >= find_tags_at_) {
      cv::Mat half;
      cv::resize(y, half, cv::Size(), 0.5, 0.5, cv::INTER_AREA);
      found_tags_ = tuning::FindTags(half, 2.0);
      find_tags_at_ = now + kFindTagsEvery;
    }
    found = found_tags_;
  }
  // The white band, on every processed step, as on the raw ones.
  {
    std::vector<std::array<cv::Point2f, 4>> rings;
    for (const tuning::Tag &tag : found) rings.push_back(tag.corners);
    SendAnnotations(image.monotonic_timestamp_ns(), rings);
  }
  if (!measuring) return;
  Verify &v = *verify_;
  ++v.frames;
  v.detections += found.size();
  // The camera's YUV is from JPEG: full range BT.601, which OpenCV's I420
  // conversions don't do (they take Y as 16 to 235).  Only the ring's mean
  // color is wanted, so average Y, U and V over it and convert that.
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
    // The white ring's mean color.
    cv::Mat mask(rows, cols, CV_8UC1, cv::Scalar(0));
    const auto ring = [&](double factor) {
      cv::Point2f middle(0, 0);
      for (const cv::Point2f &c : tag.corners) middle += c;
      middle *= 0.25f;
      std::vector<cv::Point> out;
      for (const cv::Point2f &c : tag.corners) {
        out.push_back(middle + (c - middle) * static_cast<float>(factor));
      }
      return out;
    };
    cv::fillConvexPoly(mask, ring(1.18), cv::Scalar(255));
    cv::fillConvexPoly(mask, ring(1.06), cv::Scalar(0));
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
  // The noise is measured on the brightest tag's ring and border, the
  // pixels taken from the first frame it's in.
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
  // From the newest frame on, every one.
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
  // FetchNext dies on a frame the channel no longer keeps (100 ms): if this
  // fell behind, start again from the newest.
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
  // Matched in brightness at the white patch.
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
      settings_.sharpness);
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
  int robot_most = -1;
  for (const auto &[camera, limit] : gain_limits_) {
    if (camera_.has_value() && camera == *camera_) continue;
    if (robot_most < 0 || Gain(limit) < Gain(robot_most)) robot_most = limit;
  }
  const auto errors = fbb->CreateVector(ChartErrors());
  flatbuffers::Offset<calibration::TuningVerify> verify;
  if (verify_.has_value()) {
    const Verify &v = *verify_;
    // Contrast over noise: the white's and black's means over time, and the
    // typical (median) pixel's noise, from its frame to frame differences
    // (each has twice a frame's variance), so slow motion doesn't count.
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
    // Robust corner jitter: each tag's shape (corners less their middle, to
    // take out the tag swinging) against its median, 1.4826 times the
    // median absolute difference, over corners and axes.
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
  return builder.Finish();
}

}  // namespace frc::vision
