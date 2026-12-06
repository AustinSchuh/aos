#include "frc/vision/field_side_exposure_adjuster_lib.h"

#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>

#include "absl/log/absl_log.h"

#include "aos/configuration.h"
#include "aos/flatbuffer_merge.h"
#include "aos/json_to_flatbuffer.h"
#include "frc/vision/stream_settings.h"

namespace frc::vision {

ExposureAdjuster::ExposureAdjuster(aos::EventLoop *event_loop, Options options)
    : event_loop_(event_loop),
      options_(std::move(options)),
      joystick_state_fetcher_(event_loop->MakeFetcher<JoystickState>("/frc")),
      constants_fetcher_(
          event_loop->MakeFetcher<CameraConstants>("/constants")) {
  const std::regex camera("/camera[0-9]+");
  for (const aos::Channel *channel : *event_loop->configuration()->channels()) {
    if (channel->type()->string_view() ==
            CameraStreamSettings::GetFullyQualifiedName() &&
        std::regex_match(channel->name()->str(), camera) &&
        aos::configuration::ChannelIsSendableOnNode(channel,
                                                    event_loop->node())) {
      senders_.push_back(event_loop->MakeSender<CameraStreamSettings>(
          channel->name()->string_view()));
      camera_numbers_.push_back(
          *CameraNumberOfChannel(channel->name()->string_view()));
    }
  }
  Load();

  event_loop->MakeWatcher(
      "/camera_settings", [this](const CameraStreamSettings &settings) {
        if (!settings.has_exposure_100us() && !settings.has_gain()) {
          // Back to the constants'.
          exposure_100us_.reset();
          gain_.reset();
        }
        if (settings.has_exposure_100us()) {
          exposure_100us_ = settings.exposure_100us();
        }
        if (settings.has_gain()) {
          gain_ = settings.gain();
        }
        Save();
        Send();
      });

  aos::TimerHandler *timer = event_loop->AddTimer([this]() { Send(); });
  event_loop->OnRun([this, timer]() {
    timer->Schedule(event_loop_->monotonic_now(), std::chrono::seconds(1));
  });
}

void ExposureAdjuster::Load() {
  if (options_.settings_file.empty()) {
    return;
  }
  saved_ = ReadSavedCameraSettings(options_.settings_file);
  if (!saved_.has_value()) {
    if (std::filesystem::exists(options_.settings_file)) {
      ABSL_LOG(ERROR) << "Ignoring " << options_.settings_file
                      << ", which isn't SavedCameraSettings JSON";
    }
    return;
  }
  if (const CameraStreamSettings *robot = saved_->message().robot()) {
    if (robot->has_exposure_100us()) {
      exposure_100us_ = robot->exposure_100us();
    }
    if (robot->has_gain()) {
      gain_ = robot->gain();
    }
  }
  ABSL_LOG(INFO) << "Loaded " << options_.settings_file << ": "
                 << aos::FlatbufferToJson(*saved_);
}

void ExposureAdjuster::Save() {
  // The page's exposure and gain, over whatever else the robot has saved.
  flatbuffers::FlatBufferBuilder fbb;
  fbb.ForceDefaults(true);
  CameraStreamSettings::Builder builder(fbb);
  if (exposure_100us_.has_value()) {
    builder.add_exposure_100us(*exposure_100us_);
  }
  if (gain_.has_value()) {
    builder.add_gain(*gain_);
  }
  fbb.Finish(builder.Finish());
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> page(fbb.Release());
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> rest =
      WithoutExposureAndGain(saved_.has_value() ? saved_->message().robot()
                                                : nullptr);
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> robot =
      MergeStreamSettings(&rest.message(), &page.message());
  const aos::FlatbufferDetachedBuffer<SavedCameraSettings> nothing =
      aos::JsonToFlatbuffer<SavedCameraSettings>("{}");
  saved_ = ReplaceRobotSettings(
      saved_.has_value() ? saved_->message() : nothing.message(),
      &robot.message());
  if (options_.settings_file.empty()) {
    return;
  }
  if (!WriteSavedCameraSettings(options_.settings_file, saved_->message())) {
    ABSL_LOG(ERROR) << "Failed to save " << options_.settings_file;
  }
}

const CameraStreamSettings *ExposureAdjuster::Defaults() {
  constants_fetcher_.Fetch();
  if (constants_fetcher_.get() == nullptr) {
    return nullptr;
  }
  return constants_fetcher_->default_camera_stream_settings();
}

void ExposureAdjuster::WriteWwwFile(const std::string &path,
                                    std::optional<std::string> *written,
                                    const std::string &contents) {
  if (path.empty() || *written == contents) {
    return;
  }
  *written = contents;
  std::error_code error;
  if (contents.empty()) {
    std::filesystem::remove(path, error);
    return;
  }
  std::filesystem::create_directories(std::filesystem::path(path).parent_path(),
                                      error);
  std::ofstream file(path, std::ios::trunc);
  file << contents;
  if (!file) {
    ABSL_LOG(ERROR) << "Failed to write " << path;
    written->reset();
  }
}

void ExposureAdjuster::WriteWwwFiles() {
  const bool saved = saved_.has_value() && !IsEmpty(saved_->message());
  // The robot's settings: the constants' defaults with the saved robot's over
  // them, to check in as its camera_settings_<team>-<robot>.json.
  std::string robot;
  if (saved && !IsEmpty(saved_->message().robot())) {
    robot = aos::FlatbufferToJson(
                MergeStreamSettings(Defaults(), saved_->message().robot()),
                {.multi_line = true}) +
            "\n";
  }
  WriteWwwFile(options_.www_file, &www_contents_, robot);
  // Each camera's own: the constants' with the saved over them, to check in
  // as the robot's camera_stream_settings.
  std::string cameras;
  if (saved && saved_->message().has_cameras() &&
      saved_->message().cameras()->size() > 0) {
    flatbuffers::FlatBufferBuilder fbb;
    fbb.ForceDefaults(true);
    std::vector<flatbuffers::Offset<CameraStreamSettingsOverride>> offsets;
    for (const CameraStreamSettingsOverride *camera :
         *saved_->message().cameras()) {
      const CameraStreamSettings *from_constants = nullptr;
      if (constants_fetcher_.get() != nullptr &&
          constants_fetcher_->has_camera_stream_settings()) {
        for (const CameraStreamSettingsOverride *c :
             *constants_fetcher_->camera_stream_settings()) {
          if (c->camera_number() == camera->camera_number()) {
            from_constants = c->settings();
          }
        }
      }
      const aos::FlatbufferDetachedBuffer<CameraStreamSettings> merged =
          MergeStreamSettings(from_constants, camera->settings());
      const auto settings = aos::CopyFlatBuffer(&merged.message(), &fbb);
      CameraStreamSettingsOverride::Builder builder(fbb);
      builder.add_camera_number(camera->camera_number());
      builder.add_settings(settings);
      offsets.push_back(builder.Finish());
    }
    const auto vector = fbb.CreateVector(offsets);
    CameraConstants::Builder builder(fbb);
    builder.add_camera_stream_settings(vector);
    fbb.Finish(builder.Finish());
    const aos::FlatbufferDetachedBuffer<CameraConstants> constants(
        fbb.Release());
    cameras = aos::FlatbufferToJson(constants, {.multi_line = true}) + "\n";
  }
  WriteWwwFile(options_.www_cameras_file, &www_cameras_contents_, cameras);
}

void ExposureAdjuster::Send() {
  const CameraStreamSettings *defaults = Defaults();
  std::optional<uint32_t> exposure = exposure_100us_;
  if (!exposure.has_value() && joystick_state_fetcher_.Fetch()) {
    switch (joystick_state_fetcher_->alliance()) {
      case Alliance::kRed:
        exposure = options_.red_exposure;
        break;
      case Alliance::kBlue:
        exposure = options_.blue_exposure;
        break;
      case Alliance::kInvalid:
      default:
        break;
    }
  }
  std::optional<uint32_t> gain = gain_;
  if (defaults != nullptr) {
    // The constants' otherwise, auto exposure if they have none, as
    // camera_reader starts with.
    if (!exposure.has_value()) {
      exposure = defaults->exposure_100us();
    }
    if (!gain.has_value() && defaults->has_gain()) {
      gain = defaults->gain();
    }
  }
  WriteWwwFiles();
  const bool saved = saved_.has_value() && !IsEmpty(saved_->message());
  if (!exposure.has_value() && !gain.has_value() && !saved) {
    return;
  }
  // Every field set is sent, 0 included: an exposure of 0 is auto.
  flatbuffers::FlatBufferBuilder fbb;
  fbb.ForceDefaults(true);
  CameraStreamSettings::Builder overrides_builder(fbb);
  if (exposure.has_value()) {
    overrides_builder.add_exposure_100us(*exposure);
  }
  if (gain.has_value()) {
    overrides_builder.add_gain(*gain);
  }
  fbb.Finish(overrides_builder.Finish());
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> overrides(
      fbb.Release());
  // camera_reader takes each message as the whole of the settings, so send
  // each camera all of its own: from the constants, with what's saved over
  // them, and the exposure and gain over that.  Not the exposure and gain
  // alone, or the rest (a camera's image processing settings) would go back
  // to the camera's defaults.
  for (size_t i = 0; i < senders_.size(); ++i) {
    const aos::FlatbufferDetachedBuffer<CameraStreamSettings> camera =
        SavedStreamSettingsFor(
            constants_fetcher_.get(),
            saved_.has_value() ? &saved_->message() : nullptr,
            camera_numbers_[i]);
    const aos::FlatbufferDetachedBuffer<CameraStreamSettings> merged =
        MergeStreamSettings(&camera.message(), &overrides.message());
    aos::Sender<CameraStreamSettings>::Builder builder =
        senders_[i].MakeBuilder();
    builder.CheckOk(builder.Send(aos::CopyFlatBuffer<CameraStreamSettings>(
        &merged.message(), builder.fbb())));
  }
}

}  // namespace frc::vision
