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
        const KayetonIspSettings *kayeton = settings.kayeton();
        const bool kayetons =
            kayeton != nullptr &&
            (kayeton->has_shutter_us() || kayeton->has_analog_gain());
        if (!settings.has_exposure_100us() && !settings.has_gain() &&
            !kayetons) {
          // None of them are set, so forget the saved exposure and gain.
          exposure_100us_.reset();
          gain_.reset();
          if (saved_.has_value()) {
            const aos::FlatbufferDetachedBuffer<CameraStreamSettings> rest =
                WithoutAnyExposureOrGain(saved_->message().robot());
            saved_ = ReplaceRobotSettings(saved_->message(), &rest.message());
          }
        }
        if (kayetons) {
          // A KAYETON camera's own shutter_us and analog_gain override
          // exposure_100us and gain.  Save them too, because once they are set,
          // changing the others does nothing.
          flatbuffers::FlatBufferBuilder fbb;
          KayetonIspSettings::Builder own(fbb);
          if (kayeton->has_shutter_us()) {
            own.add_shutter_us(kayeton->shutter_us());
          }
          if (kayeton->has_analog_gain()) {
            own.add_analog_gain(kayeton->analog_gain());
          }
          const auto own_offset = own.Finish();
          CameraStreamSettings::Builder robot(fbb);
          robot.add_kayeton(own_offset);
          fbb.Finish(robot.Finish());
          const aos::FlatbufferDetachedBuffer<CameraStreamSettings> over(
              fbb.Release());
          saved_ = WithRobotSettings(
              saved_.has_value() ? &saved_->message() : nullptr,
              over.message());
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
  // Merge the page's exposure and gain over the rest of the robot's saved
  // settings.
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
  // The robot's settings are the constants' defaults, with the saved ones
  // merged over them.  These get checked in as
  // camera_settings_<team>-<robot>.json.
  std::string robot;
  if (saved && !IsEmpty(saved_->message().robot())) {
    robot = aos::FlatbufferToJson(
                MergeStreamSettings(Defaults(), saved_->message().robot()),
                {.multi_line = true}) +
            "\n";
  }
  WriteWwwFile(options_.www_file, &www_contents_, robot);
  // Each camera's own settings are merged the same way.  These get checked in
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
        break;
    }
  }
  std::optional<uint32_t> gain = gain_;
  if (defaults != nullptr) {
    // Fall back to the constants.  If they don't have an exposure, this is 0,
    // which is auto exposure.  camera_reader starts with the same thing.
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
  // Send fields which are set to 0 too, because an exposure of 0 means auto
  // exposure.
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
  // camera_reader replaces all of a camera's settings with each message.  So
  // send all of the settings, not only the exposure and gain.  Otherwise, the
  // rest of them, like the image processing settings, would go back to the
  // camera's defaults.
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
