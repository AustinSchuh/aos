#include "frc/vision/camera/image_logger_lib.h"

#include <chrono>
#include <filesystem>
#include <utility>

#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/str_cat.h"

#include "frc/logs/log_ledger.h"

namespace frc::vision {
namespace {

std::unique_ptr<aos::logger::MultiNodeFilesLogNamer> MakeLogNamer(
    aos::EventLoop *event_loop, std::optional<std::string> log_name,
    bool direct) {
  if (!log_name.has_value()) {
    return nullptr;
  }

  return std::make_unique<aos::logger::MultiNodeFilesLogNamer>(
      event_loop, std::make_unique<aos::logger::RenamableFileBackend>(
                      absl::StrCat(log_name.value(), "/"), direct));
}

}  // namespace

std::string LogName::MakeName() const {
  if (match_number > 0 && replay_number > 0 &&
      (match_type == frc::MatchType::kPractice ||
       match_type == frc::MatchType::kQualification ||
       match_type == frc::MatchType::kElimination)) {
    std::string match_type_string =
        (match_type == frc::MatchType::kQualification
             ? "q"
             : (match_type == frc::MatchType::kElimination ? "e" : "p"));
    std::string event_name_prepend;

    if (!event_name.empty()) {
      event_name_prepend = absl::StrCat(event_name, "-");
    }

    if (replay_number == 1) {
      return absl::StrCat(log_name, "-", event_name_prepend, match_type_string,
                          match_number, "/");
    } else {
      return absl::StrCat(log_name, "-", event_name_prepend, match_type_string,
                          match_number, "-r", replay_number, "/");
    }
  }
  return absl::StrCat(log_name, "/");
}

void LogName::Reset(std::string new_log_name) {
  match_number = -1;
  replay_number = -1;
  match_type = frc::MatchType::kNone;
  log_name = new_log_name;
  event_name = "";
}

bool LogName::Update(const frc::JoystickState &joystick_state) {
  bool update = false;
  if (joystick_state.match_number() != match_number) {
    update = true;
  }
  match_number = joystick_state.match_number();

  if (joystick_state.replay_number() != replay_number) {
    update = true;
  }
  replay_number = joystick_state.replay_number();

  if (joystick_state.match_type() != match_type &&
      (match_type == frc::MatchType::kPractice ||
       match_type == frc::MatchType::kQualification ||
       match_type == frc::MatchType::kElimination)) {
    update = true;
  }
  match_type = joystick_state.match_type();

  if (joystick_state.has_event_name() &&
      joystick_state.event_name()->string_view() != event_name) {
    event_name = joystick_state.event_name()->string_view();
    update = true;
  }

  return update;
}

ImageLogger::ImageLogger(aos::EventLoop *event_loop, Options options)
    : event_loop_(event_loop),
      options_(std::move(options)),
      filesystem_status_(
          event_loop->MakeFetcher<aos::util::FilesystemStatus>("/aos")),
      last_rotation_time_(event_loop->monotonic_now()),
      logger_(event_loop) {
  if (options_.rotate_every != 0.0) {
    logger_.set_on_logged_period([this](aos::monotonic_clock::time_point) {
      const auto now = event_loop_->monotonic_now();
      if (logging_ && now > last_rotation_time_ + std::chrono::duration<double>(
                                                      options_.rotate_every)) {
        logger_.Rotate();
        last_rotation_time_ = now;
      }
    });
  }
  event_loop_->MakeWatcher("/frc",
                           [this](const frc::JoystickState &joystick_state) {
                             HandleJoystickState(joystick_state);
                           });
}

ImageLogger::~ImageLogger() {
  // Stopped while logging, by starter for example.
  if (logging_) {
    StopLogging();
  }
}

void ImageLogger::StopLogging() {
  const std::string log_path(current_log_namer_->base_name());
  const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
  aos::CheckExpected(logger_.StopLogging(now));
  logging_ = false;
  current_log_namer_ = nullptr;

  frc::logs::LogContents contents;
  contents.seconds = std::chrono::duration<double>(now - start_time_).count();
  if (alliance_ != frc::Alliance::kInvalid) {
    contents.alliance = alliance_ == frc::Alliance::kRed ? "red" : "blue";
  }
  logger_.VisitLoggedMessageCounts(
      [&contents](const aos::Channel *channel, uint64_t count) {
        // The rest had none.
        if (count > 0) {
          contents.channels.push_back({.name = channel->name()->str(),
                                       .type = channel->type()->str(),
                                       .count = count});
        }
      });
  frc::logs::WriteFinishedLog(log_path, contents);
}

void ImageLogger::HandleJoystickState(
    const frc::JoystickState &joystick_state) {
  const auto timestamp = event_loop_->context().monotonic_event_time;
  filesystem_status_.Fetch();
  bool joystick_state_enabled = joystick_state.enabled();
  if (options_.always_log) {
    joystick_state_enabled = true;
  }

  // Store the last time we got disabled
  if (enabled_ && !joystick_state_enabled) {
    last_disable_time_ = timestamp;
  }
  enabled_ = joystick_state_enabled;

  bool enough_space = true;

  if (filesystem_status_.get() != nullptr) {
    enough_space = false;
    for (const aos::util::Filesystem *fs : *filesystem_status_->filesystems()) {
      ABSL_CHECK(fs->has_path());
      if (fs->path()->string_view() == "/") {
        if (fs->free_space() > 50ull * 1024ull * 1024ull * 1024ull) {
          enough_space = true;
        }
      }
    }
  }

  const bool should_be_logging =
      (enabled_ ||
       timestamp < last_disable_time_ +
                       std::chrono::duration<double>(options_.disabled_time)) &&
      enough_space;

  if (!logging_ && should_be_logging) {
    std::optional<std::string> log_name = options_.next_log_name();
    auto log_namer = MakeLogNamer(event_loop_, log_name, options_.direct);
    if (log_namer == nullptr) {
      return;
    }
    current_log_namer_ = log_namer.get();

    // Start logging if we just got enabled
    ABSL_LOG(INFO) << "Starting logging to " << log_namer->base_name();
    frc::logs::WriteExpectedLog(log_name.value());
    logger_.StartLogging(std::move(log_namer));
    logging_ = true;
    last_rotation_time_ = event_loop_->monotonic_now();
    start_time_ = last_rotation_time_;
    alliance_ = frc::Alliance::kInvalid;
    log_name_accumulator_.Reset(log_name.value());
  } else if (logging_ && !should_be_logging) {
    // Stop logging if we've been disabled for a non-negligible amount of
    // time
    ABSL_LOG(INFO) << "Stopping logging";
    StopLogging();
  }

  // It is pretty cheap to rename, rename if the name gets "better" than
  // before.
  if (logging_) {
    if (joystick_state.alliance() != frc::Alliance::kInvalid) {
      alliance_ = joystick_state.alliance();
    }
    if (log_name_accumulator_.Update(joystick_state)) {
      std::string new_base_name = log_name_accumulator_.MakeName();
      const std::string old_base_name(current_log_namer_->base_name());
      current_log_namer_->set_base_name(new_base_name);
      frc::logs::RenameExpectedLog(old_base_name,
                                   current_log_namer_->base_name());

      const std::filesystem::path new_path(new_base_name);
      options_.on_rename(new_path.parent_path().filename().string());
    }
  }
}

}  // namespace frc::vision
