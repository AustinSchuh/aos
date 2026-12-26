#include "frc/vision/calibration/calibration_server_lib.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>

#include "absl/log/absl_log.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgcodecs.hpp"

#include "aos/flatbuffer_merge.h"
#include "aos/json_to_flatbuffer.h"
#include "frc/vision/calibration/calibration_validator.h"
#include "frc/vision/calibration/charuco_detector.h"
#include "frc/vision/calibration/intrinsics_calibration_lib.h"
#include "frc/vision/camera/stored_camera_info.h"
#include "frc/vision/detection/camera_own_calibration.h"
#include "frc/vision/util/charuco_lib.h"
#include "frc/vision/util/vision_util_lib.h"
#include "frc/vision/util/zip_writer.h"

namespace frc::vision {
namespace {

// How much blur counts as in focus until a lens is entered, in pixels.
constexpr double kDefaultBlurPx = 2.0;

using calibration::CommandAction;
using calibration::FrameVerdict;
using calibration::SessionState;

// How long to go without an image before the verdict is NO_IMAGE.
constexpr std::chrono::seconds kImageTimeout(1);
// The resolution of the picture of the board to print.  This is about 200 dpi.
constexpr double kBoardImagePixelsPerMeter = 8000.0;

bool WriteFile(const std::filesystem::path &path, std::string_view contents) {
  std::error_code error;
  std::filesystem::create_directories(path.parent_path(), error);
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  file << contents;
  file.close();
  if (!file) {
    ABSL_LOG(ERROR) << "Failed to write " << path;
    return false;
  }
  return true;
}

// Converts pixels to hundredths of a pixel, for calibration::Residual.
int16_t Hundredths(float pixels) {
  return static_cast<int16_t>(
      std::clamp(std::lround(pixels * 100.0f), -32767l, 32767l));
}

// The width of the board's outline.  camera_streamer draws a line a third as
// wide as this, so this is 6 pixels in the image.  The page shows the video at
// about a third of its size, so a thinner line would be hard to see.
constexpr double kOutlineThickness = 18.0;
// The target's outline is wider, at 10 pixels.  It has a black edge that goes 5
// pixels past it on each side.  Without that, it's hard to see on a bright wall
// or under a light.
constexpr double kTargetThickness = 30.0;
constexpr double kTargetEdgeThickness = 60.0;
// A frame is still if its corners moved less than kStillPixels over kStillOver,
// on average.  This is a length of time, and not a number of frames.
constexpr double kStillPixels = 1.5;
constexpr std::chrono::milliseconds kStillOver{180};
// How often to look for a board that isn't in view.  That means reading markers
// over the whole image, which takes most of the processor.  The video needs the
// processor too.
constexpr std::chrono::milliseconds kSearchEvery{120};
// A view is new if its corners are at least this far from the last capture's,
// on average, in pixels.
constexpr double kNewPixels = 30.0;
// The least gain that any view needs to be captured.  A gain is the fraction
// that a view would shrink the uncertainty by.  This is low because extra
// captures only cost time.
constexpr double kMinGain = 0.005;
// A pose that's held still for this long is captured if it helps at all.  It
// may be the best that the person can do.
constexpr std::chrono::seconds kHeld{2};
// Collecting stops at this many captures, however uncertain the lens still is.
constexpr int kMaxCaptures = 500;
// The board is on the target if it covers this much of it.
constexpr double kOnTarget = 0.8;
// NextTarget() tries this many random poses, and picks the best.
constexpr int kTargetCandidates = 300;
// It then tries this many small moves of the best one, to improve it.
constexpr int kTargetRefinements = 800;
// How much more a target 1 meter from the last capture has to be worth than one
// in the same place, as a fraction.  In a replay of a real session, this halved
// how far the board was carried, for 2% more error after the same number of
// captures.
constexpr double kWalkWeight = 1.0;
// How much more a target is worth where the board hasn't been yet.  The
// uncertainty alone doesn't spread the captures over the whole image.  This is
// enough to do it.
constexpr double kNewnessWeight = 3.0;
// How much of the board has to be in the image for a target.  The rest hangs
// off the edge.  That's the only way for a flat board to reach the corners of
// the image.
constexpr double kLeastSeen = 0.6;
// Until there are this many captures, every capture picks a new target.  By
// then the lens is known well enough to keep a target until the board has been
// there, or until it's skipped.  A still pose on the way that helps is captured
// too, but it doesn't change the target.
constexpr int kSettledCaptures = 10;
// The board has been at the target if a capture covers this much of it.  The
// next target doesn't cover more than this much of the last capture, so that
// it's somewhere else.
constexpr double kBeenThere = 0.5;
// Targets are at least this many times as far as the nearest distance in focus.
// Nobody holds a board exactly.  Right at the limit, it would be too close
// about half of the time.
constexpr double kFocusRoom = 1.08;
// How many times CheckBySplitting() splits the captures.
constexpr int kSplits = 20;
// The light is bad if at least kDim corners are dimly lit, and they're at least
// kDimShare of the corners found.
//
// Corners which only have low contrast because their squares are small don't
// count.  Those are in the corners of the image, and views there tell the most
// about the lens.
constexpr int kDim = 8;
constexpr double kDimShare = 0.15;
// Until there are target_captures_, the last kTurnedFor of every kTurnEvery
// captures have the board on its side.  They're all in a row so that nobody has
// to keep turning the board.
constexpr int kTurnEvery = 24;
constexpr int kTurnedFor = 8;
// After that, the target can have the board either way up.  It changes if the
// other way is worth kWorthTurning times as much, and if there have been at
// least kLeastBetweenTurns captures since it last changed.
constexpr int kLeastBetweenTurns = 5;
constexpr double kWorthTurning = 1.1;

// Returns true if `id` is a physical camera's ID, YY-NN.
bool IsCameraId(const std::string &id) {
  static const std::regex kId("^[0-9][0-9]-[0-9][0-9]$");
  return std::regex_match(id, kId);
}

// Returns the mean distance between the corners in both `a` and `b`, in pixels.
// Returns infinity if fewer than half of `b`'s corners are in `a`.
double MeanMotion(const CharucoCapture &a, const CharucoCapture &b) {
  std::map<int, cv::Point2f> before;
  for (size_t i = 0; i < a.ids.size(); ++i) {
    before.emplace(a.ids[i], a.corners[i]);
  }
  double total = 0.0;
  size_t shared = 0;
  for (size_t i = 0; i < b.ids.size(); ++i) {
    const auto it = before.find(b.ids[i]);
    if (it == before.end()) continue;
    total += cv::norm(it->second - b.corners[i]);
    ++shared;
  }
  if (shared == 0 || 2 * shared < b.ids.size()) {
    return std::numeric_limits<double>::infinity();
  }
  return total / shared;
}

// Splits `line` into segments to draw, as pairs of points.  If `dashed`, the
// segments are 40 pixels long with gaps of 32 pixels, measured along the line.
std::vector<cv::Point2f> Segments(const std::vector<cv::Point2f> &line,
                                  bool dashed) {
  constexpr double kOn = 40.0, kOff = 32.0;
  std::vector<cv::Point2f> segments;
  // The distance along the current dash and the gap after it.
  double into = 0;
  for (size_t i = 0; i + 1 < line.size(); ++i) {
    const cv::Point2f from = line[i];
    const cv::Point2f to = line[i + 1];
    if (!dashed) {
      segments.push_back(from);
      segments.push_back(to);
      continue;
    }
    const double length = cv::norm(to - from);
    double d = 0;
    while (d < length) {
      const bool on = into < kOn;
      const double step = std::min((on ? kOn : kOn + kOff) - into, length - d);
      if (on) {
        for (const double at : {d, d + step}) {
          segments.push_back(from +
                             (to - from) * static_cast<float>(at / length));
        }
      }
      d += step;
      into += step;
      if (into >= kOn + kOff - 1e-6) into = 0;
    }
  }
  return segments;
}

}  // namespace

flatbuffers::Offset<foxglove::ImageAnnotations> BuildCalibrationAnnotations(
    flatbuffers::FlatBufferBuilder *fbb, aos::monotonic_clock::time_point time,
    const CharucoDetection &detection,
    const std::vector<std::vector<cv::Point2f>> &target, bool on_target,
    const std::vector<std::vector<cv::Point2f>> &board) {
  constexpr std::array<double, 4> kYellow = {1.0, 0.75, 0.0, 1.0};
  constexpr std::array<double, 4> kBlack = {0.0, 0.0, 0.0, 1.0};
  std::vector<flatbuffers::Offset<foxglove::PointsAnnotation>> annotations;
  // The corners have to be first, because the first annotation's timestamp is
  // used for the whole overlay.
  annotations.push_back(BuildPointsAnnotation(
      fbb, time, detection.capture.corners,
      detection.pose.has_value() ? std::array<double, 4>{0.0, 0.85, 0.9, 1.0}
                                 : std::array<double, 4>{1.0, 0.8, 0.0, 1.0},
      6.0, foxglove::PointsAnnotationType::POINTS));
  if (!detection.dim.empty()) {
    annotations.push_back(
        BuildPointsAnnotation(fbb, time, detection.dim, {1.0, 0.45, 0.1, 1.0},
                              6.0, foxglove::PointsAnnotationType::POINTS));
  }
  if (!board.empty()) {
    // Draw the board's outline the same way as the target's, so that it's easy
    // to match them up.
    annotations.push_back(BuildPointsAnnotation(
        fbb, time, board[0], {0.0, 0.85, 0.9, 1.0}, kOutlineThickness,
        foxglove::PointsAnnotationType::LINE_LOOP));
  }
  if (!target.empty()) {
    std::vector<cv::Point2f> around = target[0];
    around.push_back(around.front());
    // Draw a solid black line all the way around, and then the dashes on top.
    annotations.push_back(BuildPointsAnnotation(
        fbb, time, target[0], kBlack, kTargetEdgeThickness,
        foxglove::PointsAnnotationType::LINE_LOOP));
    annotations.push_back(BuildPointsAnnotation(
        fbb, time, Segments(around, !on_target), kYellow, kTargetThickness,
        foxglove::PointsAnnotationType::LINE_LIST));
    // The thin lines across the target show how it's tilted.
    std::vector<cv::Point2f> across;
    for (size_t i = 1; i < target.size(); ++i) {
      for (size_t k = 0; k + 1 < target[i].size(); ++k) {
        across.push_back(target[i][k]);
        across.push_back(target[i][k + 1]);
      }
    }
    annotations.push_back(
        BuildPointsAnnotation(fbb, time, across, kYellow, kOutlineThickness / 2,
                              foxglove::PointsAnnotationType::LINE_LIST));
  }
  const auto points = fbb->CreateVector(annotations);
  foxglove::ImageAnnotations::Builder builder(*fbb);
  builder.add_points(points);
  return builder.Finish();
}

// This is how a session changes state, and what runs when.
//
// SessionState is what the session is doing.  These commands change it:
//
//   START            Any state but SOLVING goes to COLLECTING, or to FOCUSING
//                    with `focus`, or to TUNING with `tune`.
//   SOLVE            COLLECTING or SOLVED goes to SOLVING.
//   VALIDATE         COLLECTING or SOLVED goes to VALIDATING.  In VALIDATING,
//                    it starts the measurements over.
//   STOP_VALIDATING  VALIDATING goes to SOLVED if the last solve had as many
//                    captures as there are now, and to COLLECTING if not.
//   FINISH, CANCEL   Any state goes to IDLE.
//
// These changes happen by themselves:
//
//   SOLVING to SOLVED      A solve of all of the captures has finished.
//   SOLVING to COLLECTING  The solve failed.
//   SOLVED to COLLECTING   The captures changed.  UNDO and DROP do this too.
//
// Views are captured in both COLLECTING and SOLVED.  Captures are also solved
// in the background in those states, so SOLVE often has little left to do.
//
// There are two timers.  Tick() runs every `period`.  It picks up finished
// work, starts more, and sends messages.  LookWhileCollecting() runs more
// often, and does the looking in COLLECTING and SOLVED.  Tick() does it in the
// other states.
//
// Commands and timers all run on the event loop's thread.  Two jobs are too
// slow for it, so each runs on its own thread with std::async:
//
//   solving_    Solve(), which solves for the lens.
//   splitting_  CheckBySplitting(), which measures how far off a solve is.
//
// Each one gets a copy of the captures and returns its result in a std::future,
// so there are no locks.  Tick() checks the futures without waiting.  The only
// member that they use is stop_splitting_, which is atomic.  It tells the split
// check to stop early.
//
// The captures can change while a job runs.  So captures_version_ counts the
// changes to them, and each job's version is what that was when its captures
// were copied.  A solve whose version is out of date is still useful, but
// another one is started after it.  A result from before session_version_ is
// from an earlier session, and is ignored.
CalibrationServer::CalibrationServer(aos::EventLoop *event_loop,
                                     Options options)
    : event_loop_(event_loop),
      options_(std::move(options)),
      status_sender_(
          event_loop_->MakeSender<calibration::Status>("/calibration")),
      session_sender_(
          event_loop_->MakeSender<calibration::Session>("/calibration")),
      constants_fetcher_(
          event_loop_->MakeFetcher<CameraConstants>("/constants")) {
  for (int camera : options_.cameras) {
    image_fetchers_.emplace(camera,
                            event_loop_->MakeFetcher<CameraImage>(
                                absl::StrCat("/camera", camera, "/gray")));
    annotation_senders_.emplace(
        camera, event_loop_->MakeSender<foxglove::ImageAnnotations>(
                    absl::StrCat("/camera", camera, "/calibration")));
    store_senders_.emplace(camera, event_loop_->MakeSender<StoreCameraInfo>(
                                       absl::StrCat("/camera", camera)));
    camera_status_fetchers_.emplace(camera,
                                    event_loop_->MakeFetcher<CameraStatus>(
                                        absl::StrCat("/camera", camera)));
  }
  tuning_.emplace(event_loop_,
                  TuningSession::Options{
                      .cameras = options_.cameras,
                      .settings_file = options_.camera_settings_file,
                  },
                  &constants_fetcher_, &annotation_senders_);
  event_loop_->MakeWatcher(
      "/calibration",
      [this](const calibration::Command &command) { HandleCommand(command); });
  timer_ = event_loop_->AddTimer([this]() { Tick(); });
  collecting_timer_ =
      event_loop_->AddTimer([this]() { LookWhileCollecting(); });
  event_loop_->OnRun([this]() {
    timer_->Schedule(event_loop_->monotonic_now(), options_.period);
    collecting_timer_->Schedule(event_loop_->monotonic_now(),
                                options_.collecting_period);
  });
  LoadStore();
  // Write the focus targets, to print from the Focus tab.
  WriteFile(std::filesystem::path(options_.www_folder) / "focus_targets.pdf",
            FocusTargetsPdf());
}

CalibrationServer::~CalibrationServer() {
  // The split check reads this to stop early.  splitting_'s destructor waits
  // for it to finish.
  stop_splitting_ = true;
  if (solving_.has_value()) {
    solving_->wait();
  }
}

void CalibrationServer::HandleCommand(const calibration::Command &command) {
  const aos::Status status = Execute(command);
  error_ = status.has_value() ? "" : std::string(status.error().message());
  if (!status.has_value()) {
    ABSL_LOG(WARNING) << calibration::EnumNameCommandAction(command.action())
                      << ": " << status.error().message();
  }
  // Send the Session first, so that the Status has its new sequence number.
  // The page fetches the Session as soon as it sees that change.  Otherwise it
  // would wait up to a second for it.
  session_dirty_ = true;
  session_now_ = true;
  MaybeSendSession();
  status_due_ = false;
  SendStatus();
}

aos::Status CalibrationServer::Execute(const calibration::Command &command) {
  // The first few checks refuse commands that don't fit what the session is
  // doing.  Then the last switch runs the command.  START is separate because
  // it's the only one that doesn't need a session.
  if (command.action() == CommandAction::START) {
    return Start(command);
  }
  if (state_ == SessionState::IDLE) {
    return aos::MakeError("No session is running");
  }
  if (command.has_session_id() &&
      command.session_id()->string_view() != session_id_) {
    return aos::MakeError(absl::StrCat("That's for session ",
                                       command.session_id()->string_view(),
                                       ", not this one, ", session_id_));
  }
  const bool solving = state_ == SessionState::SOLVING;
  const bool focusing = state_ == SessionState::FOCUSING;
  const bool tuning = state_ == SessionState::TUNING;
  // The tuning commands need TUNING, and tuning_ handles them.  While tuning,
  // almost everything else is refused.
  switch (command.action()) {
    case CommandAction::FINISH:
    case CommandAction::CANCEL:
    case CommandAction::SET_PAGE_STATE:
      break;
    case CommandAction::SET_TUNING:
    case CommandAction::SET_TUNING_RAW:
    case CommandAction::SOLVE_GAIN:
    case CommandAction::SOLVE_WHITE_BALANCE:
    case CommandAction::SOLVE_WHITE_LEVEL:
    case CommandAction::FIT_COLOR:
    case CommandAction::CAPTURE_CHART:
    case CommandAction::FORGET_CHART:
    case CommandAction::MEASURE_BLACK:
    case CommandAction::FORGET_BLACK:
    case CommandAction::VERIFY:
    case CommandAction::SAVE_TUNING:
    case CommandAction::AUTO_TUNE: {
      if (!tuning) {
        return aos::MakeError("Not tuning");
      }
      const std::string error = tuning_->HandleCommand(command);
      if (!error.empty()) {
        return aos::MakeError(error);
      }
      if (command.action() == CommandAction::SAVE_TUNING) {
        WriteStore();
      }
      return aos::Ok();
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
    case CommandAction::COLLECT:
      if (tuning) {
        return aos::MakeError("Tuning, not calibrating: finish to calibrate");
      }
      break;
  }
  // RESET_BEST and SAVE_FOCUS need FOCUSING.  While focusing, everything is
  // refused except for those and the commands that work in any session.
  switch (command.action()) {
    case CommandAction::SET_LENS:
    case CommandAction::SET_PRINT_SCALE:
    case CommandAction::SET_CAMERA_ID:
    case CommandAction::SET_PAGE_STATE:
    case CommandAction::FINISH:
    case CommandAction::CANCEL:
      break;
    case CommandAction::RESET_BEST:
    case CommandAction::SAVE_FOCUS:
      if (!focusing) {
        return aos::MakeError("Not focusing");
      }
      break;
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
    case CommandAction::SKIP_TARGET:
    case CommandAction::VALIDATE:
    case CommandAction::STOP_VALIDATING:
    case CommandAction::EXPORT_IMAGES:
    case CommandAction::SET_TUNING:
    case CommandAction::SET_TUNING_RAW:
    case CommandAction::SOLVE_GAIN:
    case CommandAction::SOLVE_WHITE_BALANCE:
    case CommandAction::SOLVE_WHITE_LEVEL:
    case CommandAction::FIT_COLOR:
    case CommandAction::CAPTURE_CHART:
    case CommandAction::FORGET_CHART:
    case CommandAction::MEASURE_BLACK:
    case CommandAction::FORGET_BLACK:
    case CommandAction::VERIFY:
    case CommandAction::SAVE_TUNING:
    case CommandAction::AUTO_TUNE:
    case CommandAction::FLASH:
    case CommandAction::COLLECT:
      if (focusing) {
        return aos::MakeError("Focusing, not calibrating: finish to calibrate");
      }
      break;
  }
  // The captures can't change while validating.
  if (state_ == SessionState::VALIDATING) {
    switch (command.action()) {
      case CommandAction::SET_BOARD:
      case CommandAction::CAPTURE:
      case CommandAction::UNDO:
      case CommandAction::DROP:
      case CommandAction::SOLVE:
        return aos::MakeError(
            "Validating: stop validating to change the captures");
      case CommandAction::START:
      case CommandAction::SET_TARGET:
      case CommandAction::SAVE_BOARD:
      case CommandAction::DELETE_BOARD:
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
      case CommandAction::SET_TUNING:
      case CommandAction::SET_TUNING_RAW:
      case CommandAction::SOLVE_GAIN:
      case CommandAction::SOLVE_WHITE_BALANCE:
      case CommandAction::SOLVE_WHITE_LEVEL:
      case CommandAction::FIT_COLOR:
      case CommandAction::CAPTURE_CHART:
      case CommandAction::FORGET_CHART:
      case CommandAction::MEASURE_BLACK:
      case CommandAction::FORGET_BLACK:
      case CommandAction::VERIFY:
      case CommandAction::SAVE_TUNING:
      case CommandAction::AUTO_TUNE:
      case CommandAction::FLASH:
      case CommandAction::SET_PAGE_STATE:
      case CommandAction::COLLECT:
        break;
    }
  }
  // The command is allowed, so run it.
  switch (command.action()) {
    case CommandAction::START:
      break;
    case CommandAction::COLLECT:
      holding_ = false;
      return aos::Ok();
    case CommandAction::SET_BOARD:
      if (!command.has_board()) {
        return aos::MakeError("No board given");
      }
      if (solving) {
        return aos::MakeError("Solving");
      }
      return UseBoard(aos::UnpackFlatbuffer(command.board()));
    case CommandAction::SET_TARGET:
      if (command.target_captures() < options_.least_to_save ||
          command.target_captures() > kMaxCaptures) {
        return aos::MakeError(absl::StrCat(
            "Aim for ", options_.least_to_save, " to ", kMaxCaptures,
            " captures, not ", command.target_captures()));
      }
      target_captures_ = command.target_captures();
      WriteStore();
      return aos::Ok();
    case CommandAction::SAVE_BOARD: {
      if (!command.has_board() || !command.has_board_name() ||
          command.board_name()->size() == 0) {
        return aos::MakeError("A board to save needs a name");
      }
      const calibration::BoardSpecT spec =
          aos::UnpackFlatbuffer(command.board());
      if (aos::Status valid = ValidateBoardSpec(spec); !valid.has_value()) {
        return valid;
      }
      const std::string name = command.board_name()->str();
      for (const NamedBoard &preset : BoardPresets()) {
        if (preset.name == name) {
          return aos::MakeError(absl::StrCat("\"", name, "\" is a preset"));
        }
      }
      std::erase_if(saved_boards_, [&](const NamedBoard &board) {
        return board.name == name;
      });
      saved_boards_.push_back({name, spec});
      WriteStore();
      return aos::Ok();
    }
    case CommandAction::DELETE_BOARD: {
      const std::string name =
          command.has_board_name() ? command.board_name()->str() : "";
      if (std::erase_if(saved_boards_, [&](const NamedBoard &board) {
            return board.name == name;
          }) == 0) {
        return aos::MakeError(
            absl::StrCat("No saved board is named \"", name, "\""));
      }
      WriteStore();
      return aos::Ok();
    }
    case CommandAction::CAPTURE:
      if (solving) {
        return aos::MakeError("Solving");
      }
      capture_next_ = true;
      return aos::Ok();
    case CommandAction::UNDO:
      if (solving) {
        return aos::MakeError("Solving");
      }
      if (captures_.empty()) {
        return aos::MakeError("No captures to undo");
      }
      captures_.pop_back();
      CapturesChanged();
      return aos::Ok();
    case CommandAction::DROP: {
      if (solving) {
        return aos::MakeError("Solving");
      }
      if (!command.has_drop()) {
        return aos::MakeError("No captures to drop");
      }
      std::vector<int> drop(command.drop()->begin(), command.drop()->end());
      std::sort(drop.begin(), drop.end(), std::greater<int>());
      drop.erase(std::unique(drop.begin(), drop.end()), drop.end());
      for (int index : drop) {
        if (index < 0 || index >= static_cast<int>(captures_.size())) {
          return aos::MakeError(absl::StrCat("No capture ", index));
        }
      }
      for (int index : drop) {
        captures_.erase(captures_.begin() + index);
      }
      CapturesChanged();
      return aos::Ok();
    }
    case CommandAction::SOLVE: {
      if (solving) {
        return aos::MakeError("Already solving");
      }
      if (static_cast<int>(captures_.size()) < options_.least_to_solve) {
        return aos::MakeError(absl::StrCat(
            "Need at least ", options_.least_to_solve, " captures to solve"));
      }
      // A background solve may already be running.  If it doesn't have all of
      // the captures, CollectSolve() starts another one after it.
      state_ = SessionState::SOLVING;
      if (!solving_.has_value()) {
        StartSolve();
      }
      return aos::Ok();
    }
    case CommandAction::SAVE:
      return Save(command.force());
    case CommandAction::FLASH:
      return Flash(command.force());
    case CommandAction::FINISH:
    case CommandAction::CANCEL:
      // vision_server stops this process soon.  Until then, stop collecting,
      // and put the camera back to its saved settings.
      if (tuning_->running()) {
        tuning_->Stop();
      }
      RestoreExposure();
      state_ = SessionState::IDLE;
      return aos::Ok();
    case CommandAction::VALIDATE:
      if (solving) {
        return aos::MakeError("Solving");
      }
      return Validate(command);
    case CommandAction::EXPORT_IMAGES:
      return ExportImages();
    case CommandAction::SET_LENS:
      if (!command.has_lens()) {
        return aos::MakeError("No lens given");
      }
      return SetLens(*command.lens());
    case CommandAction::SET_PRINT_SCALE: {
      const double a = command.print_a_mm(), b = command.print_b_mm();
      if (!(a >= 100 && a <= 200 && b >= 100 && b <= 200)) {
        return aos::MakeError(absl::StrCat(
            "A and B should measure about 150 mm, not ", a, " and ", b));
      }
      print_scale_ = PrintScale{.across = a / focus_target::kMarkMm,
                                .down = b / focus_target::kMarkMm};
      WriteStore();
      return aos::Ok();
    }
    case CommandAction::RESET_BEST:
      best_blur_.clear();
      return aos::Ok();
    case CommandAction::SAVE_FOCUS: {
      if (!command.has_focus_record()) {
        return aos::MakeError("No focus record given");
      }
      // Copy the record, and add the time if it doesn't have one.
      const calibration::FocusRecord &given = *command.focus_record();
      flatbuffers::FlatBufferBuilder fbb;
      const auto edges = given.has_edge_blur_px()
                             ? fbb.CreateVector(given.edge_blur_px()->data(),
                                                given.edge_blur_px()->size())
                             : fbb.CreateVector(std::vector<double>{});
      calibration::FocusRecord::Builder copy(fbb);
      copy.add_realtime_ns(
          given.realtime_ns() != 0
              ? given.realtime_ns()
              : event_loop_->realtime_now().time_since_epoch().count());
      copy.add_focus_m(given.focus_m());
      copy.add_blur_limit_px(given.blur_limit_px());
      copy.add_centre_blur_px(given.centre_blur_px());
      copy.add_edge_blur_px(edges);
      copy.add_near_blur_px(given.near_blur_px());
      copy.add_locked_blur_px(given.locked_blur_px());
      fbb.Finish(copy.Finish());
      aos::FlatbufferDetachedBuffer<calibration::FocusRecord> record(
          fbb.Release());
      focus_records_.insert_or_assign(camera_, std::move(record));
      WriteStore();
      return aos::Ok();
    }
    case CommandAction::SKIP_TARGET:
      if (!target_.has_value()) {
        return aos::MakeError("No target to skip");
      }
      {
        cv::Point2f center(0, 0);
        for (const cv::Point2f &corner : target_->outline) {
          center += corner * 0.25f;
        }
        skipped_.push_back(center);
      }
      NewTarget();
      if (!target_.has_value()) {
        // Every place has been skipped, so start over.
        skipped_.clear();
        NewTarget();
      }
      return aos::Ok();
    case CommandAction::STOP_VALIDATING:
      if (state_ == SessionState::VALIDATING) {
        state_ = solved_.has_value() &&
                         solved_->captures == static_cast<int>(captures_.size())
                     ? SessionState::SOLVED
                     : SessionState::COLLECTING;
      }
      return aos::Ok();
    case CommandAction::SET_PAGE_STATE: {
      // Only the page knows what this means.  The limit keeps it from growing
      // without bound.
      constexpr size_t kMaxPageState = 1024;
      const std::string_view page_state =
          command.has_page_state() ? command.page_state()->string_view() : "";
      if (page_state.size() > kMaxPageState) {
        return aos::MakeError(
            absl::StrCat("The page's state is ", page_state.size(),
                         " bytes; it may be ", kMaxPageState));
      }
      page_state_ = page_state;
      return aos::Ok();
    }
    case CommandAction::SET_CAMERA_ID: {
      const std::string camera_id =
          command.has_camera_id() ? command.camera_id()->str() : "";
      if (!IsCameraId(camera_id)) {
        return aos::MakeError(
            absl::StrCat("A camera id is YY-NN, a year and a number, not \"",
                         camera_id, "\""));
      }
      camera_id_ = camera_id;
      return aos::Ok();
    }
    // The tuning session handled these above.
    case CommandAction::SET_TUNING:
    case CommandAction::SET_TUNING_RAW:
    case CommandAction::SOLVE_GAIN:
    case CommandAction::SOLVE_WHITE_BALANCE:
    case CommandAction::SOLVE_WHITE_LEVEL:
    case CommandAction::FIT_COLOR:
    case CommandAction::CAPTURE_CHART:
    case CommandAction::FORGET_CHART:
    case CommandAction::MEASURE_BLACK:
    case CommandAction::FORGET_BLACK:
    case CommandAction::VERIFY:
    case CommandAction::SAVE_TUNING:
    case CommandAction::AUTO_TUNE:
      break;
  }
  return aos::MakeError("Unknown command");
}

aos::Status CalibrationServer::Start(const calibration::Command &command) {
  if (state_ == SessionState::SOLVING) {
    return aos::MakeError("Solving");
  }
  if (std::find(options_.cameras.begin(), options_.cameras.end(),
                command.camera()) == options_.cameras.end()) {
    return aos::MakeError(absl::StrCat("There's no camera ", command.camera()));
  }
  session_id_ =
      command.has_session_id() && command.session_id()->size() > 0
          ? command.session_id()->str()
          : absl::StrCat(
                event_loop_->realtime_now().time_since_epoch().count());
  // Clear everything from the last session.  Its camera's exposure has to be
  // restored before camera_ changes.
  RestoreExposure();
  camera_ = command.camera();
  page_state_.clear();
  captures_.clear();
  estimate_.reset();
  target_.reset();
  skipped_.clear();
  follower_.reset();
  seen_.clear();
  capture_next_ = false;
  holding_ = command.hold();
  checks_.clear();
  validations_.clear();
  next_image_ = 0;
  images_download_path_.clear();
  images_exported_ = 0;
  solved_.reset();
  flash_state_ = calibration::FlashState::NONE;
  flash_error_.clear();
  // A solve from the last session may still be running.  This makes
  // CollectSolve() ignore it.
  session_version_ = ++captures_version_;
  solved_version_ = -1;
  failed_version_ = -1;
  solve_error_.clear();
  split_check_.reset();
  stop_splitting_ = true;
  image_size_ = cv::Size();
  last_image_timestamp_ns_ = -1;
  last_image_time_ = event_loop_->monotonic_now();
  verdict_ = FrameVerdict::NO_IMAGE;

  // Find the camera's current calibration, starting with the one in /constants.
  current_.reset();
  constants_fetcher_.Fetch();
  if (constants_fetcher_.get() != nullptr &&
      constants_fetcher_->has_calibration()) {
    for (const calibration::CameraCalibration *calibration :
         *constants_fetcher_->calibration()) {
      if (calibration->has_node_name() &&
          calibration->node_name()->string_view() == options_.node_name &&
          calibration->camera_number() == camera_ &&
          calibration->has_intrinsics() &&
          calibration->intrinsics()->size() == 9) {
        flatbuffers::FlatBufferBuilder fbb;
        fbb.Finish(aos::RecursiveCopyFlatBuffer(calibration, &fbb));
        current_.emplace(fbb.Release());
      }
    }
  }
  // If the camera has a calibration in its flash, that's the one that the
  // detector uses.
  if (const auto it = camera_status_fetchers_.find(camera_);
      it != camera_status_fetchers_.end()) {
    it->second.Fetch();
    const CameraStatus *status = it->second.get();
    if (status != nullptr && status->has_kayeton() &&
        status->kayeton()->has_stored() &&
        status->kayeton()->stored()->has_calibration()) {
      const calibration::CameraCalibration &own =
          *status->kayeton()->stored()->calibration();
      if (own.has_intrinsics() && own.intrinsics()->size() == 9 &&
          own.has_dist_coeffs()) {
        current_ = current_.has_value()
                       ? WithCamerasOwn(current_->message(), own)
                       : aos::RecursiveCopyFlatBuffer(&own);
      }
    }
  }
  // The ID in the camera's flash is used over the one in /constants, because
  // it's from the camera that is plugged in now.  A different one may have been
  // here before.
  const std::string flashed = FlashedCameraId();
  camera_id_ = command.has_camera_id() && command.camera_id()->size() > 0
                   ? command.camera_id()->str()
               : !flashed.empty() ? flashed
               : current_.has_value() && current_->message().has_camera_id()
                   ? current_->message().camera_id()->str()
                   : "";
  if (command.target_captures() > 0) {
    target_captures_ =
        std::max(command.target_captures(), options_.least_to_save);
  }

  calibration::BoardSpecT board = DefaultBoard();
  if (command.has_board()) {
    board = aos::UnpackFlatbuffer(command.board());
  } else if (auto it = last_boards_.find(camera_); it != last_boards_.end()) {
    board = it->second;
  }
  state_ = SessionState::COLLECTING;
  if (aos::Status used = UseBoard(board); !used.has_value()) {
    // Use the default board instead, and return what was wrong.
    static_cast<void>(UseBoard(DefaultBoard()));
    return used;
  }
  UpdateGuess();
  WriteStore();
  if (command.tune()) {
    if (!tuning_->CanTune(camera_)) {
      state_ = SessionState::IDLE;
      return aos::MakeError(absl::StrCat(
          "Camera ", camera_,
          " can't be tuned: it has no settings or raw image channel"));
    }
    state_ = SessionState::TUNING;
    tuning_->Start(camera_, PlainCamera());
    ABSL_LOG(INFO) << "Tuning camera " << camera_ << ", session "
                   << session_id_;
    return aos::Ok();
  }
  if (command.focus()) {
    state_ = SessionState::FOCUSING;
    targets_.clear();
    best_blur_.clear();
    target_.reset();
    ABSL_LOG(INFO) << "Focusing camera " << camera_ << ", session "
                   << session_id_;
    return aos::Ok();
  }
  ABSL_LOG(INFO) << "Calibrating camera " << camera_ << " ("
                 << (camera_id_.empty() ? "unknown id" : camera_id_)
                 << ") with a " << board_ << ", session " << session_id_;
  return aos::Ok();
}

aos::Status CalibrationServer::UseBoard(const calibration::BoardSpecT &board) {
  if (aos::Status valid = ValidateBoardSpec(board); !valid.has_value()) {
    return valid;
  }
  if (!captures_.empty() && board != board_) {
    return aos::MakeError(
        "The captures are of another board: undo them to change it");
  }
  board_ = board;
  follower_.reset();
  last_boards_[camera_] = board_;
  // The estimate is of this board.  This also picks a new target.
  RebuildEstimate();

  // Draw a picture of the board, to print at its real size.
  const cv::Mat image = DrawBoard(
      board_, std::lround(board_.square_length * kBoardImagePixelsPerMeter));
  std::vector<uchar> png;
  cv::imencode(".png", image, png);
  const std::filesystem::path path =
      std::filesystem::path(options_.www_folder) / "board.png";
  if (WriteFile(path,
                std::string_view(reinterpret_cast<const char *>(png.data()),
                                 png.size()))) {
    // The version changes with the board, so that a browser doesn't show an old
    // picture.
    std::stringstream version;
    version << std::hash<std::string>()(
        absl::StrCat(board_.squares_x, "x", board_.squares_y, "/",
                     board_.square_length, "/", board_.marker_length, "/",
                     calibration::EnumNameArucoDictionary(board_.dictionary)));
    board_image_path_ =
        absl::StrCat(options_.www_path, "/board.png?v=", version.str());
  } else {
    board_image_path_.clear();
  }
  session_dirty_ = true;
  return aos::Ok();
}

void CalibrationServer::UpdateGuess() {
  if (current_.has_value() && current_->message().has_dist_coeffs()) {
    guess_ = CameraLens::FromCalibration(&current_->message());
  } else if (current_.has_value()) {
    guess_ =
        CameraLens{.camera_matrix = CameraIntrinsics(&current_->message()),
                   .dist_coeffs = cv::Mat::zeros(5, 1, CV_64F),
                   .distortion_model = calibration::DistortionModel::OPENCV};
  } else if (image_size_.width > 0) {
    guess_ = RoughGuess();
  }
  RebuildEstimate();
}

std::vector<cv::Point3f> CalibrationServer::ObjectPoints(
    const std::vector<int> &ids) const {
  const std::vector<cv::Point3f> corners = ChessboardCorners(board_);
  std::vector<cv::Point3f> object;
  for (int id : ids) {
    object.push_back(corners[id]);
  }
  return object;
}

CameraLens CalibrationServer::RoughGuess() const {
  // Don't use the camera's current calibration.  This way, every camera works
  // the same, and a bad calibration can't affect the next one.  The estimate
  // only takes about 5 captures to get close from here.
  //
  // Use the lens's focal length if it was entered.  The distance to the board
  // depends on it, and that decides if the board is in focus.  Otherwise, this
  // is about 66 degrees across.
  double f = image_size_.width * 0.87;
  if (const auto it = lenses_.find(camera_); it != lenses_.end() &&
                                             it->second.focal_length_mm > 0 &&
                                             it->second.pixel_pitch_um > 0) {
    f = it->second.focal_length_mm / (it->second.pixel_pitch_um / 1000.0);
  }
  return CameraLens{
      .camera_matrix = (cv::Mat_<double>(3, 3) << f, 0, image_size_.width / 2.0,
                        0, f, image_size_.height / 2.0, 0, 0, 1),
      .dist_coeffs = cv::Mat::zeros(4, 1, CV_64F),
      .distortion_model = calibration::DistortionModel::KANNALA_BRANDT};
}

void CalibrationServer::RebuildEstimate() {
  if (image_size_.width <= 0) {
    estimate_.reset();
    target_.reset();
    return;
  }
  // Start from the last estimate if there is one, because it converges faster.
  const CameraLens guess = RoughGuess();
  const CameraLens seed = estimate_.has_value() ? estimate_->lens() : guess;
  estimate_.emplace(board_, guess, image_size_);
  std::vector<std::pair<std::vector<cv::Point3f>, std::vector<cv::Point2f>>>
      views;
  for (const StoredCapture &capture : captures_) {
    views.emplace_back(ObjectPoints(capture.capture.ids),
                       capture.capture.corners);
  }
  estimate_->Reset(views, seed);
  NewTarget();
}

std::optional<FocusRange> CalibrationServer::Focus() const {
  const auto it = lenses_.find(camera_);
  if (it == lenses_.end()) {
    return std::nullopt;
  }
  return InFocus(it->second.focal_length_mm, it->second.f_number,
                 it->second.pixel_pitch_um, it->second.blur_px,
                 it->second.focus_m);
}

aos::Status CalibrationServer::SetLens(const calibration::LensSpec &lens) {
  const auto check = [](double value, double low, double high,
                        std::string_view what) -> aos::Status {
    if (!(value >= low && value <= high)) {
      return aos::MakeError(
          absl::StrCat(what, " must be ", low, " to ", high, ", not ", value));
    }
    return aos::Ok();
  };
  for (const aos::Status &status :
       {check(lens.f_number(), 0.5, 32, "The f-number"),
        check(lens.focal_length_mm(), 0.5, 100, "The focal length, mm,"),
        check(lens.pixel_pitch_um(), 0.5, 20, "The pixel pitch, um,"),
        check(lens.blur_px(), 0.5, 10, "The blur, px,"),
        check(lens.focus_m(), 0, 1000, "The focus, m,")}) {
    if (!status.has_value()) {
      return status;
    }
  }
  lenses_[camera_] = aos::UnpackFlatbuffer(&lens);
  WriteStore();
  // The focal length gives a better guess, and the focus limits how near the
  // targets can be.
  UpdateGuess();
  return aos::Ok();
}

void CalibrationServer::NewTarget() {
  if (!estimate_.has_value() || state_ == SessionState::IDLE) {
    target_.reset();
    return;
  }
  const int captures = captures_.size();
  // Find where the board was in the last capture.  The next target should be
  // close to there, but shouldn't cover it.
  std::optional<cv::Vec3d> from;
  std::optional<std::array<cv::Point2f, 4>> last;
  if (!captures_.empty()) {
    const StoredCapture &capture = captures_.back();
    from = BoardMiddle(board_, capture.rvec, capture.tvec);
    const std::array<cv::Point3f, 4> outline = BoardOutline(board_);
    const std::vector<cv::Point2f> drawn = estimate_->lens().Project(
        std::vector<cv::Point3f>(outline.begin(), outline.end()), capture.rvec,
        capture.tvec);
    last = {drawn[0], drawn[1], drawn[2], drawn[3]};
  }
  const std::optional<FocusRange> focus = Focus();
  // Leave some room past the nearest distance in focus.  If the range in focus
  // is too short for that, use the middle of it.
  const double nearest = focus.has_value()
                             ? std::min(kFocusRoom * focus->near_m,
                                        (focus->near_m + focus->far_m) / 2)
                             : 0.0;
  const auto next = [&](bool on_its_side) {
    return NextTarget(
        *estimate_, board_,
        {.candidates = kTargetCandidates,
         .refinements = kTargetRefinements,
         .objective = Objective(),
         .min_distance = nearest,
         .max_distance = focus.has_value()
                             ? focus->far_m
                             : std::numeric_limits<double>::infinity(),
         .least_seen = kLeastSeen,
         .on_its_side = on_its_side,
         .newness_weight = kNewnessWeight,
         .avoid = skipped_,
         .from = from,
         .walk_weight = kWalkWeight,
         .last = last,
         .most_overlap = kBeenThere},
        &random_);
  };
  // Decide which way up the target has the board.  See kTurnEvery and
  // kLeastBetweenTurns.
  const bool was_on_its_side = on_its_side_;
  if (captures < target_captures_) {
    on_its_side_ = captures % kTurnEvery >= kTurnEvery - kTurnedFor;
    target_ = next(on_its_side_);
  } else {
    target_ = next(on_its_side_);
    if (captures >= turned_at_ + kLeastBetweenTurns) {
      const std::optional<BoardTarget> other = next(!on_its_side_);
      if (other.has_value() && (!target_.has_value() ||
                                other->gain > kWorthTurning * target_->gain)) {
        on_its_side_ = !on_its_side_;
        target_ = other;
      }
    }
  }
  if (on_its_side_ != was_on_its_side) turned_at_ = captures;
  on_target_ = 0.0;
  tilt_.reset();
}

double CalibrationServer::LeastGain() const {
  // With only a few captures, the lens isn't known well enough to say what a
  // pose is worth.
  if (!target_.has_value() ||
      static_cast<int>(captures_.size()) < kSettledCaptures) {
    return kMinGain;
  }
  return std::max(kMinGain, options_.least_of_target * target_->gain);
}

LensEstimate::Objective CalibrationServer::Objective() const {
  return static_cast<int>(captures_.size()) >= target_captures_
             ? LensEstimate::Objective::kWorst
             : LensEstimate::Objective::kMean;
}

std::string CalibrationServer::FlashedCameraId() {
  const auto it = camera_status_fetchers_.find(camera_);
  if (it == camera_status_fetchers_.end()) return "";
  it->second.Fetch();
  const CameraStatus *status = it->second.get();
  if (status == nullptr || !status->has_kayeton() ||
      !status->kayeton()->has_stored() ||
      !status->kayeton()->stored()->has_camera_id()) {
    return "";
  }
  const std::string id = status->kayeton()->stored()->camera_id()->str();
  return IsCameraId(id) ? id : "";
}

bool CalibrationServer::BadLight() const {
  return dim_ >= kDim && dim_ >= kDimShare * std::max(corners_, dim_);
}

void CalibrationServer::Tick() {
  ++ticks_;
  CheckFlash();
  CollectSolve();
  MaybeSolve();
  CheckSplits();
  if (state_ == SessionState::TUNING) {
    tuning_->Tick();
  } else if (state_ != SessionState::IDLE && !Collecting()) {
    LookAtNewest();
  }
  // Send the Session first, so that the Status has its new sequence number.
  MaybeSendSession();
  // Send a Status on every other tick.  While collecting, LookWhileCollecting()
  // does that instead.
  if ((ticks_ % 2 == 0 && !Collecting()) || status_due_) {
    status_due_ = false;
    SendStatus();
  }
}

bool CalibrationServer::Collecting() const {
  return state_ == SessionState::COLLECTING || state_ == SessionState::SOLVED;
}

void CalibrationServer::LookAtNewest() {
  aos::Fetcher<CameraImage> &fetcher = image_fetchers_.at(camera_);
  if (fetcher.Fetch() &&
      fetcher->monotonic_timestamp_ns() != last_image_timestamp_ns_) {
    last_image_timestamp_ns_ = fetcher->monotonic_timestamp_ns();
    last_image_time_ = event_loop_->monotonic_now();
    LookAtImage(*fetcher);
  } else if (event_loop_->monotonic_now() - last_image_time_ > kImageTimeout) {
    verdict_ = FrameVerdict::NO_IMAGE;
    corners_ = 0;
    dim_ = 0;
  }
}

void CalibrationServer::LookWhileCollecting() {
  const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
  if (!Collecting() ||
      (corners_ < kMinCharucoCorners && now < looked_at_ + kSearchEvery)) {
    return;
  }
  looked_at_ = now;
  LookAtNewest();
  status_due_ = false;
  SendStatus();
}

void CalibrationServer::LookAtImage(const CameraImage &image) {
  // While focusing, this only measures the focus targets.  Otherwise it has
  // these stages:
  //
  //   1. Find the board, and check if it's being held still.
  //   2. Work out what capturing this view is worth, and compare the board's
  //      pose to the target.
  //   3. Draw the overlay.
  //   4. Set verdict_, and return unless the view should be captured.
  //   5. Capture the view, and update the target.
  // A YUV420 image starts with its Y plane, which is the gray image.
  if ((image.format() != ImageFormat::MONO8 &&
       image.format() != ImageFormat::YUV420) ||
      !image.has_data()) {
    verdict_ = FrameVerdict::NO_IMAGE;
    return;
  }
  if (image_size_ != cv::Size(image.cols(), image.rows())) {
    image_size_ = cv::Size(image.cols(), image.rows());
    UpdateGuess();
    session_dirty_ = true;
    session_now_ = true;
  }
  if (guess_.camera_matrix.empty()) {
    return;
  }
  const cv::Mat gray(image.rows(), image.cols(), CV_8UC1,
                     const_cast<uint8_t *>(image.data()->data()));
  if (state_ == SessionState::FOCUSING) {
    LookForFocus(gray,
                 aos::monotonic_clock::time_point(
                     std::chrono::nanoseconds(image.monotonic_timestamp_ns())));
    verdict_ = FrameVerdict::NOT_COLLECTING;
    return;
  }
  // Find the board.  The latest estimate of the lens gives the best pose.
  if (!follower_.has_value()) follower_.emplace(board_);
  const CharucoDetection detection =
      follower_->Look(gray, estimate_.has_value() ? estimate_->lens() : guess_);
  corners_ = detection.capture.ids.size();
  dim_ = detection.dim.size();
  LightBoard(gray, detection);

  // Check if the board is still, by how far its corners moved since kStillOver
  // ago.  seen_ keeps one frame that is at least that old, to compare to.  This
  // is in pixels, so it doesn't need the lens.
  const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
  while (seen_.size() > 1 && now - seen_[1].time >= kStillOver) {
    seen_.pop_front();
  }
  motion_px_ = seen_.empty()
                   ? std::numeric_limits<double>::infinity()
                   : MeanMotion(seen_.front().capture, detection.capture);
  const bool was_still = still_;
  still_ = !seen_.empty() && now - seen_.front().time >= kStillOver &&
           motion_px_ < kStillPixels;
  if (still_ && !was_still) still_since_ = event_loop_->monotonic_now();
  seen_.push_back({now, detection.capture});

  // Work out how much capturing this view would help, and where the board is
  // compared to the target.
  view_gain_ = std::numeric_limits<double>::quiet_NaN();
  board_outline_.reset();
  on_target_ = 0.0;
  tilt_.reset();
  nearest_m_ = std::numeric_limits<double>::quiet_NaN();
  farthest_m_ = std::numeric_limits<double>::quiet_NaN();
  std::vector<cv::Point3f> object;
  if (estimate_.has_value() && detection.pose.has_value() &&
      corners_ >= kMinCharucoCorners) {
    object = ObjectPoints(detection.capture.ids);
    view_gain_ = estimate_->Gain(object, detection.pose->rvec,
                                 detection.pose->tvec, Objective());
    const std::array<cv::Point3f, 4> outline = BoardOutline(board_);
    const std::vector<cv::Point2f> drawn = estimate_->lens().Project(
        std::vector<cv::Point3f>(outline.begin(), outline.end()),
        detection.pose->rvec, detection.pose->tvec);
    board_outline_ = {drawn[0], drawn[1], drawn[2], drawn[3]};
    // Only use the corners that were found, since only they have to be in
    // focus.  If the board hangs off the image's edge, the rest of it may well
    // not be.
    nearest_m_ =
        NearestDistance(object, detection.pose->rvec, detection.pose->tvec);
    farthest_m_ =
        FarthestDistance(object, detection.pose->rvec, detection.pose->tvec);
    if (target_.has_value()) {
      on_target_ = IntersectionOverUnion(*board_outline_, target_->outline);
      tilt_ = TiltBetween(detection.pose->rvec, target_->rvec);
      turn_ = TurnBetween(detection.pose->rvec, target_->rvec);
      const cv::Vec3d middle =
          BoardMiddle(board_, detection.pose->rvec, detection.pose->tvec);
      const double distance = cv::norm(middle);
      away_m_ = distance -
                cv::norm(BoardMiddle(board_, target_->rvec, target_->tvec));
      sharp_from_m_.reset();
      if (const std::optional<FocusRange> focus = Focus();
          focus.has_value() && middle[2] > 0) {
        // If the board moves straight away from the camera, its depth changes
        // by only middle[2] / distance as much as its distance does.  So a
        // board off to the side has to move farther to get into focus.
        sharp_from_m_ =
            away_m_ + (focus->near_m - nearest_m_) * distance / middle[2];
      }
    }
  }

  // Draw the overlay.
  {
    const bool collecting = !holding_ && (state_ == SessionState::COLLECTING ||
                                          state_ == SessionState::SOLVED);
    auto builder = annotation_senders_.at(camera_).MakeBuilder();
    builder.CheckOk(builder.Send(BuildCalibrationAnnotations(
        builder.fbb(),
        aos::monotonic_clock::time_point(
            std::chrono::nanoseconds(image.monotonic_timestamp_ns())),
        detection,
        // Project these again, because the lens estimate may have changed.
        collecting && target_.has_value()
            ? ProjectBoardLines(estimate_->lens(), board_, target_->rvec,
                                target_->tvec)
            : std::vector<std::vector<cv::Point2f>>(),
        on_target_ >= kOnTarget,
        collecting && board_outline_.has_value()
            ? ProjectBoardLines(estimate_->lens(), board_, detection.pose->rvec,
                                detection.pose->tvec)
            : std::vector<std::vector<cv::Point2f>>())));
  }

  // Decide what to do with this view, and say why in verdict_.
  if (state_ == SessionState::VALIDATING) {
    Measure(gray, detection);
  }
  if (state_ == SessionState::SOLVING) {
    verdict_ = FrameVerdict::NOT_COLLECTING;
    return;
  }
  if (holding_) {
    verdict_ = FrameVerdict::NOT_COLLECTING;
    return;
  }
  if (corners_ < kMinCharucoCorners) {
    verdict_ = FrameVerdict::TOO_FEW_CORNERS;
    return;
  }
  if (!detection.pose.has_value() || object.empty()) {
    verdict_ = FrameVerdict::NO_POSE;
    return;
  }
  if (state_ == SessionState::VALIDATING) {
    verdict_ = FrameVerdict::NOT_COLLECTING;
    return;
  }
  // The corners are blurred outside of the range in focus.
  if (const std::optional<FocusRange> focus = Focus();
      !capture_next_ && focus.has_value()) {
    if (nearest_m_ < focus->near_m) {
      verdict_ = FrameVerdict::TOO_CLOSE;
      return;
    }
    if (farthest_m_ > focus->far_m) {
      verdict_ = FrameVerdict::TOO_FAR;
      return;
    }
  }
  // The view has to be different from the last capture.
  const bool fresh =
      captures_.empty() ||
      MeanMotion(captures_.back().capture, detection.capture) > kNewPixels;
  // Reaching target_captures_ and good_px doesn't stop collecting.  Whoever is
  // holding the board decides when to stop.
  const bool reached = static_cast<int>(captures_.size()) >= kMaxCaptures;
  // Views that help are still captured in SOLVED, and that starts collecting
  // again.  It's needed when Save() refuses a solve because there are too few
  // captures in the corners of the image.
  const bool wanted =
      ((state_ == SessionState::COLLECTING || state_ == SessionState::SOLVED) &&
       !reached && still_ && fresh &&
       // A view on the target always helps, even if the mean over the image
       // hardly shows it.
       (view_gain_ >= LeastGain() || on_target_ >= kOnTarget ||
        // Otherwise, take a pose that is held for a while.  It may be as near
        // to the target as the person can get.
        ((view_gain_ >= kMinGain || on_target_ >= kBeenThere) &&
         event_loop_->monotonic_now() >= still_since_ + kHeld)));
  const bool capture = capture_next_ || (wanted && !BadLight());
  if (!capture) {
    verdict_ = reached   ? FrameVerdict::TARGET_REACHED
               : wanted  ? FrameVerdict::BAD_LIGHT
               : !still_ ? FrameVerdict::HOLD_STILL
                         : FrameVerdict::MOVE_TO_NEW_POSE;
    return;
  }
  capture_next_ = false;
  // Save the image, for CornerMatcher::Refine to use, and for calibrating
  // offline with calibrate_images.
  std::string image_file;
  std::vector<uchar> png;
  if (cv::imencode(".png", gray, png)) {
    const std::filesystem::path path =
        SessionFolder() / absl::StrFormat("frame_%04d.png", next_image_++);
    if (WriteFile(path,
                  std::string_view(reinterpret_cast<const char *>(png.data()),
                                   png.size()))) {
      image_file = path;
    }
  }
  captures_.push_back({.monotonic_timestamp_ns = image.monotonic_timestamp_ns(),
                       .capture = detection.capture,
                       .rvec = detection.pose->rvec,
                       .tvec = detection.pose->tvec,
                       .image_file = image_file,
                       .matched = std::nullopt,
                       .matched_with = {}});
  estimate_->Add(object, detection.capture.corners);
  captures_.back().uncertainty_px = estimate_->MeanUncertainty();
  ++captures_version_;
  // Keep the target if the board hasn't been there yet.  See kSettledCaptures.
  if (target_.has_value() &&
      on_target_<kBeenThere &&static_cast<int>(captures_.size())>
          kSettledCaptures) {
    // The target's pose is the same, but where it is in the image and what it's
    // worth depend on the lens estimate, which just changed.
    const std::array<cv::Point3f, 4> outline = BoardOutline(board_);
    const std::vector<cv::Point2f> drawn = estimate_->lens().Project(
        std::vector<cv::Point3f>(outline.begin(), outline.end()), target_->rvec,
        target_->tvec);
    target_->outline = {drawn[0], drawn[1], drawn[2], drawn[3]};
    target_->gain = TargetGain(*estimate_, board_, *target_, Objective());
  } else {
    NewTarget();
  }
  verdict_ = FrameVerdict::CAPTURED;
  if (state_ == SessionState::SOLVED) {
    state_ = SessionState::COLLECTING;
  }
  session_dirty_ = true;
}

std::optional<TuningSession::Plain> CalibrationServer::PlainCamera() {
  aos::Fetcher<CameraStatus> &status = camera_status_fetchers_.at(camera_);
  status.Fetch();
  if (status.get() == nullptr || status->has_kayeton()) return std::nullopt;
  TuningSession::Plain plain;
  if (status->has_gain()) {
    plain = {.gain_min = status->gain()->minimum(),
             .gain_max = status->gain()->maximum()};
  }
  return plain;
}

void CalibrationServer::LightBoard(const cv::Mat &gray,
                                   const CharucoDetection &detection) {
  aos::Fetcher<CameraStatus> &status = camera_status_fetchers_.at(camera_);
  status.Fetch();
  if (!tuning_->CanTune(camera_) || status.get() == nullptr) return;
  // A plain camera's gain is in its own units, and isn't a multiplier.  So only
  // change its shutter.
  const bool plain = !status->has_kayeton();
  if (!board_exposure_.has_value()) {
    const std::optional<Exposure> saved =
        tuning_->SavedExposure(camera_, plain);
    if (!saved.has_value()) return;
    board_exposure_.emplace(*saved, plain ? 1.0 : kMostBoardGain);
  }
  const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
  const std::optional<Exposure> next =
      board_exposure_->Look(now, BoardWhite(gray, detection.capture.corners));
  if (next.has_value() && tuning_->SendExposure(camera_, *next, plain)) {
    ABSL_VLOG(1) << "Exposure for the board: " << next->shutter_us << " us, "
                 << next->gain << "x";
    board_exposure_->Set(now, *next);
  }
}

void CalibrationServer::RestoreExposure() {
  if (board_exposure_.has_value()) {
    tuning_->SendSaved(camera_);
    board_exposure_.reset();
  }
}

void CalibrationServer::LookForFocus(const cv::Mat &gray,
                                     aos::monotonic_clock::time_point time) {
  targets_ = MeasureFocusTargets(gray, guess_, print_scale_);
  for (const FocusTargetMeasurement &target : targets_) {
    if (target.blur_px.has_value()) {
      auto [it, added] = best_blur_.emplace(target.sheet, *target.blur_px);
      if (!added) it->second = std::min(it->second, *target.blur_px);
    }
  }
  // Draw each target's outline, and a circle where the star's spokes blur
  // together.  The circle is green if the blur is within the limit, and yellow
  // if not.
  //
  // Defocus spreads each point into a disk.  A disk with a diameter of `blur`
  // first removes all contrast at the spatial frequency f where blur * f =
  // 1.22.  Half of the kSpokes spokes are black and half are white, so there
  // are kSpokes / 2 cycles around the star:
  //
  //   f = (kSpokes / 2) / (2 * pi * radius)
  //
  // Solving for the radius gives the size of the circle.
  const auto it = lenses_.find(camera_);
  const double limit =
      it != lenses_.end() ? it->second.blur_px : kDefaultBlurPx;
  auto builder = annotation_senders_.at(camera_).MakeBuilder();
  std::vector<flatbuffers::Offset<foxglove::PointsAnnotation>> annotations;
  // The first annotation's timestamp is used for the whole overlay, so there
  // has to be one even without any targets.
  annotations.push_back(
      BuildPointsAnnotation(builder.fbb(), time, {}, {0.0, 0.85, 0.9, 1.0}, 6.0,
                            foxglove::PointsAnnotationType::POINTS));
  for (const FocusTargetMeasurement &target : targets_) {
    annotations.push_back(BuildPointsAnnotation(
        builder.fbb(), time,
        std::vector<cv::Point2f>(target.outline.begin(), target.outline.end()),
        {0.0, 0.85, 0.9, 1.0}, 9.0, foxglove::PointsAnnotationType::LINE_LOOP));
    if (target.blur_px.has_value()) {
      const double radius =
          *target.blur_px * (focus_target::kSpokes / 2) / (2 * M_PI * 1.2197);
      std::vector<cv::Point2f> circle;
      for (int i = 0; i < 32; ++i) {
        const double a = 2 * M_PI * i / 32;
        circle.emplace_back(target.center.x + radius * std::cos(a),
                            target.center.y + radius * std::sin(a));
      }
      annotations.push_back(BuildPointsAnnotation(
          builder.fbb(), time, circle,
          *target.blur_px <= limit
              ? std::array<double, 4>{0.24, 0.81, 0.43, 1.0}
              : std::array<double, 4>{1.0, 0.82, 0.4, 1.0},
          9.0, foxglove::PointsAnnotationType::LINE_LOOP));
    }
  }
  const auto points = builder.fbb()->CreateVector(annotations);
  foxglove::ImageAnnotations::Builder overlay(*builder.fbb());
  overlay.add_points(points);
  builder.CheckOk(builder.Send(overlay.Finish()));
}

void CalibrationServer::CapturesChanged() {
  ++captures_version_;
  RebuildEstimate();
  if (state_ == SessionState::SOLVED) {
    state_ = SessionState::COLLECTING;
  }
  session_dirty_ = true;
}

CalibrationServer::SolveResult CalibrationServer::Solve(
    const calibration::BoardSpecT &board, std::vector<StoredCapture> captures,
    cv::Size image_size, const CameraLens &seed) {
  // CornerMatcher located the corners as if the lens didn't bend what is
  // printed around them.  That puts the corners far from the middle of the
  // image a few hundredths of a pixel off, in the same direction every time.
  // CornerMatcher::Refine doesn't have that error, but it needs to know the
  // lens.  So this has three stages:
  //
  //   1. Solve with the best corners that each capture has.
  //   2. Use that lens to locate the corners again in the saved images.
  //   3. Solve again with the new corners.
  const auto solve = [&](const CameraLens &from) {
    std::vector<CharucoCapture> corners;
    for (const StoredCapture &capture : captures) {
      corners.push_back(capture.best());
    }
    return SolveIntrinsics(board, corners, image_size, from, SolveOptions{});
  };
  SolveResult result{
      .solution = solve(seed), .matched = {}, .matched_with = {}};
  if (!result.solution.has_value()) return result;
  result.matched_with = result.solution->lens;
  // Skip a capture that was already matched, unless the lens has changed by
  // more than this since then, in pixels.  Refine only uses the lens for the
  // shape of what's printed, and a change of a pixel or so hardly affects that.
  constexpr double kMuchUnlikePx = 1.5;
  const auto unlike = [&](const CameraLens &lens) {
    // The RMS difference between the lenses over the image.  It isn't finite
    // where a lens has no ray, which counts as a big difference.
    double sum = 0;
    const std::vector<double> apart =
        LensDifference(lens, result.matched_with, image_size, 12, 8);
    for (const double d : apart) sum += std::isfinite(d) ? d * d : 1e6;
    return std::sqrt(sum / apart.size()) > kMuchUnlikePx;
  };
  std::optional<CornerMatcher> matcher;
  std::optional<UndistortedPixels> pixels;
  for (size_t i = 0; i < captures.size(); ++i) {
    StoredCapture &capture = captures[i];
    if (capture.image_file.empty() ||
        (capture.matched.has_value() && !unlike(capture.matched_with))) {
      continue;
    }
    const cv::Mat gray = cv::imread(capture.image_file, cv::IMREAD_GRAYSCALE);
    if (gray.size() != image_size) continue;
    if (!matcher.has_value()) {
      matcher.emplace(board);
      pixels.emplace(result.matched_with, image_size);
    }
    capture.matched = matcher->Refine(gray, capture.capture, *pixels);
    result.matched.push_back(
        {.monotonic_timestamp_ns = capture.monotonic_timestamp_ns,
         .capture = *capture.matched});
  }
  // If the second solve fails, keep the first one, and don't keep its corners.
  if (!result.matched.empty()) {
    aos::Result<IntrinsicsSolution> again = solve(result.matched_with);
    if (again.has_value()) {
      result.solution = std::move(again);
    } else {
      ABSL_LOG(WARNING) << "Couldn't solve with the refined corners: "
                        << again.error().message();
      result.matched.clear();
    }
  }
  return result;
}

void CalibrationServer::StartSolve() {
  solving_captures_ = captures_.size();
  solving_version_ = captures_version_;
  // Start from the last solution.  A few more captures hardly change it, so
  // this converges in a few steps.  The first time, start from the estimate.
  CameraLens seed = estimate_->lens();
  if (solved_.has_value()) {
    seed = CameraLens{
        .camera_matrix = solved_->solution.lens.camera_matrix.clone(),
        .dist_coeffs = solved_->solution.lens.dist_coeffs.clone(),
        .distortion_model = solved_->solution.lens.distortion_model};
  }
  // Use another thread, so that the event loop can keep reporting.
  solving_ = std::async(std::launch::async,
                        [board = board_, captures = captures_,
                         image_size = image_size_, seed = std::move(seed)]() {
                          return Solve(board, captures, image_size, seed);
                        });
}

void CalibrationServer::MaybeSolve() {
  // Only start one if none is running, there are enough captures, and the last
  // solve to finish was of different captures.
  if (solving_.has_value() ||
      static_cast<int>(captures_.size()) < options_.least_to_solve ||
      (state_ != SessionState::COLLECTING && state_ != SessionState::SOLVING &&
       state_ != SessionState::SOLVED) ||
      solved_version_ == captures_version_ ||
      failed_version_ == captures_version_) {
    return;
  }
  StartSolve();
}

void CalibrationServer::CheckSplits() {
  if (splitting_.has_value()) {
    if (splitting_->wait_for(std::chrono::seconds(0)) !=
        std::future_status::ready) {
      return;
    }
    std::optional<SplitCheck> check = splitting_->get();
    splitting_.reset();
    // Ignore it if it's from an earlier session.
    if (check.has_value() && split_version_ >= session_version_) {
      split_check_ = std::move(check);
      session_dirty_ = true;
    }
  }
  // Only check a solve that is new, and that has all of the captures.
  if (!solved_.has_value() || state_ == SessionState::IDLE ||
      solved_version_ == split_version_ ||
      solved_version_ != captures_version_ ||
      static_cast<int>(captures_.size()) < kLeastToSplit) {
    return;
  }
  std::vector<CharucoCapture> captures;
  for (const StoredCapture &capture : captures_) {
    captures.push_back(capture.best());
  }
  split_version_ = solved_version_;
  stop_splitting_ = false;
  splitting_ =
      std::async(std::launch::async,
                 [this, board = board_, captures = std::move(captures),
                  image_size = image_size_, solution = solved_->solution]() {
                   return CheckBySplitting(board, captures, image_size,
                                           solution, kSplits, stop_splitting_);
                 });
}

void CalibrationServer::CollectSolve() {
  if (!solving_.has_value() || solving_->wait_for(std::chrono::seconds(0)) !=
                                   std::future_status::ready) {
    return;
  }
  SolveResult result = solving_->get();
  aos::Result<IntrinsicsSolution> solution = std::move(result.solution);
  solving_.reset();
  session_dirty_ = true;
  // Ignore it if it's from an earlier session.
  if (state_ == SessionState::IDLE || solving_version_ < session_version_) {
    return;
  }
  if (!solution.has_value()) {
    solve_error_ = solution.error().message();
    failed_version_ = solving_version_;
    if (state_ == SessionState::SOLVING) {
      state_ = SessionState::COLLECTING;
    }
    return;
  }
  solve_error_.clear();
  solved_version_ = solving_version_;
  // Keep the corners that were located again.  The captures may have changed
  // since the solve started, so find each one by its timestamp.
  for (SolveResult::Matched &matched : result.matched) {
    for (StoredCapture &capture : captures_) {
      if (capture.monotonic_timestamp_ns == matched.monotonic_timestamp_ns) {
        capture.matched = std::move(matched.capture);
        capture.matched_with = result.matched_with;
        break;
      }
    }
  }
  aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> calibration =
      IntrinsicsCalibration::BuildCalibration(
          solution->lens.camera_matrix, solution->lens.dist_coeffs,
          event_loop_->realtime_now(), options_.node_name,
          absl::StrCat("/camera", camera_), camera_id_, options_.team_number,
          solution->reprojection_error, board_,
          solution->lens.distortion_model);
  const aos::Status validation = ValidateCalibration(
      calibration.message(), image_size_.width, image_size_.height);
  // If the last solve was stored in the camera's flash, this one isn't.
  if (flash_state_ != calibration::FlashState::FLASHING) {
    flash_state_ = calibration::FlashState::NONE;
    flash_error_.clear();
  }
  solved_.emplace(Solved{.solution = *std::move(solution),
                         .calibration = std::move(calibration),
                         .captures = solving_captures_,
                         .validation = validation,
                         .saved_path = "",
                         .download_path = ""});
  // If SOLVE asked for this, it's done once a solve has all of the captures.
  // Otherwise this was a background solve, and collecting goes on.
  if (state_ == SessionState::SOLVING) {
    if (solved_version_ == captures_version_) {
      state_ = SessionState::SOLVED;
    } else {
      StartSolve();
    }
  }
}

aos::Result<aos::FlatbufferDetachedBuffer<calibration::CameraCalibration>>
CalibrationServer::SolvedCalibration(
    bool force, aos::realtime_clock::time_point now) const {
  if (!solved_.has_value()) {
    return aos::MakeError("Nothing solved to save");
  }
  if (!IsCameraId(camera_id_)) {
    return aos::MakeError("Set the camera's id (YY-NN) before saving");
  }
  if (solved_->captures < options_.least_to_save && !force) {
    return aos::MakeError(absl::StrCat("It's only from ", solved_->captures,
                                       " captures, and saving it needs ",
                                       options_.least_to_save));
  }
  if (!solved_->validation.has_value() && !force) {
    return aos::MakeError(absl::StrCat("It fails validation: ",
                                       solved_->validation.error().message()));
  }
  return IntrinsicsCalibration::BuildCalibration(
      solved_->solution.lens.camera_matrix, solved_->solution.lens.dist_coeffs,
      now, options_.node_name, absl::StrCat("/camera", camera_), camera_id_,
      options_.team_number, solved_->solution.reprojection_error, board_,
      solved_->solution.lens.distortion_model);
}

aos::Status CalibrationServer::Flash(bool force) {
  const aos::realtime_clock::time_point now = event_loop_->realtime_now();
  aos::Result<aos::FlatbufferDetachedBuffer<calibration::CameraCalibration>>
      calibration = SolvedCalibration(force, now);
  if (!calibration.has_value()) {
    return aos::MakeError(calibration.error());
  }
  aos::Fetcher<CameraStatus> &status = camera_status_fetchers_.at(camera_);
  status.Fetch();
  if (status.get() == nullptr) {
    return aos::MakeError(absl::StrCat("Nothing from camera ", camera_,
                                       "'s camera_reader: is it running?"));
  }
  if (!status->has_kayeton()) {
    return aos::MakeError(
        absl::StrCat("Camera ", camera_,
                     " isn't a KAYETON camera: it has no flash to store in"));
  }
  aos::Result<aos::FlatbufferDetachedBuffer<StoredCameraInfo>> info =
      MakeStoredCameraInfo(calibration->message(),
                           now.time_since_epoch().count());
  if (aos::HasError(info)) {
    return aos::MakeError(info.error().message());
  }
  aos::Sender<StoreCameraInfo>::Builder builder =
      store_senders_.at(camera_).MakeBuilder();
  const auto bytes =
      builder.fbb()->CreateVector(info->span().data(), info->span().size());
  StoreCameraInfo::Builder request = builder.MakeBuilder<StoreCameraInfo>();
  request.add_info(bytes);
  request.add_sequence(++flash_sequence_);
  if (builder.Send(request.Finish()) != aos::RawSender::Error::kOk) {
    return aos::MakeError("Couldn't send to camera_reader");
  }
  flash_state_ = calibration::FlashState::FLASHING;
  flash_sent_ = event_loop_->monotonic_now();
  flash_error_.clear();
  return aos::Ok();
}

void CalibrationServer::CheckFlash() {
  if (flash_state_ != calibration::FlashState::FLASHING) {
    return;
  }
  aos::Fetcher<CameraStatus> &status = camera_status_fetchers_.at(camera_);
  status.Fetch();
  if (status.get() != nullptr && status->has_kayeton() &&
      status->kayeton()->has_store_sequence() &&
      status->kayeton()->store_sequence() == flash_sequence_) {
    const std::string_view error =
        status->kayeton()->has_store_error()
            ? status->kayeton()->store_error()->string_view()
            : std::string_view();
    flash_state_ = error.empty() ? calibration::FlashState::FLASHED
                                 : calibration::FlashState::FAILED;
    flash_error_ = error;
    return;
  }
  // camera_reader normally answers in a second or two.  Flash is slow, but not
  // this slow.
  if (event_loop_->monotonic_now() - flash_sent_ > std::chrono::seconds(15)) {
    flash_state_ = calibration::FlashState::FAILED;
    flash_error_ = absl::StrCat("Camera ", camera_,
                                "'s camera_reader didn't say it stored it");
  }
}

aos::Status CalibrationServer::Save(bool force) {
  const aos::realtime_clock::time_point now = event_loop_->realtime_now();
  aos::Result<aos::FlatbufferDetachedBuffer<calibration::CameraCalibration>>
      calibration = SolvedCalibration(force, now);
  if (!calibration.has_value()) {
    return aos::MakeError(calibration.error());
  }
  solved_->calibration = *std::move(calibration);
  std::stringstream time;
  time << now;
  const std::string path = CalibrationFilename(
      options_.calibration_folder, options_.node_name, options_.team_number,
      camera_, camera_id_, time.str());
  const std::string json =
      aos::FlatbufferToJson(solved_->calibration, {.multi_line = true});
  if (!WriteFile(path, json)) {
    return aos::MakeError(absl::StrCat("Failed to write ", path));
  }
  const std::string name = std::filesystem::path(path).filename();
  solved_->saved_path = path;
  if (WriteFile(std::filesystem::path(options_.www_folder) / name, json)) {
    solved_->download_path = absl::StrCat(options_.www_path, "/", name);
  }
  ABSL_LOG(INFO) << "Saved " << path;
  return aos::Ok();
}

aos::Status CalibrationServer::Validate(const calibration::Command &command) {
  if (image_size_.width <= 0) {
    return aos::MakeError("No images from the camera yet");
  }
  if (!command.has_checks() || command.checks()->size() == 0) {
    return aos::MakeError("Pick a check to make");
  }
  if (command.validate_solved() && !solved_.has_value()) {
    return aos::MakeError("Nothing solved to validate");
  }
  constexpr int kGridColumns = 12;
  const auto checks = [&](std::string name, Lens lens) {
    return LensChecks{
        .name = std::move(name),
        .lens = std::move(lens),
        .straightness_px = ValidationGrid(image_size_, kGridColumns),
        .rigidity_mm = ValidationGrid(image_size_, kGridColumns),
        .rigidity_deg = ValidationGrid(image_size_, kGridColumns),
        .tags = TagPairTracker(image_size_, kGridColumns)};
  };
  checks_.assign(command.checks()->begin(), command.checks()->end());
  validations_.clear();
  validations_.push_back(
      checks(current_.has_value() ? "current" : "starting guess", guess_));
  if (command.validate_solved()) {
    validations_.push_back(checks("solved", solved_->solution.lens));
  }
  capture_next_ = false;
  state_ = SessionState::VALIDATING;
  return aos::Ok();
}

bool CalibrationServer::Checking(calibration::ValidationCheck check) const {
  return std::find(checks_.begin(), checks_.end(), check) != checks_.end();
}

void CalibrationServer::Measure(const cv::Mat &gray,
                                const CharucoDetection &detection) {
  using calibration::ValidationCheck;
  std::vector<Tag> tags;
  if (Checking(ValidationCheck::TWO_TAG)) {
    tags = DetectAprilTags(gray);
  }
  for (LensChecks &checks : validations_) {
    if (Checking(ValidationCheck::STRAIGHTNESS)) {
      if (const auto residuals =
              StraightnessResiduals(board_, detection.capture, checks.lens)) {
        for (size_t i = 0; i < residuals->size(); ++i) {
          checks.straightness_px.Add(cv::norm((*residuals)[i]),
                                     detection.capture.corners[i]);
        }
      }
    }
    if (Checking(ValidationCheck::RIGIDITY)) {
      for (bool across : {true, false}) {
        if (const auto disagreement =
                BoardRigidity(board_, detection.capture, checks.lens, across)) {
          checks.rigidity_mm.Add(disagreement->translation_m * 1000.0,
                                 disagreement->where);
          checks.rigidity_deg.Add(disagreement->rotation_rad * 180.0 / M_PI,
                                  disagreement->where);
        }
      }
    }
    // A rig has two tags.  If there are more than a few, they're the field's.
    if (tags.size() >= 2 && tags.size() <= 4) {
      for (size_t i = 0; i < tags.size(); ++i) {
        for (size_t j = i + 1; j < tags.size(); ++j) {
          const Tag &a = tags[i].id < tags[j].id ? tags[i] : tags[j];
          const Tag &b = tags[i].id < tags[j].id ? tags[j] : tags[i];
          if (const auto pair = TagPair(a, b, options_.tag_size, checks.lens)) {
            checks.tags.Add({a.id, b.id}, *pair);
          }
        }
      }
    }
  }
  session_dirty_ = true;
}

flatbuffers::Offset<
    flatbuffers::Vector<flatbuffers::Offset<calibration::LensValidation>>>
CalibrationServer::PackValidation(flatbuffers::FlatBufferBuilder *fbb) const {
  using calibration::ValidationCheck;
  const auto pack = [&](ValidationCheck check, std::string_view measure,
                        const ValidationGrid &grid, double scale) {
    std::vector<float> means = grid.Means();
    for (float &mean : means) {
      if (mean >= 0) {
        mean *= scale;
      }
    }
    const auto measure_offset = fbb->CreateString(measure);
    const auto means_offset = fbb->CreateVector(means);
    calibration::CheckResult::Builder result(*fbb);
    result.add_check(check);
    result.add_measure(measure_offset);
    result.add_frames(grid.count());
    result.add_median(grid.Median() * scale);
    result.add_worst(grid.Worst() * scale);
    result.add_columns(grid.columns());
    result.add_rows(grid.rows());
    result.add_means(means_offset);
    return result.Finish();
  };
  std::vector<flatbuffers::Offset<calibration::LensValidation>> lenses;
  for (const LensChecks &checks : validations_) {
    std::vector<flatbuffers::Offset<calibration::CheckResult>> results;
    if (Checking(ValidationCheck::STRAIGHTNESS)) {
      results.push_back(pack(ValidationCheck::STRAIGHTNESS, "corner error, px",
                             checks.straightness_px, 1.0));
    }
    if (Checking(ValidationCheck::RIGIDITY)) {
      results.push_back(pack(ValidationCheck::RIGIDITY, "halves apart, mm",
                             checks.rigidity_mm, 1.0));
      results.push_back(pack(ValidationCheck::RIGIDITY,
                             "halves' angle, degrees", checks.rigidity_deg,
                             1.0));
    }
    std::vector<int> tag_ids;
    if (Checking(ValidationCheck::TWO_TAG)) {
      results.push_back(pack(ValidationCheck::TWO_TAG,
                             "change in tags' distance, mm",
                             checks.tags.DistanceGrid(), 1000.0));
      results.push_back(pack(ValidationCheck::TWO_TAG,
                             "change in tags' angle, degrees",
                             checks.tags.AngleGrid(), 180.0 / M_PI));
      if (const auto pair = checks.tags.pair()) {
        tag_ids = {pair->first, pair->second};
      }
    }
    const auto name = fbb->CreateString(checks.name);
    const auto results_offset = fbb->CreateVector(results);
    const auto tag_ids_offset = fbb->CreateVector(tag_ids);
    calibration::LensValidation::Builder lens(*fbb);
    lens.add_name(name);
    lens.add_results(results_offset);
    lens.add_tag_ids(tag_ids_offset);
    lens.add_tag_distance_m(checks.tags.MedianDistance());
    lenses.push_back(lens.Finish());
  }
  return fbb->CreateVector(lenses);
}

std::filesystem::path CalibrationServer::SessionFolder() const {
  return std::filesystem::path(options_.calibration_folder) / "sessions" /
         session_id_;
}

aos::Status CalibrationServer::ExportImages() {
  ZipWriter zip;
  int count = 0;
  for (const StoredCapture &capture : captures_) {
    if (capture.image_file.empty()) {
      continue;
    }
    std::ifstream file(capture.image_file, std::ios::binary);
    std::stringstream contents;
    contents << file.rdbuf();
    if (!file) {
      return aos::MakeError(
          absl::StrCat("Failed to read ", capture.image_file));
    }
    zip.Add(std::filesystem::path(capture.image_file).filename().string(),
            contents.str());
    ++count;
  }
  if (count == 0) {
    return aos::MakeError("No captures' images to export");
  }
  const std::string folder =
      absl::StrFormat("camera%d-%s", camera_, session_id_);
  std::ostringstream board;
  board << board_;
  zip.Add(
      folder + ".txt",
      absl::StrCat(
          count, " captures of camera ", camera_,
          camera_id_.empty() ? "" : absl::StrCat(" (", camera_id_, ")"), ", ",
          image_size_.width, "x", image_size_.height, ", of a ", board.str(),
          ".\n\nTo calibrate from them, unzip them to a folder and run:\n\n"
          "  bazel run -c opt //frc/vision/calibration:calibrate_images -- \\\n"
          "      --images=FOLDER --squares_x=",
          board_.squares_x, " --squares_y=", board_.squares_y,
          " \\\n      --square_length=", board_.square_length,
          " --marker_length=", board_.marker_length, " \\\n      --dictionary=",
          calibration::EnumNameArucoDictionary(board_.dictionary),
          " --output=OUTPUT_FOLDER\n"));
  const std::string name = folder + ".zip";
  if (!WriteFile(std::filesystem::path(options_.www_folder) / name,
                 zip.Finish())) {
    return aos::MakeError(absl::StrCat("Failed to write ", name));
  }
  images_download_path_ = absl::StrCat(options_.www_path, "/", name);
  images_exported_ = count;
  return aos::Ok();
}

void CalibrationServer::SendStatus() {
  auto builder = status_sender_.MakeBuilder();
  const auto session_id = builder.fbb()->CreateString(session_id_);
  const auto error =
      builder.fbb()->CreateString(!error_.empty() ? error_ : solve_error_);
  const auto pack_outline = [&](const std::array<cv::Point2f, 4> &outline) {
    std::vector<float> xy;
    for (const cv::Point2f &p : outline) {
      xy.push_back(p.x);
      xy.push_back(p.y);
    }
    return builder.fbb()->CreateVector(xy);
  };
  const bool collecting = !holding_ && (state_ == SessionState::COLLECTING ||
                                        state_ == SessionState::SOLVED);
  flatbuffers::Offset<flatbuffers::Vector<float>> target_outline, board_outline;
  if (collecting && target_.has_value()) {
    target_outline = pack_outline(target_->outline);
  }
  if (collecting && board_outline_.has_value()) {
    board_outline = pack_outline(*board_outline_);
  }
  flatbuffers::Offset<
      flatbuffers::Vector<flatbuffers::Offset<calibration::FocusTarget>>>
      targets;
  if (state_ == SessionState::FOCUSING) {
    std::vector<flatbuffers::Offset<calibration::FocusTarget>> packed;
    for (const FocusTargetMeasurement &t : targets_) {
      calibration::FocusTarget::Builder target(*builder.fbb());
      target.add_sheet(t.sheet);
      target.add_markers(t.markers);
      target.add_x(t.center.x);
      target.add_y(t.center.y);
      target.add_radius_px(t.radius_px);
      target.add_has_blur(t.blur_px.has_value());
      if (t.blur_px.has_value()) {
        target.add_blur_px(*t.blur_px);
      }
      if (auto best = best_blur_.find(t.sheet); best != best_blur_.end()) {
        target.add_best_blur_px(best->second);
      }
      target.add_distance_m(t.distance_m);
      target.add_tilt_deg(t.tilt_deg);
      target.add_yaw_deg(t.yaw_deg);
      target.add_pitch_deg(t.pitch_deg);
      packed.push_back(target.Finish());
    }
    targets = builder.fbb()->CreateVector(packed);
  }
  const flatbuffers::Offset<calibration::TuningStatus> tuning =
      state_ == SessionState::TUNING
          ? tuning_->PackStatus(builder.fbb())
          : flatbuffers::Offset<calibration::TuningStatus>();
  const flatbuffers::Offset<flatbuffers::String> flash_error =
      builder.fbb()->CreateString(flash_error_);
  // Get what the camera has in its flash.
  bool camera_has_flash = false;
  flatbuffers::Offset<flatbuffers::String> stored_camera_id, stored_error;
  std::optional<int64_t> stored_calibration_timestamp;
  if (state_ != SessionState::IDLE &&
      camera_status_fetchers_.contains(camera_)) {
    aos::Fetcher<CameraStatus> &camera_status =
        camera_status_fetchers_.at(camera_);
    camera_status.Fetch();
    if (camera_status.get() != nullptr && camera_status->has_kayeton()) {
      const KayetonStatus &kayeton = *camera_status->kayeton();
      camera_has_flash = true;
      if (kayeton.has_stored() && kayeton.stored()->has_camera_id()) {
        stored_camera_id = builder.fbb()->CreateString(
            kayeton.stored()->camera_id()->string_view());
      }
      if (kayeton.has_stored() && kayeton.stored()->has_calibration()) {
        stored_calibration_timestamp =
            kayeton.stored()->calibration()->calibration_timestamp();
      }
      if (kayeton.has_stored_error()) {
        stored_error =
            builder.fbb()->CreateString(kayeton.stored_error()->string_view());
      }
    }
  }
  calibration::Status::Builder status(*builder.fbb());
  status.add_session_id(session_id);
  status.add_flash_state(flash_state_);
  status.add_flash_error(flash_error);
  status.add_camera_has_flash(camera_has_flash);
  if (!stored_camera_id.IsNull()) {
    status.add_stored_camera_id(stored_camera_id);
  }
  if (stored_calibration_timestamp.has_value()) {
    status.add_stored_calibration_timestamp(*stored_calibration_timestamp);
  }
  if (!stored_error.IsNull()) {
    status.add_stored_error(stored_error);
  }
  status.add_state(state_);
  status.add_camera(camera_);
  status.add_verdict(state_ == SessionState::IDLE ? FrameVerdict::NOT_COLLECTING
                                                  : verdict_);
  status.add_corners(corners_);
  status.add_min_corners(kMinCharucoCorners);
  if (estimate_.has_value()) {
    status.add_uncertainty_px(estimate_->MeanUncertainty());
    status.add_worst_uncertainty_px(estimate_->WorstUncertainty());
  }
  status.add_good_px(options_.good_px);
  status.add_max_captures(kMaxCaptures);
  status.add_least_to_solve(options_.least_to_solve);
  status.add_least_to_save(options_.least_to_save);
  if (std::isfinite(view_gain_)) {
    status.add_view_gain(view_gain_);
  }
  status.add_min_gain(LeastGain());
  if (std::isfinite(motion_px_)) {
    status.add_motion_px(motion_px_);
  }
  status.add_still(still_);
  status.add_holding(holding_);
  status.add_dim(dim_);
  status.add_bad_light(BadLight());
  status.add_on_target(on_target_);
  if (collecting && target_.has_value() && tilt_.has_value()) {
    status.add_tilt_right((*tilt_)[0]);
    status.add_tilt_bottom((*tilt_)[1]);
    status.add_turn(turn_);
    status.add_away_m(away_m_);
    if (sharp_from_m_.has_value()) status.add_sharp_from_m(*sharp_from_m_);
  }
  if (!targets.IsNull()) {
    status.add_targets(targets);
  }
  if (!tuning.IsNull()) {
    status.add_tuning(tuning);
  }
  if (const std::optional<FocusRange> focus = Focus(); focus.has_value()) {
    status.add_hyperfocal_m(focus->hyperfocal_m);
    status.add_in_focus_near_m(focus->near_m);
    if (std::isfinite(focus->far_m)) {
      status.add_in_focus_far_m(focus->far_m);
    }
  }
  if (std::isfinite(nearest_m_)) {
    status.add_nearest_m(nearest_m_);
    status.add_farthest_m(farthest_m_);
  }
  if (!target_outline.IsNull()) {
    status.add_target_outline(target_outline);
  }
  if (!board_outline.IsNull()) {
    status.add_board_outline(board_outline);
  }
  status.add_captures(captures_.size());
  status.add_target_captures(target_captures_);
  status.add_error(error);
  status.add_session_sequence(session_sequence_);
  // Each command sends a Status, so a burst of them can be faster than
  // /calibration allows.  Then the next Tick() sends it.
  const aos::RawSender::Error sent = builder.Send(status.Finish());
  if (sent == aos::RawSender::Error::kMessagesSentTooFast) {
    status_due_ = true;
    return;
  }
  builder.CheckOk(sent);
}

void CalibrationServer::MaybeSendSession() {
  if (session_dirty_ &&
      (session_now_ || last_session_sent_ == aos::monotonic_clock::min_time ||
       event_loop_->monotonic_now() - last_session_sent_ >=
           std::chrono::seconds(1))) {
    SendSession();
  }
}

void CalibrationServer::SendSession() {
  const size_t max_size = session_sender_.channel()->max_size();
  // The corners are what make a Session big.  If it doesn't fit, leave out each
  // corner's error in the solve.  If it still doesn't, leave out the captures'
  // corners too.
  for (const auto [residuals, corners] :
       {std::pair{true, true}, std::pair{false, true},
        std::pair{false, false}}) {
    flatbuffers::FlatBufferBuilder fbb;
    fbb.ForceDefaults(true);
    fbb.Finish(PackSession(&fbb, residuals, corners));
    if (fbb.GetSize() + 64 > max_size) {
      ABSL_LOG(WARNING) << "The session is " << fbb.GetSize()
                        << " bytes, too big for /calibration's " << max_size
                        << (residuals ? "; leaving out the residuals"
                                      : "; leaving out the corners");
      continue;
    }
    // A burst of commands can be faster than /calibration allows.
    // session_dirty_ is still set, so a later Tick() sends it.
    const aos::RawSender::Error sent = session_sender_.Send(
        aos::FlatbufferDetachedBuffer<calibration::Session>(fbb.Release()));
    if (sent == aos::RawSender::Error::kMessagesSentTooFast) {
      return;
    }
    session_sender_.CheckOk(sent);
    ++session_sequence_;
    session_dirty_ = false;
    session_now_ = false;
    last_session_sent_ = event_loop_->monotonic_now();
    // Send a Status with the new sequence number right away.
    status_due_ = true;
    return;
  }
  ABSL_LOG(ERROR) << "The session doesn't fit even without its corners";
  session_dirty_ = false;
  session_now_ = false;
  last_session_sent_ = event_loop_->monotonic_now();
}

flatbuffers::Offset<calibration::Session> CalibrationServer::PackSession(
    flatbuffers::FlatBufferBuilder *fbb, bool residuals, bool corners) const {
  const auto session_id = fbb->CreateString(session_id_);
  const auto camera_id = fbb->CreateString(camera_id_);
  const auto board = calibration::BoardSpec::Pack(*fbb, &board_);
  const auto board_image_path = fbb->CreateString(board_image_path_);

  std::vector<flatbuffers::Offset<calibration::SavedBoard>> boards;
  const std::vector<NamedBoard> presets = BoardPresets();
  for (const NamedBoard &named : Boards()) {
    const auto name = fbb->CreateString(named.name);
    const auto spec = calibration::BoardSpec::Pack(*fbb, &named.spec);
    const bool preset =
        std::any_of(presets.begin(), presets.end(),
                    [&](const NamedBoard &p) { return p.name == named.name; });
    boards.push_back(calibration::CreateSavedBoard(*fbb, name, spec, preset));
  }
  const auto boards_offset = fbb->CreateVector(boards);

  std::vector<flatbuffers::Offset<calibration::Capture>> captures;
  for (const StoredCapture &stored : captures_) {
    std::vector<calibration::Corner> points;
    if (corners) {
      // Send the corners that were solved from.  The solve's residuals are in
      // the same order as these.
      const CharucoCapture &best = stored.best();
      for (size_t i = 0; i < best.ids.size(); ++i) {
        points.emplace_back(best.corners[i].x, best.corners[i].y,
                            static_cast<int16_t>(best.ids[i]));
      }
    }
    const auto points_offset = fbb->CreateVectorOfStructs(points);
    const auto rvec = fbb->CreateVector(
        std::vector<double>{stored.rvec[0], stored.rvec[1], stored.rvec[2]});
    const auto tvec = fbb->CreateVector(
        std::vector<double>{stored.tvec[0], stored.tvec[1], stored.tvec[2]});
    captures.push_back(calibration::CreateCapture(
        *fbb, stored.monotonic_timestamp_ns, points_offset, rvec, tvec,
        stored.uncertainty_px));
  }
  const auto captures_offset = fbb->CreateVector(captures);

  flatbuffers::Offset<calibration::CameraCalibration> current;
  if (current_.has_value()) {
    current = aos::RecursiveCopyFlatBuffer(&current_->message(), fbb);
  }

  flatbuffers::Offset<calibration::Solve> solve;
  if (solved_.has_value() || !solve_error_.empty()) {
    flatbuffers::Offset<calibration::CameraCalibration> calibration;
    flatbuffers::Offset<flatbuffers::Vector<double>> capture_errors;
    flatbuffers::Offset<
        flatbuffers::Vector<flatbuffers::Offset<calibration::CaptureResiduals>>>
        residuals_offset;
    flatbuffers::Offset<flatbuffers::String> validation_error, saved_path,
        download_path;
    if (solved_.has_value()) {
      calibration =
          aos::RecursiveCopyFlatBuffer(&solved_->calibration.message(), fbb);
      capture_errors = fbb->CreateVector(solved_->solution.per_view_errors);
      if (residuals) {
        std::vector<flatbuffers::Offset<calibration::CaptureResiduals>>
            per_capture;
        for (const std::vector<cv::Point2f> &capture :
             solved_->solution.residuals) {
          std::vector<calibration::Residual> values;
          for (const cv::Point2f &residual : capture) {
            values.emplace_back(Hundredths(residual.x), Hundredths(residual.y));
          }
          per_capture.push_back(calibration::CreateCaptureResiduals(
              *fbb, fbb->CreateVectorOfStructs(values)));
        }
        residuals_offset = fbb->CreateVector(per_capture);
      }
      validation_error =
          fbb->CreateString(solved_->validation.has_value()
                                ? std::string_view()
                                : solved_->validation.error().message());
      saved_path = fbb->CreateString(solved_->saved_path);
      download_path = fbb->CreateString(solved_->download_path);
    }
    flatbuffers::Offset<flatbuffers::Vector<double>> bend_terms;
    flatbuffers::Offset<calibration::SplitCheck> split;
    if (solved_.has_value()) {
      const std::array<double, 3> &mm = solved_->solution.bend.mm;
      bend_terms = fbb->CreateVector(std::vector<double>(mm.begin(), mm.end()));
      if (split_check_.has_value()) {
        const auto map = fbb->CreateVector(split_check_->map_px);
        calibration::SplitCheck::Builder check(*fbb);
        check.add_captures(split_check_->captures);
        check.add_splits(split_check_->splits);
        check.add_map_px(map);
        check.add_grid_x(split_check_->grid_x);
        check.add_grid_y(split_check_->grid_y);
        check.add_mean_px(split_check_->mean_px);
        check.add_worst_px(split_check_->worst_px);
        check.add_bend_sigma_mm(split_check_->bend_sigma_mm);
        if (split_check_->stretch_sigma_mm.has_value()) {
          check.add_stretch_sigma_mm(*split_check_->stretch_sigma_mm);
        }
        split = check.Finish();
      }
    }
    const auto error = fbb->CreateString(solve_error_);
    calibration::Solve::Builder builder(*fbb);
    if (solved_.has_value()) {
      builder.add_calibration(calibration);
      builder.add_reprojection_error(solved_->solution.reprojection_error);
      builder.add_capture_errors(capture_errors);
      if (!residuals_offset.IsNull()) {
        builder.add_residuals(residuals_offset);
      }
      builder.add_valid(solved_->validation.has_value());
      builder.add_validation_error(validation_error);
      builder.add_saved_path(saved_path);
      builder.add_download_path(download_path);
      builder.add_captures(solved_->captures);
      builder.add_board_bend_mm(BendDepthMm(board_, solved_->solution.bend));
      if (solved_->solution.bend.stretch_mm.has_value()) {
        builder.add_board_stretch_mm(*solved_->solution.bend.stretch_mm);
      }
      builder.add_board_bend_terms_mm(bend_terms);
      if (!split.IsNull()) {
        builder.add_split_check(split);
      }
    }
    builder.add_error(error);
    solve = builder.Finish();
  }

  const auto validation = PackValidation(fbb);
  const auto images_download_path = fbb->CreateString(images_download_path_);
  const auto checks = fbb->CreateVector(checks_);
  flatbuffers::Offset<calibration::FocusRecord> focus_record;
  if (auto it = focus_records_.find(camera_); it != focus_records_.end()) {
    focus_record = aos::RecursiveCopyFlatBuffer(&it->second.message(), fbb);
  }
  flatbuffers::Offset<calibration::LensSpec> lens;
  if (auto it = lenses_.find(camera_); it != lenses_.end()) {
    lens = calibration::LensSpec::Pack(*fbb, &it->second);
  }
  flatbuffers::Offset<flatbuffers::Vector<float>> uncertainty_map;
  if (estimate_.has_value()) {
    const std::vector<double> map = estimate_->UncertaintyMap();
    uncertainty_map =
        fbb->CreateVector(std::vector<float>(map.begin(), map.end()));
  }

  const auto page_state = fbb->CreateString(page_state_);
  calibration::Session::Builder session(*fbb);
  session.add_session_id(session_id);
  session.add_page_state(page_state);
  session.add_state(state_);
  session.add_camera(camera_);
  session.add_camera_id(camera_id);
  session.add_image_width(image_size_.width);
  session.add_image_height(image_size_.height);
  session.add_board(board);
  session.add_board_image_path(board_image_path);
  session.add_boards(boards_offset);
  session.add_target_captures(target_captures_);
  session.add_captures(captures_offset);
  if (!current.IsNull()) {
    session.add_current(current);
  }
  if (!solve.IsNull()) {
    session.add_solve(solve);
  }
  session.add_validation(validation);
  session.add_images_download_path(images_download_path);
  session.add_images_exported(images_exported_);
  session.add_checks(checks);
  if (!lens.IsNull()) {
    session.add_lens(lens);
  }
  session.add_print_across(print_scale_.across);
  session.add_print_down(print_scale_.down);
  if (!focus_record.IsNull()) {
    session.add_focus(focus_record);
  }
  if (estimate_.has_value()) {
    session.add_uncertainty_px(estimate_->MeanUncertainty());
    session.add_uncertainty_map(uncertainty_map);
    session.add_uncertainty_grid_x(estimate_->options().grid_x);
    session.add_uncertainty_grid_y(estimate_->options().grid_y);
    session.add_estimated_focal_px(estimate_->parameters()[0]);
    const LensEstimate::FieldOfView fov = estimate_->FieldOfViewDeg();
    session.add_estimated_fov_h_deg(fov.horizontal_deg);
    session.add_estimated_fov_d_deg(fov.diagonal_deg);
  }
  return session.Finish();
}

std::vector<NamedBoard> CalibrationServer::Boards() const {
  std::vector<NamedBoard> boards = BoardPresets();
  boards.insert(boards.end(), saved_boards_.begin(), saved_boards_.end());
  return boards;
}

void CalibrationServer::LoadStore() {
  if (!std::filesystem::exists(options_.board_store)) {
    return;
  }
  std::ifstream file(options_.board_store);
  std::stringstream contents;
  contents << file.rdbuf();
  const aos::FlatbufferDetachedBuffer<calibration::BoardStore> store =
      aos::JsonToFlatbuffer<calibration::BoardStore>(contents.str());
  if (store.span().size() == 0) {
    ABSL_LOG(ERROR) << "Failed to read " << options_.board_store;
    return;
  }
  if (store.message().has_boards()) {
    for (const calibration::SavedBoard *board : *store.message().boards()) {
      if (board->has_name() && board->has_board()) {
        saved_boards_.push_back(
            {board->name()->str(), aos::UnpackFlatbuffer(board->board())});
      }
    }
  }
  if (store.message().has_last_boards()) {
    for (const calibration::CameraBoard *board :
         *store.message().last_boards()) {
      if (board->has_board()) {
        last_boards_[board->camera()] = aos::UnpackFlatbuffer(board->board());
      }
    }
  }
  if (store.message().has_lenses()) {
    for (const calibration::CameraLensSpec *entry : *store.message().lenses()) {
      if (!entry->has_lens()) continue;
      calibration::LensSpecT lens = aos::UnpackFlatbuffer(entry->lens());
      if (!(lens.blur_px > 0)) lens.blur_px = kDefaultBlurPx;
      lenses_[entry->camera()] = std::move(lens);
    }
  }
  if (store.message().print_across() > 0 && store.message().print_down() > 0) {
    print_scale_ = PrintScale{.across = store.message().print_across(),
                              .down = store.message().print_down()};
  }
  if (store.message().has_focus_records()) {
    for (const calibration::CameraFocusRecord *entry :
         *store.message().focus_records()) {
      if (!entry->has_record()) continue;
      flatbuffers::FlatBufferBuilder record;
      record.Finish(aos::RecursiveCopyFlatBuffer(entry->record(), &record));
      focus_records_.insert_or_assign(
          entry->camera(),
          aos::FlatbufferDetachedBuffer<calibration::FocusRecord>(
              record.Release()));
    }
  }
  if (store.message().target_captures() > 0) {
    target_captures_ =
        std::max(store.message().target_captures(), options_.least_to_save);
  }
  if (store.message().has_gain_limits()) {
    for (const calibration::CameraGainLimit *entry :
         *store.message().gain_limits()) {
      tuning_->gain_limits()[entry->camera()] = entry->code();
    }
  }
}

void CalibrationServer::WriteStore() {
  flatbuffers::FlatBufferBuilder fbb;
  std::vector<flatbuffers::Offset<calibration::SavedBoard>> boards;
  for (const NamedBoard &named : saved_boards_) {
    const auto name = fbb.CreateString(named.name);
    const auto spec = calibration::BoardSpec::Pack(fbb, &named.spec);
    boards.push_back(calibration::CreateSavedBoard(fbb, name, spec, false));
  }
  std::vector<flatbuffers::Offset<calibration::CameraBoard>> last_boards;
  for (const auto &[camera, spec] : last_boards_) {
    if (camera < 0) {
      continue;
    }
    last_boards.push_back(calibration::CreateCameraBoard(
        fbb, camera, calibration::BoardSpec::Pack(fbb, &spec)));
  }
  std::vector<flatbuffers::Offset<calibration::CameraLensSpec>> lenses;
  for (const auto &[camera, lens] : lenses_) {
    lenses.push_back(calibration::CreateCameraLensSpec(
        fbb, camera, calibration::LensSpec::Pack(fbb, &lens)));
  }
  std::vector<flatbuffers::Offset<calibration::CameraFocusRecord>> records;
  for (const auto &[camera, record] : focus_records_) {
    const auto copy = aos::RecursiveCopyFlatBuffer(&record.message(), &fbb);
    records.push_back(calibration::CreateCameraFocusRecord(fbb, camera, copy));
  }
  std::vector<flatbuffers::Offset<calibration::CameraGainLimit>> limits;
  for (const auto &[camera, code] : tuning_->gain_limits()) {
    limits.push_back(calibration::CreateCameraGainLimit(fbb, camera, code));
  }
  fbb.Finish(calibration::CreateBoardStore(
      fbb, fbb.CreateVector(boards), fbb.CreateVector(last_boards),
      target_captures_, fbb.CreateVector(lenses), print_scale_.across,
      print_scale_.down, fbb.CreateVector(records), fbb.CreateVector(limits)));
  aos::FlatbufferDetachedBuffer<calibration::BoardStore> store(fbb.Release());
  WriteFile(options_.board_store,
            aos::FlatbufferToJson(store, {.multi_line = true}));
}

}  // namespace frc::vision
