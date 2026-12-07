#ifndef FRC_VISION_CALIBRATION_CALIBRATION_SERVER_LIB_H_
#define FRC_VISION_CALIBRATION_CALIBRATION_SERVER_LIB_H_

#include <array>
#include <filesystem>
#include <future>
#include <map>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "opencv2/core.hpp"

#include "ImageAnnotations_generated.h"
#include "aos/events/event_loop.h"
#include "aos/flatbuffers.h"
#include "frc/vision/calibration/calibration_command_generated.h"
#include "frc/vision/camera_status_generated.h"
#include "frc/vision/store_camera_info_generated.h"
#include "frc/vision/calibration/calibration_session_generated.h"
#include "frc/vision/calibration/calibration_status_generated.h"
#include "frc/vision/calibration/charuco_detector.h"
#include "frc/vision/calibration/focus_target.h"
#include "frc/vision/calibration/intrinsics_solver.h"
#include "frc/vision/calibration/lens_estimate.h"
#include "frc/vision/calibration/tuning_session.h"
#include "frc/vision/calibration/validation.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/util/charuco_board.h"
#include "frc/vision/vision_generated.h"

namespace frc::vision {

// What calibration_server draws on a frame, for camera_streamer: the corners
// found, cyan with a pose and yellow without, and the board's outline at
// `target`, the pose to ask for next, if any: dashed, or solid once the board
// covers it.
flatbuffers::Offset<foxglove::ImageAnnotations> BuildCalibrationAnnotations(
    flatbuffers::FlatBufferBuilder *fbb, aos::monotonic_clock::time_point time,
    const CharucoDetection &detection,
    const std::optional<std::array<cv::Point2f, 4>> &target, bool on_target);

// Runs a calibration session from the vision page: takes commands on
// /calibration Command, finds the board in one camera's /cameraN/gray images,
// captures the frames worth keeping, solves, and saves.  Reports on
// /calibration Status at 5 Hz, and sends the whole session on /calibration
// Session after each change, at most once a second.  Sends what it finds on
// /cameraN/calibration (BuildCalibrationAnnotations), for camera_streamer to
// draw into the video.
class CalibrationServer {
 public:
  struct Options {
    // The node whose cameras these are, as calibrations name it.
    std::string node_name = "orin";
    uint16_t team_number = 0;
    // The cameras it may calibrate, by number.
    std::vector<int> cameras = {0, 1, 2, 3};
    // Where saved calibrations go.
    std::string calibration_folder = "/home/pi/calibration";
    // Where robot_server serves calibration files from, and the URL path it
    // serves that folder at.
    std::string www_folder = "www/calibration";
    std::string www_path = "/calibration";
    // Where saved boards and the last choices are kept.
    std::string board_store = "/home/pi/calibration/boards.json";
    // How often to look for the board.
    std::chrono::milliseconds period = std::chrono::milliseconds(100);
    // The AprilTags' size for TWO_TAG, edge to edge of their black squares.
    double tag_size = 6.5 * 0.0254;
    // Where the robot's saved camera settings are, for the Exposure tab (as
    // field_side_exposure_adjuster keeps them).
    std::string camera_settings_file = "/home/pi/camera_settings.json";
    // Past target_captures, collecting goes on until the worst tenth of the
    // image is this sure, in pixels (the page's "good").
    double good_px = 0.2;
  };

  CalibrationServer(aos::EventLoop *event_loop, Options options);
  ~CalibrationServer();

  // The default target number of captures.
  static constexpr int kDefaultTargetCaptures = 70;

 private:
  struct StoredCapture {
    int64_t monotonic_timestamp_ns;
    CharucoCapture capture;
    cv::Vec3d rvec;
    cv::Vec3d tvec;
    // Its image, as a PNG in the session's folder; empty if it couldn't be
    // written.
    std::string image_file;
    // The mean uncertainty with it, in pixels.
    double uncertainty_px = 0.0;
  };

  // One calibration's checks, over the frames looked at while validating.
  struct LensChecks {
    std::string name;
    Lens lens;
    ValidationGrid straightness_px;
    ValidationGrid rigidity_mm;
    ValidationGrid rigidity_deg;
    TagPairTracker tags;
  };

  // A camera's lens and sensor, as entered: see calibration::LensSpec.
  struct Optics {
    double f_number = 0.0;
    double focal_length_mm = 0.0;
    std::string sensor;
    double pixel_pitch_um = 0.0;
    double blur_px = 2.0;
    // Where it's focused, meters; 0 for infinity.
    double focus_m = 0.0;
  };

  struct Solved {
    IntrinsicsSolution solution;
    aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> calibration;
    int captures;
    absl::Status validation;
    std::string saved_path;
    std::string download_path;
  };

  void HandleCommand(const calibration::Command &command);
  absl::Status Execute(const calibration::Command &command);
  absl::Status Start(const calibration::Command &command);
  absl::Status UseBoard(const BoardSpec &board);
  absl::Status Save(bool force);
  // Asks camera_reader to store the solve in the camera's flash.
  absl::Status Flash(bool force);
  // Checks there's a solve to save or flash, and builds its calibration.
  absl::StatusOr<aos::FlatbufferDetachedBuffer<calibration::CameraCalibration>>
  SolvedCalibration(bool force, aos::realtime_clock::time_point now) const;
  // Hears from camera_reader how the flash went.
  void CheckFlash();
  absl::Status ExportImages();
  // Where this session keeps its captures' images.
  std::filesystem::path SessionFolder() const;

  // Looks at the newest image, and captures it if it's worth keeping.
  void Tick();
  void LookAtImage(const CameraImage &image);
  // Focusing: measures the focus targets in `gray`.
  void LookForFocus(const cv::Mat &gray, aos::monotonic_clock::time_point time);
  // Picks up a finished solve.
  void CollectSolve();
  // Starts solving the captures, from the last solve's answer or the guess.
  void StartSolve();
  // Solves again in the background whenever the captures have changed, so
  // there is always a solve of nearly all of them.
  void MaybeSolve();
  void CapturesChanged();
  // The board's inner corners `ids`, on the board.
  std::vector<cv::Point3f> ObjectPoints(const std::vector<int> &ids) const;
  // The lens estimate from the guess and every capture.
  void RebuildEstimate();
  // Picks the pose to ask for next.
  void NewTarget();
  // What captures are for: the mean uncertainty until target_captures_, then
  // the worst.
  LensEstimate::Objective Objective() const;
  // Whether collecting is done: target_captures_ taken and the worst
  // uncertainty good, or kMaxCaptures.
  bool CollectedEnough() const;
  // The distances in focus with this camera's lens, if it's known.
  std::optional<FocusRange> Focus() const;
  absl::Status SetLens(const calibration::LensSpec &lens);

  absl::Status Validate(const calibration::Command &command);
  void Measure(const cv::Mat &gray, const CharucoDetection &detection);
  bool Checking(calibration::ValidationCheck check) const;
  flatbuffers::Offset<
      flatbuffers::Vector<flatbuffers::Offset<calibration::LensValidation>>>
  PackValidation(flatbuffers::FlatBufferBuilder *fbb) const;

  void SendStatus();
  void MaybeSendSession();
  void SendSession();
  flatbuffers::Offset<calibration::Session> PackSession(
      flatbuffers::FlatBufferBuilder *fbb, bool residuals, bool corners) const;

  void LoadStore();
  void WriteStore();
  std::vector<NamedBoard> Boards() const;

  // The starting guess at the intrinsics: the current calibration's, or a 60
  // degree field of view.
  void UpdateGuess();

  aos::EventLoop *const event_loop_;
  const Options options_;

  aos::Sender<calibration::Status> status_sender_;
  aos::Sender<calibration::Session> session_sender_;
  aos::Fetcher<CameraConstants> constants_fetcher_;
  std::map<int, aos::Fetcher<CameraImage>> image_fetchers_;
  std::map<int, aos::Sender<foxglove::ImageAnnotations>> annotation_senders_;
  std::map<int, aos::Sender<StoreCameraInfo>> store_senders_;
  std::map<int, aos::Fetcher<CameraStatus>> camera_status_fetchers_;
  aos::TimerHandler *timer_;

  // What's kept between sessions.
  std::vector<NamedBoard> saved_boards_;
  std::map<int, BoardSpec> last_boards_;
  std::map<int, Optics> lenses_;
  // The Exposure tab's session; made once the senders it draws with are.
  std::optional<TuningSession> tuning_;
  // How the focus targets printed, and each camera's last focus record.
  PrintScale print_scale_;
  std::map<int, aos::FlatbufferDetachedBuffer<calibration::FocusRecord>>
      focus_records_;
  // Focusing: the targets in the last frame, and each sheet's least blur
  // since the last RESET_BEST.
  std::vector<FocusTargetMeasurement> targets_;
  std::map<int, double> best_blur_;
  int target_captures_ = kDefaultTargetCaptures;

  // The session.
  std::string session_id_;
  calibration::SessionState state_ = calibration::SessionState::IDLE;
  int camera_ = -1;
  std::string camera_id_;
  // The page's state for this session: see Session.page_state.
  std::string page_state_;
  BoardSpec board_;
  cv::Ptr<cv::aruco::CharucoBoard> cv_board_;
  std::string board_image_path_;
  std::optional<aos::FlatbufferDetachedBuffer<calibration::CameraCalibration>>
      current_;
  // The starting guess at the lens; no camera matrix until there is one.
  CameraLens guess_;
  cv::Size image_size_;
  std::vector<StoredCapture> captures_;
  // Numbers the session's images.
  int next_image_ = 0;
  std::string images_download_path_;
  int images_exported_ = 0;
  // What's known of the lens, once the image's size is: see LensEstimate.
  std::optional<LensEstimate> estimate_;
  // The pose to ask for next, and the centres of targets skipped.
  std::optional<BoardTarget> target_;
  std::vector<cv::Point2f> skipped_;
  std::mt19937 random_{1};
  bool capture_next_ = false;
  std::optional<Solved> solved_;
  std::optional<std::future<absl::StatusOr<IntrinsicsSolution>>> solving_;
  int solving_captures_ = 0;
  // Counts changes to the captures, and which the solve running, the last
  // solve, and the last failed solve were of.
  int captures_version_ = 0;
  int solving_version_ = -1;
  int solved_version_ = -1;
  int failed_version_ = -1;
  // captures_version_ when this session started: solves before are another
  // session's.
  int session_version_ = 0;
  std::string solve_error_;
  // Storing the solve in the camera's flash: how it's going, the sequence
  // camera_reader will answer with and when it was asked, and why it failed.
  calibration::FlashState flash_state_ = calibration::FlashState::NONE;
  int flash_sequence_ = 0;
  aos::monotonic_clock::time_point flash_sent_;
  std::string flash_error_;

  // The last frame looked at.
  calibration::FrameVerdict verdict_ = calibration::FrameVerdict::NO_IMAGE;
  int corners_ = 0;
  // Its corners, to measure the next frame's motion against.
  std::vector<int> last_ids_;
  std::vector<cv::Point2f> last_corners_;
  // How far its corners moved from the frame before, in pixels, and whether
  // that's still.
  double motion_px_ = 0.0;
  bool still_ = false;
  // How much capturing it would shrink the mean uncertainty, 0 to 1; NaN
  // without a pose.
  double view_gain_ = 0.0;
  // The board's outline in it, and how much of the target's it covers
  // (intersection over union).
  std::optional<std::array<cv::Point2f, 4>> board_outline_;
  double on_target_ = 0.0;
  // How near its nearest corner is, meters; NaN without a pose.
  double nearest_m_ = 0.0;
  double farthest_m_ = 0.0;
  aos::monotonic_clock::time_point last_image_time_ =
      aos::monotonic_clock::min_time;
  int64_t last_image_timestamp_ns_ = -1;

  // Validation: the checks asked for, and each calibration's measurements.
  std::vector<calibration::ValidationCheck> checks_;
  std::vector<LensChecks> validations_;

  std::string error_;
  int ticks_ = 0;
  // Status couldn't be sent, too soon after the last: it's sent on the next
  // tick.
  bool status_due_ = false;
  bool session_dirty_ = true;
  int session_sequence_ = 0;
  aos::monotonic_clock::time_point last_session_sent_ =
      aos::monotonic_clock::min_time;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_CALIBRATION_SERVER_LIB_H_
