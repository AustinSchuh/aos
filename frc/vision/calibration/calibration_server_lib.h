#ifndef FRC_VISION_CALIBRATION_CALIBRATION_SERVER_LIB_H_
#define FRC_VISION_CALIBRATION_CALIBRATION_SERVER_LIB_H_

#include <array>
#include <atomic>
#include <deque>
#include <filesystem>
#include <future>
#include <map>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "opencv2/core.hpp"

#include "ImageAnnotations_generated.h"
#include "aos/events/event_loop.h"
#include "aos/flatbuffers.h"
#include "aos/util/status.h"
#include "frc/vision/calibration/board_pose.h"
#include "frc/vision/calibration/calibration_command_generated.h"
#include "frc/vision/calibration/calibration_session_generated.h"
#include "frc/vision/calibration/calibration_status_generated.h"
#include "frc/vision/calibration/charuco_detector.h"
#include "frc/vision/calibration/focus_range.h"
#include "frc/vision/calibration/focus_target.h"
#include "frc/vision/calibration/intrinsics_solver.h"
#include "frc/vision/calibration/lens_estimate.h"
#include "frc/vision/calibration/next_target.h"
#include "frc/vision/calibration/split_check.h"
#include "frc/vision/calibration/tuning_session.h"
#include "frc/vision/calibration/validation.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_status_generated.h"
#include "frc/vision/store_camera_info_generated.h"
#include "frc/vision/util/charuco_board.h"
#include "frc/vision/util/corner_matching.h"
#include "frc/vision/vision_generated.h"

namespace frc::vision {

// Builds the overlay that camera_streamer draws on the frame taken at `time`.
//
// `detection` has the corners that were found.  They are cyan if the board has
// a pose, and yellow if not.  The dimly lit places in detection.dim are orange.
//
// `board` is where the board is, and `target` is where to hold it next.  Both
// are from ProjectBoardLines(), and nothing is drawn for an empty one.  The
// board's outline is cyan.  The target's is yellow on black, with thin lines
// across it.  It's dashed, or solid if `on_target`.
flatbuffers::Offset<foxglove::ImageAnnotations> BuildCalibrationAnnotations(
    flatbuffers::FlatBufferBuilder *fbb, aos::monotonic_clock::time_point time,
    const CharucoDetection &detection,
    const std::vector<std::vector<cv::Point2f>> &target, bool on_target,
    const std::vector<std::vector<cv::Point2f>> &board = {});

// Runs one session on one camera at a time, for the vision page.
//
// A session calibrates the camera's intrinsics, focuses its lens, or tunes its
// exposure and color (see TuningSession).  To calibrate, this finds the board
// in the /cameraN/gray images, captures the views worth keeping, solves for the
// lens, and saves the calibration.
//
// It takes Command messages on /calibration, and sends Status and Session
// messages there.  It also sends an overlay for each frame on
// /cameraN/calibration, for camera_streamer to draw on the video.
//
// SessionState says what a session is doing.  The comment on the constructor in
// the .cc describes how that changes, and what runs on other threads.
class CalibrationServer {
 public:
  struct Options {
    // The name of the node with the cameras, as calibrations record it.
    std::string node_name = "orin";
    uint16_t team_number = 0;
    // The numbers of the cameras it may calibrate.
    std::vector<int> cameras = {0, 1, 2, 3};
    // The folder to save calibrations in.
    std::string calibration_folder = "/home/pi/calibration";
    // The folder that robot_server serves calibration files from, and the URL
    // path it serves that folder at.
    std::string www_folder = "www/calibration";
    std::string www_path = "/calibration";
    // The file that keeps the saved boards and the last choices, a BoardStore
    // as JSON.
    std::string board_store = "/home/pi/calibration/boards.json";
    // How often Tick() runs.
    std::chrono::milliseconds period = std::chrono::milliseconds(100);
    // How often to look for the board while collecting captures.  This is
    // faster, to guide whoever is holding the board.
    std::chrono::milliseconds collecting_period = std::chrono::milliseconds(33);
    // The size of the AprilTags for the TWO_TAG check, in meters, between the
    // outer edges of their black squares.
    double tag_size = 6.5 * 0.0254;
    // The file with the robot's saved camera settings, for the Exposure tab.
    // field_side_exposure_adjuster keeps them there.
    std::string camera_settings_file = "/home/pi/camera_settings.json";
    // The goal for the lens's uncertainty, in pixels, as the mean over the
    // worst tenth of the image.  This is only reported in Status.  Reaching it
    // doesn't stop collecting.
    //
    // Going past this helps little.  Getting from 0.5 to 0.4 takes half as many
    // captures again, and the lenses from two sessions are about this far
    // apart.
    double good_px = 0.5;
    // A pose away from the target is captured right away only if its gain is at
    // least this fraction of the target's.  Otherwise it has to be held for a
    // while.
    //
    // When any pose that helped was captured, half of them told less than half
    // as much as the target would have.  Sessions took twice as many captures.
    double least_of_target = 0.7;
    // The fewest captures to solve from.  In real sessions, solves from 10
    // captures were about a pixel off.  With fewer than that, they were worse.
    int least_to_solve = 10;
    // The fewest captures that a solve needs before it's saved or flashed.
    // This is also the fewest to aim for.  From here on, CheckBySplitting can
    // tell how far off the solve is.
    int least_to_save = kLeastToSplit;
  };

  CalibrationServer(aos::EventLoop *event_loop, Options options);
  ~CalibrationServer();

  // The default target number of captures.
  static constexpr int kDefaultTargetCaptures = 40;

 private:
  struct StoredCapture {
    int64_t monotonic_timestamp_ns;
    CharucoCapture capture;
    cv::Vec3d rvec;
    cv::Vec3d tvec;
    // The path of its image, a PNG in the session's folder.  Empty if it
    // couldn't be written.
    std::string image_file;
    // The mean uncertainty just after this was captured, in pixels.
    double uncertainty_px = 0.0;
    // The corners after CornerMatcher::Refine located them again, and the lens
    // that it used.
    // nullopt until a solve has done that.
    std::optional<CharucoCapture> matched;
    CameraLens matched_with;

    // Returns the most accurate corners there are, to solve from.
    const CharucoCapture &best() const {
      return matched.has_value() ? *matched : capture;
    }
  };

  // The result of a solve on another thread.
  struct SolveResult {
    aos::Result<IntrinsicsSolution> solution;
    // The captures whose corners were located again, and the lens that was
    // used.  The timestamp says which capture each one is.
    struct Matched {
      int64_t monotonic_timestamp_ns;
      CharucoCapture capture;
    };
    std::vector<Matched> matched;
    CameraLens matched_with;
  };

  // Solves for the lens, uses that lens to locate the corners more accurately,
  // and solves again.  `seed` is the lens to start from.
  //
  // This runs on another thread.  It's static so that it can't use any members.
  static SolveResult Solve(const calibration::BoardSpecT &board,
                           std::vector<StoredCapture> captures,
                           cv::Size image_size, const CameraLens &seed);

  // What validation has measured for one calibration.
  struct LensChecks {
    std::string name;
    Lens lens;
    ValidationGrid straightness_px;
    ValidationGrid rigidity_mm;
    ValidationGrid rigidity_deg;
    TagPairTracker tags;
  };

  // A successful solve.
  struct Solved {
    IntrinsicsSolution solution;
    aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> calibration;
    // How many captures it was solved from.
    int captures;
    // Whether it passes ValidateCalibration(), and why not.
    aos::Status validation;
    // Where Save() wrote it, and the URL path to download it from.  Empty until
    // then.
    std::string saved_path;
    std::string download_path;
  };

  // Runs a command, and then sends a Session and a Status.
  void HandleCommand(const calibration::Command &command);
  // Runs a command.  Returns why, if it's refused.
  [[nodiscard]] aos::Status Execute(const calibration::Command &command);
  // Starts a session, in place of the last one.
  [[nodiscard]] aos::Status Start(const calibration::Command &command);
  // Switches to `board`, and draws a picture of it to print.  Fails if there
  // are captures of another board.
  [[nodiscard]] aos::Status UseBoard(const calibration::BoardSpecT &board);
  // Returns the ID stored in the camera's flash, or empty if there isn't a
  // valid one.
  std::string FlashedCameraId();
  // Writes the solved calibration to calibration_folder, and a copy to
  // www_folder.  It fails if the calibration doesn't pass validation, unless
  // `force` is set.
  [[nodiscard]] aos::Status Save(bool force);
  // Asks camera_reader to store the solved calibration in the camera's flash.
  // `force` is the same as for Save().
  [[nodiscard]] aos::Status Flash(bool force);
  // Builds the solved calibration, with `now` as its time.  Fails if there is
  // no solve or no camera ID.  Also fails if it doesn't pass validation, unless
  // `force` is set.
  [[nodiscard]] aos::Result<
      aos::FlatbufferDetachedBuffer<calibration::CameraCalibration>>
  SolvedCalibration(bool force, aos::realtime_clock::time_point now) const;
  // Checks whether camera_reader has answered the last Flash().
  void CheckFlash();
  // Zips the captures' images, for robot_server to serve.
  [[nodiscard]] aos::Status ExportImages();
  // Returns the folder for this session's images.
  std::filesystem::path SessionFolder() const;

  // Runs every `period`.  Picks up finished work, starts more, and sends the
  // messages that are due.  It also looks at the newest image, unless
  // Collecting() is true.
  void Tick();
  // Returns true in COLLECTING and SOLVED, the states that capture views.
  // LookWhileCollecting() looks at the images then, and not Tick().
  bool Collecting() const;
  // Looks at the camera's newest image, if it hasn't been looked at yet.
  void LookAtNewest();
  // Runs every `collecting_period`.  If Collecting(), looks at the newest image
  // and sends a Status.
  void LookWhileCollecting();
  // Finds the board in `image`, draws the overlay, and captures the view if
  // it's worth keeping.
  void LookAtImage(const CameraImage &image);
  // Returns the range of the camera's gain, if it only has a shutter and a gain
  // to set.  Returns nullopt for a KAYETON camera, or if there hasn't been a
  // CameraStatus from the camera yet.
  std::optional<TuningSession::Plain> PlainCamera();
  // Adjusts the camera's exposure to light the board well.
  void LightBoard(const cv::Mat &gray, const CharucoDetection &detection);
  // Sets the camera back to its saved exposure, if LightBoard() was adjusting
  // it.
  void RestoreExposure();
  // Measures the focus targets in `gray`, which was taken at `time`, and draws
  // them.
  void LookForFocus(const cv::Mat &gray, aos::monotonic_clock::time_point time);
  // Picks up the solve from the other thread, if it has finished.
  void CollectSolve();
  // Starts solving the captures on another thread.
  void StartSolve();
  // Starts a solve if the captures have changed since the last one, and none is
  // running.  This way there is always a solve of nearly all of them.
  void MaybeSolve();
  // Picks up the split check from the other thread, if it has finished.  Then
  // starts one for the last solve, if it hasn't had one.
  void CheckSplits();
  // Updates what depends on captures_, after some have been removed.
  void CapturesChanged();
  // Returns where the inner corners `ids` are on the board, in meters.
  std::vector<cv::Point3f> ObjectPoints(const std::vector<int> &ids) const;
  // Returns the lens that every calibration starts from.  It has no distortion
  // coefficients, and its center is the middle of the image.
  CameraLens RoughGuess() const;
  // Rebuilds estimate_ from RoughGuess() and every capture, and picks a new
  // target.
  void RebuildEstimate();
  // Picks the next pose to ask for.
  void NewTarget();
  // Returns the least gain that gets a pose captured without being on the
  // target or held for a while.
  double LeastGain() const;
  // Returns which uncertainty the gains are about.  It's the mean over the
  // image until there are target_captures_ captures, and then the worst part of
  // the image.
  LensEstimate::Objective Objective() const;
  // Returns true if too much of the board was dimly lit in the last frame.
  bool BadLight() const;
  // Returns the distances in focus, or nullopt if the camera's lens isn't
  // known.
  std::optional<FocusRange> Focus() const;
  // Sets the camera's lens and sensor, and saves them.  Fails if a value is out
  // of range.
  [[nodiscard]] aos::Status SetLens(const calibration::LensSpec &lens);

  // Starts validating with the checks in `command`.
  [[nodiscard]] aos::Status Validate(const calibration::Command &command);
  // Runs the checks on a frame, and adds the results to validations_.
  void Measure(const cv::Mat &gray, const CharucoDetection &detection);
  // Returns true if `check` was asked for.
  bool Checking(calibration::ValidationCheck check) const;
  flatbuffers::Offset<
      flatbuffers::Vector<flatbuffers::Offset<calibration::LensValidation>>>
  PackValidation(flatbuffers::FlatBufferBuilder *fbb) const;

  void SendStatus();
  // Sends the Session if it has changed.  Unless session_now_ is set, this
  // waits until a second after the last one.
  void MaybeSendSession();
  void SendSession();
  // Packs the session.  `residuals` includes each corner's error in the solve,
  // and `corners` includes the captures' corners.
  flatbuffers::Offset<calibration::Session> PackSession(
      flatbuffers::FlatBufferBuilder *fbb, bool residuals, bool corners) const;

  // These read and write options_.board_store.
  void LoadStore();
  void WriteStore();
  // Returns the presets and then the saved boards.
  std::vector<NamedBoard> Boards() const;

  // Sets guess_, and rebuilds the estimate.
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
  aos::TimerHandler *collecting_timer_;

  // These are kept between sessions, in options_.board_store.  The maps are by
  // camera number.
  std::vector<NamedBoard> saved_boards_;
  std::map<int, calibration::BoardSpecT> last_boards_;
  std::map<int, calibration::LensSpecT> lenses_;
  // The Exposure tab's session.  The constructor makes it after the senders
  // that it draws with.
  std::optional<TuningSession> tuning_;
  // Keeps the board well lit.  This is set while LightBoard() is adjusting the
  // camera's exposure.
  std::optional<BoardExposure> board_exposure_;
  // How big the focus targets printed, and each camera's last focus record.
  PrintScale print_scale_;
  std::map<int, aos::FlatbufferDetachedBuffer<calibration::FocusRecord>>
      focus_records_;
  // The focus targets in the last frame, and the least blur seen on each sheet
  // since the last RESET_BEST.
  std::vector<FocusTargetMeasurement> targets_;
  std::map<int, double> best_blur_;
  int target_captures_ = kDefaultTargetCaptures;

  // The session.
  std::string session_id_;
  calibration::SessionState state_ = calibration::SessionState::IDLE;
  int camera_ = -1;
  std::string camera_id_;
  // The page's own state.  See Session.page_state.
  std::string page_state_;
  calibration::BoardSpecT board_ = DefaultBoard();
  std::string board_image_path_;
  std::optional<aos::FlatbufferDetachedBuffer<calibration::CameraCalibration>>
      current_;
  // The current calibration if there is one, and otherwise RoughGuess().  This
  // is for measuring focus targets, and for checking the current calibration.
  // Its camera matrix is empty until there is one.
  CameraLens guess_;
  cv::Size image_size_;
  std::vector<StoredCapture> captures_;
  // The number of the next image to save.
  int next_image_ = 0;
  std::string images_download_path_;
  int images_exported_ = 0;
  // What the captures say about the lens so far.  Set once the image's size is
  // known.
  std::optional<LensEstimate> estimate_;
  // The pose to ask for next.
  std::optional<BoardTarget> target_;
  // Whether the target has the board on its side, and how many captures there
  // were when that last changed.
  bool on_its_side_ = false;
  int turned_at_ = 0;
  // The centers of the targets that were skipped, in pixels.  New targets stay
  // away from these.
  std::vector<cv::Point2f> skipped_;
  std::mt19937 random_{1};
  // CAPTURE sets this, to capture the next frame with a pose.
  bool capture_next_ = false;
  // START sets this if it has `hold`.  Nothing is captured until COLLECT, so
  // that the board and camera can be entered first.
  bool holding_ = false;
  // The last solve that worked.
  std::optional<Solved> solved_;
  // The solve running on another thread, and how many captures it has.
  std::optional<std::future<SolveResult>> solving_;
  int solving_captures_ = 0;
  // captures_version_ counts the changes to captures_.  The others are its
  // value for the solve that's running, the last solve that worked, and the
  // last one that failed.
  int captures_version_ = 0;
  int solving_version_ = -1;
  int solved_version_ = -1;
  int failed_version_ = -1;
  // captures_version_ when this session started.  Solves of an older version
  // are from an earlier session.
  int session_version_ = 0;
  // Why the last solve failed, or empty.
  std::string solve_error_;
  // The last split check that finished.  It's of an earlier solve until the
  // last solve's is done.
  std::optional<SplitCheck> split_check_;
  // The captures_version_ of the last split check that was started.
  int split_version_ = -1;
  // Tells the thread in splitting_ to stop early.
  std::atomic<bool> stop_splitting_ = false;
  // The split check running on another thread.  Destroying this waits for the
  // thread, which uses stop_splitting_.  So it has to be declared after that.
  std::optional<std::future<std::optional<SplitCheck>>> splitting_;
  // Whether the solve has been stored in the camera's flash.
  calibration::FlashState flash_state_ = calibration::FlashState::NONE;
  // The number of the last request to camera_reader, which its answer repeats.
  int flash_sequence_ = 0;
  // When that was sent.
  aos::monotonic_clock::time_point flash_sent_;
  // Why storing it failed, or empty.
  std::string flash_error_;

  // What was found in the last frame.
  calibration::FrameVerdict verdict_ = calibration::FrameVerdict::NO_IMAGE;
  int corners_ = 0;
  // How many of the board's corners are dimly lit.
  int dim_ = 0;
  // When LookWhileCollecting() last looked at an image.
  aos::monotonic_clock::time_point looked_at_ = aos::monotonic_clock::min_time;
  // Finds the board, by following it from frame to frame.
  std::optional<CharucoFollower> follower_;
  // The corners in the last few frames, oldest first.  The next frame's motion
  // is measured against them.
  struct Seen {
    aos::monotonic_clock::time_point time;
    CharucoCapture capture;
  };
  std::deque<Seen> seen_;
  // How far the corners moved over kStillOver, in pixels, and whether that
  // counts as still.
  double motion_px_ = 0.0;
  bool still_ = false;
  // When still_ last became true.
  aos::monotonic_clock::time_point still_since_ =
      aos::monotonic_clock::min_time;
  // How much capturing the last frame would shrink the uncertainty, from 0 to
  // 1.  Objective() says which uncertainty.  NaN without a pose.
  double view_gain_ = 0.0;
  // The board's outline in the image, and how much of the target's outline it
  // covers (intersection over union).
  std::optional<std::array<cv::Point2f, 4>> board_outline_;
  double on_target_ = 0.0;
  // How the board has to tilt to match the target, in degrees.  See
  // TiltBetween().
  std::optional<cv::Vec2d> tilt_;
  // These three are only valid when tilt_ is set.
  //
  // How far the board is turned from the target in its own plane, in degrees.
  double turn_ = 0.0;
  // How much farther away the board's middle is than the target's, in meters.
  double away_m_ = 0.0;
  // The smallest away_m_ with every corner that was found in focus.  nullopt if
  // the lens isn't known.
  std::optional<double> sharp_from_m_;
  // The distances to the nearest and farthest corners that were found, along
  // the camera's axis, in meters.  NaN without a pose.
  double nearest_m_ = 0.0;
  double farthest_m_ = 0.0;
  aos::monotonic_clock::time_point last_image_time_ =
      aos::monotonic_clock::min_time;
  int64_t last_image_timestamp_ns_ = -1;

  // The checks that VALIDATE asked for, and the results for each calibration.
  std::vector<calibration::ValidationCheck> checks_;
  std::vector<LensChecks> validations_;

  // Why the last command failed, or empty.
  std::string error_;
  // How many times Tick() has run.
  int ticks_ = 0;
  // A Status should go out on the next Tick().  Either a new Session was just
  // sent, or the last Status was too soon after the one before it to send.
  bool status_due_ = false;
  // The session has changed since it was last sent.
  bool session_dirty_ = true;
  // The page is waiting for that change, so send it without waiting for a
  // second to pass.  Commands and the first image set this.
  bool session_now_ = false;
  // How many Sessions have been sent.
  int session_sequence_ = 0;
  aos::monotonic_clock::time_point last_session_sent_ =
      aos::monotonic_clock::min_time;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_CALIBRATION_SERVER_LIB_H_
