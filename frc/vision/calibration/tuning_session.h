#ifndef FRC_VISION_CALIBRATION_TUNING_SESSION_H_
#define FRC_VISION_CALIBRATION_TUNING_SESSION_H_

#include <array>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ImageAnnotations_generated.h"
#include "aos/events/event_loop.h"
#include "aos/flatbuffers.h"
#include "frc/vision/calibration/board_exposure.h"
#include "frc/vision/calibration/calibration_command_generated.h"
#include "frc/vision/calibration/calibration_status_generated.h"
#include "frc/vision/calibration/tuning.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_settings_generated.h"
#include "frc/vision/vision_generated.h"

namespace frc::vision {

// Runs the Exposure tab for one camera, inside of calibration_server.  It tries
// settings on the camera, measures the AprilTags and a color chart in raw Bayer
// images, and solves for the analog gain, white balance, white level and color
// matrix.  Then it checks the processed image, and saves the settings.
//
// It sends the camera all of its settings on /cameraN CameraStreamSettings.
// Those are the camera's constants, with the robot's saved settings merged over
// them, and then the settings being tried over that.
//
// While it needs raw images, it sets kayeton.video_type to RAW.  Nothing
// decodes the camera's images then, so this sends a full size preview on
// /cameraN/gray instead.  The preview has the white balance, color matrix and
// white level being tried applied in software.  It draws the tags and the chart
// on /cameraN/calibration.
//
// All of the robot's cameras share one shutter and analog gain.  gain_limits()
// has the highest gain that each camera could use when it was saved, and this
// won't pick a gain above the limits of the other cameras.  calibration_server
// saves those limits.
class TuningSession {
 public:
  struct Options {
    std::vector<int> cameras;
    // The file with the robot's saved settings, as SavedCameraSettings JSON.
    // field_side_exposure_adjuster uses the same file.
    std::string settings_file;
  };

  // Makes the senders and fetchers, so this must be called before the event
  // loop runs.  Drawings are sent with calibration_server's
  // `annotation_senders`.  `constants` and `annotation_senders` must outlive
  // this.
  TuningSession(aos::EventLoop *event_loop, Options options,
                aos::Fetcher<CameraConstants> *constants,
                std::map<int, aos::Sender<foxglove::ImageAnnotations>>
                    *annotation_senders);

  // The gain limits of a plain camera, which is one with only a shutter and a
  // gain, like a ThriftyCam.  It has no raw images, so its tags are measured in
  // its normal images.  Only the shutter and gain are tried and saved.  The
  // gain is in the camera's own units.
  struct Plain {
    int gain_min = 0;
    int gain_max = 0;
  };

  // Returns whether `camera` has the channels that tuning needs.
  bool CanTune(int camera) const { return cameras_.contains(camera); }
  // Starts tuning `camera` from its saved settings.  Set `plain` if it's a
  // plain camera.
  void Start(int camera, std::optional<Plain> plain);
  // Stops tuning.  This sends the camera its saved settings, so any that
  // weren't saved are lost.
  void Stop();
  bool running() const { return camera_.has_value(); }

  // The next three are for a camera that isn't being tuned.  Calibration uses
  // them to keep the board well lit.
  //
  // Returns the camera's saved shutter and gain.  A plain camera's gain isn't a
  // ratio, so it's returned as 1.  Returns nullopt for a plain camera that sets
  // its own exposure.
  std::optional<Exposure> SavedExposure(int camera, bool plain) const;
  // Sends the camera its saved settings, with the shutter and gain replaced by
  // `exposure`.  A plain camera's gain isn't changed.  Returns false if it
  // couldn't be sent, because the channel only takes a few messages a second.
  bool SendExposure(int camera, const Exposure &exposure, bool plain);
  // Sends the camera its saved settings.  Returns false if they couldn't be
  // sent.
  bool SendSaved(int camera);

  // Handles a tuning command.  Returns an error message, or "" if it worked.
  std::string HandleCommand(const calibration::Command &command);

  // Processes the newest image.  Sends the settings if they changed, and at
  // least once a second.  Call this periodically.
  void Tick();

  // Packs the status for the web page.
  flatbuffers::Offset<calibration::TuningStatus> PackStatus(
      flatbuffers::FlatBufferBuilder *fbb) const;

  // The highest analog gain code that each camera could use when it was saved,
  // by camera number.
  std::map<int, int> &gain_limits() { return gain_limits_; }

  // The settings being tried.
  struct Settings {
    uint32_t shutter_us = 1500;
    int analog_gain_code = 0x20;
    std::array<int, 3> white_balance = {64, 64, 64};
    double white_level = 1000;
    std::optional<tuning::ColorMatrix> color_matrix;
    int noise_filter = 0;
    int sharpness = 0;
    // Only for a plain camera, in its own units.
    int gain = 0;
  };

  const Settings &settings() const { return settings_; }

 private:
  struct Camera {
    aos::Sender<CameraStreamSettings> settings_sender;
    aos::Sender<CameraImage> preview_sender;
    aos::Fetcher<CameraImage> raw_fetcher;
    aos::Fetcher<CameraImage> gray_fetcher;
  };

  // The colors measured from a chart.
  struct ChartCapture {
    // The mean red, green and blue of each patch, above black.
    std::vector<std::array<double, 3>> patches;
    // The shutter time times the gain that it was captured with.
    double exposure;  // shutter_us * gain
  };

  // What VERIFY has measured so far.
  struct Verify {
    int frames = 0;
    // The corners of each tag in each frame, by the tag's id.
    std::map<int, std::vector<std::array<cv::Point2f, 4>>> corners;
    // The pixels in the white ring and black border of the brightest tag.  The
    // noise is measured on these.
    std::vector<cv::Point> white_pixels, black_pixels;
    // For each of those pixels, the sum of its values, its value in the last
    // frame, and the sum of its squared differences between consecutive frames.
    // The noise comes from the differences.  A tag that swings slowly barely
    // changes between two frames, so its motion doesn't add to the noise.
    std::vector<double> white_sum, black_sum, white_last, black_last,
        white_diff2, black_diff2;
    int noise_frames = 0;
    // How many differences have been added up.
    int noise_diffs = 0;
    // Whether the next frame directly follows the last one that was sampled.
    // It's false after some were skipped.
    bool follows = false;
    // The mean red, green and blue of the brightest tag's white ring, from 0 to
    // 255.
    std::array<double, 3> tag_white = {0, 0, 0};
    // The number of tags found in all of the frames together.
    int detections = 0;
  };

  // Returns the camera's constants with the robot's saved settings merged over
  // them.
  aos::FlatbufferDetachedBuffer<CameraStreamSettings> SavedSettings(
      int camera) const;
  // Returns SavedSettings() with the settings being tried merged over them.
  aos::FlatbufferDetachedBuffer<CameraStreamSettings> TriedSettings() const;
  // Sends the camera TriedSettings().
  void SendSettings();
  // Marks the settings to be sent on the next tick.
  void Changed();
  // Converts a camera's stream settings to Settings.
  static Settings SettingsOf(const CameraStreamSettings &s, bool plain);
  // Returns whether the settings being tried differ from the saved ones.
  bool Unsaved() const;
  // Sets the gain from the last measurement of the tags.  Returns an error if
  // there aren't any.
  std::string SolveGain();
  // Moves a plain camera's gain closer to the right one.  We don't know how its
  // gain relates to its brightness, so this has to be repeated.  Returns an
  // error if there are no tags.
  std::string StepPlainGain();

  // Each of these processes one image.  The first measures the tags, black
  // level and chart in a raw image.  The second finds the tags in a processed
  // one, and measures them for VERIFY.
  void LookAtRaw(const CameraImage &image);
  void LookAtProcessed(const CameraImage &image);
  // Adds a processed frame to the noise measurement.
  void SampleNoise(const CameraImage &image);
  // Starts VERIFY, and the timer that measures the noise.
  void StartVerify();
  // Samples the noise in every new frame, until there are enough.
  void NoiseTick();
  // Sends the preview of a raw image.
  void SendPreview(const tuning::Bayer &bayer, const CameraImage &image);
  // Draws a box around the white ring of each tag in `tags`, and the chart's
  // patches, on the frame taken at `monotonic_ns`.
  void SendAnnotations(int64_t monotonic_ns,
                       const std::vector<std::array<cv::Point2f, 4>> &tags);
  // Returns the color matrix being tried, or the factory one if there is none.
  tuning::ColorMatrix Matrix() const;
  // Returns the color error of each patch in the captured chart, with the
  // settings being tried.
  std::vector<double> ChartErrors() const;

  aos::EventLoop *const event_loop_;
  const Options options_;
  aos::Fetcher<CameraConstants> *const constants_;
  std::map<int, Camera> cameras_;
  std::map<int, aos::Sender<foxglove::ImageAnnotations>> *const
      annotation_senders_;
  std::map<int, int> gain_limits_;

  std::optional<int> camera_;
  std::optional<Plain> plain_;
  Settings settings_;
  bool raw_ = true;
  // The settings when the session started, or when they were last saved.
  std::optional<Settings> saved_settings_;
  // The black level, whether it was measured or is the default, and the noise
  // that was measured with it, in raw values.
  double black_ = tuning::kDefaultBlack;
  bool black_measured_ = false;
  double read_noise_ = 0;
  bool measure_black_ = false;
  // The first of the two frames that the black level is measured from.
  std::vector<uint8_t> last_raw_;

  std::vector<tuning::TagMeasurement> tags_;
  // The tags that were found last, and when to look for them again.  See
  // kFindTagsEvery.
  std::vector<tuning::Tag> found_tags_;
  aos::monotonic_clock::time_point find_tags_at_ =
      aos::monotonic_clock::min_time;
  // The gain that tags_ was measured at.
  double tags_gain_ = 1;
  // A histogram of the tags' pixels, with 64 bins each for red, green and blue.
  std::array<std::array<uint32_t, 64>, 3> histogram_{};

  bool look_for_chart_ = false;
  aos::monotonic_clock::time_point chart_deadline_;
  std::optional<tuning::Chart> chart_;
  // When to stop drawing the chart's patches.
  aos::monotonic_clock::time_point chart_shown_until_ =
      aos::monotonic_clock::min_time;
  std::optional<ChartCapture> chart_capture_;

  std::optional<Verify> verify_;
  // Reads every processed frame while VERIFY measures the noise.  Tick() isn't
  // called often enough for that, because /cameraN/gray only keeps 100 ms of
  // frames.
  aos::TimerHandler *noise_timer_ = nullptr;
  bool noise_active_ = false;
  // The timestamp of the last processed frame that Tick() looked at.
  int64_t looked_at_ns_ = -1;

  // Buffers for the preview, kept so that they aren't allocated for every
  // frame.
  cv::Mat raw16_, bgr16_;
  // The next step of AUTO_TUNE, and when to run it.  It waits until the frames
  // show the change from the last step.
  calibration::AutoStep auto_step_ = calibration::AutoStep::NONE;
  // Whether AUTO_TUNE has started solving for the gain, and is waiting for it
  // to settle.
  bool auto_gain_started_ = false;
  // The gain code that was last sent to the camera.
  int sent_gain_code_ = -1;
  // The shutter and gain that were last sent to a plain camera.
  std::pair<uint32_t, int> sent_plain_ = {0, -1};
  // The shutter and gain that a plain camera's tags_ were measured at.
  std::pair<uint32_t, int> tags_plain_ = {0, -1};
  // When the gain last changed.  Frames taken before it settles still have the
  // old gain.
  aos::monotonic_clock::time_point gain_sent_at_ =
      aos::monotonic_clock::min_time;
  // How many more times to solve for the gain.  Each solve waits until the tags
  // are measured at the gain that the last one set.  One solve isn't enough if
  // the tags were clipped, because clipped tags look darker than they are.
  int gain_passes_ = 0;
  aos::monotonic_clock::time_point auto_at_;
  aos::monotonic_clock::time_point last_sent_ = aos::monotonic_clock::min_time;
  // Whether the settings have changed since they were last sent.
  bool send_due_ = false;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_TUNING_SESSION_H_
