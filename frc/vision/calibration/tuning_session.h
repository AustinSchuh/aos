#ifndef FRC_VISION_CALIBRATION_TUNING_SESSION_H_
#define FRC_VISION_CALIBRATION_TUNING_SESSION_H_

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ImageAnnotations_generated.h"
#include "aos/events/event_loop.h"
#include "aos/flatbuffers.h"
#include "frc/vision/calibration/calibration_command_generated.h"
#include "frc/vision/calibration/calibration_status_generated.h"
#include "frc/vision/calibration/tuning.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_settings_generated.h"
#include "frc/vision/vision_generated.h"

namespace frc::vision {

// The Exposure tab's session on one camera, run by calibration_server: tries
// settings on the camera, measures its tags (and a color chart) in raw Bayer
// images, solves the gain, white balance, white level and color matrix, checks
// the processed picture, and saves.
//
// It sends the camera its whole settings on /cameraN CameraStreamSettings
// (what's saved on the robot over the constants, with what's being tried over
// that), with kayeton.video_type RAW while it wants raw images.  In raw mode
// nothing decodes the camera's images, so it sends a preview on /cameraN/gray
// instead: half size, with the white balance, color matrix and white level
// being tried applied in software, so their effect shows.  It draws the tags
// it measures, and the chart, on /cameraN/calibration.
//
// The robot's shutter and analog gain are shared by its cameras: the gain
// can't go above the most any camera saved before could take
// (gain_limits()), which calibration_server keeps.
class TuningSession {
 public:
  struct Options {
    std::vector<int> cameras;
    // Where the robot's saved settings are (SavedCameraSettings JSON, as
    // field_side_exposure_adjuster keeps them).
    std::string settings_file;
  };

  // Makes its senders and fetchers: call before the event loop runs.
  // Draws on calibration_server's `annotation_senders`.
  TuningSession(aos::EventLoop *event_loop, Options options,
                aos::Fetcher<CameraConstants> *constants,
                std::map<int, aos::Sender<foxglove::ImageAnnotations>>
                    *annotation_senders);

  // Whether `camera` has the channels to be tuned.
  bool CanTune(int camera) const { return cameras_.contains(camera); }
  // Starts tuning `camera`, from its settings as they are.
  void Start(int camera);
  // Stops: sends the camera its settings as saved (whether or not these were
  // saved), processed.
  void Stop();
  bool running() const { return camera_.has_value(); }

  // Handles a tuning command; returns what's wrong, or "".
  std::string HandleCommand(const calibration::Command &command);

  // Looks at the newest images, measures, and sends what's due.
  void Tick();

  // The status, and the annotations for /cameraN/calibration (null when
  // there's nothing to draw).
  flatbuffers::Offset<calibration::TuningStatus> PackStatus(
      flatbuffers::FlatBufferBuilder *fbb) const;

  // The most analog gain code each camera could take when saved.
  std::map<int, int> &gain_limits() { return gain_limits_; }

  // What it tries now.
  struct Settings {
    uint32_t shutter_us = 1500;
    int analog_gain_code = 0x20;
    std::array<int, 3> white_balance = {64, 64, 64};
    double white_level = 1000;
    std::optional<tuning::ColorMatrix> color_matrix;
    int noise_filter = 0;
    int sharpness = 0;
  };
  const Settings &settings() const { return settings_; }

 private:
  struct Camera {
    aos::Sender<CameraStreamSettings> settings_sender;
    aos::Sender<CameraImage> preview_sender;
    aos::Fetcher<CameraImage> raw_fetcher;
    aos::Fetcher<CameraImage> gray_fetcher;
  };

  // A captured chart: each patch's mean, red, green and blue above black, at
  // the shutter and gain it was captured at.
  struct ChartCapture {
    std::vector<std::array<double, 3>> patches;
    double exposure;  // shutter_us * gain
  };

  // What Verify gathers.
  struct Verify {
    int frames = 0;
    // Each tag's corners in each frame, by id.
    std::map<int, std::vector<std::array<cv::Point2f, 4>>> corners;
    // The brightest tag's ring and border pixels' Y, summed and squared, per
    // pixel, over its first frames.
    std::vector<cv::Point> white_pixels, black_pixels;
    // Over consecutive camera frames: each pixel's sum (for its mean), its
    // value in the last frame, and the sum of its squared frame to frame
    // differences (for its noise, which a swinging tag's slow motion
    // doesn't add to).
    std::vector<double> white_sum, black_sum, white_last, black_last,
        white_diff2, black_diff2;
    int noise_frames = 0;
    // How many differences there are, and whether the next frame follows on
    // from the last one sampled (not after a skip).
    int noise_diffs = 0;
    bool follows = false;
    std::array<double, 3> tag_white = {0, 0, 0};
    int detections = 0;
  };

  // The camera's settings as saved on the robot, over the constants.
  aos::FlatbufferDetachedBuffer<CameraStreamSettings> SavedSettings() const;
  // Those, with what's being tried over them.
  aos::FlatbufferDetachedBuffer<CameraStreamSettings> TriedSettings() const;
  void SendSettings();
  void Changed();
  // The settings a camera's stream settings say.
  static Settings SettingsOf(const CameraStreamSettings &s);
  // Whether the settings differ from what's saved.
  bool Unsaved() const;
  // Sets the gain from the tags as measured; an error if there are none.
  std::string SolveGain();

  void LookAtRaw(const CameraImage &image);
  void LookAtProcessed(const CameraImage &image);
  // Adds every processed frame to verify's noise, consecutively.
  void SampleNoise(const CameraImage &image);
  // Starts verify, and its noise timer.
  void StartVerify();
  // On the noise timer: every new processed frame, while verify wants them.
  void NoiseTick();
  void SendPreview(const tuning::Bayer &bayer, const CameraImage &image);
  // Draws each of `tags`' white rings, where the white balance and level are
  // measured, and the chart's patches, on the frame at monotonic_ns.
  void SendAnnotations(int64_t monotonic_ns,
                       const std::vector<std::array<cv::Point2f, 4>> &tags);
  // The color matrix being tried, or the factory one.
  tuning::ColorMatrix Matrix() const;
  std::vector<double> ChartErrors() const;

  aos::EventLoop *const event_loop_;
  const Options options_;
  aos::Fetcher<CameraConstants> *const constants_;
  std::map<int, Camera> cameras_;
  std::map<int, aos::Sender<foxglove::ImageAnnotations>> *const
      annotation_senders_;
  std::map<int, int> gain_limits_;

  std::optional<int> camera_;
  Settings settings_;
  bool raw_ = true;
  // The settings as saved, when the session started or last saved: what
  // there is to save is what differs from them.
  std::optional<Settings> saved_settings_;
  double black_ = tuning::kDefaultBlack;
  bool black_measured_ = false;
  double read_noise_ = 0;
  bool measure_black_ = false;
  std::vector<uint8_t> last_raw_;

  std::vector<tuning::TagMeasurement> tags_;
  // The tags last found, and when to look again: see kFindTagsEvery.
  std::vector<tuning::Tag> found_tags_;
  aos::monotonic_clock::time_point find_tags_at_ =
      aos::monotonic_clock::min_time;
  // The gain the tags were measured at.
  double tags_gain_ = 1;
  std::array<std::array<uint32_t, 64>, 3> histogram_{};

  bool look_for_chart_ = false;
  aos::monotonic_clock::time_point chart_deadline_;
  std::optional<tuning::Chart> chart_;
  std::optional<ChartCapture> chart_capture_;

  std::optional<Verify> verify_;
  // Reads every processed frame while verify measures the noise: a tick is
  // too slow for /cameraN/gray, which keeps only 100 ms of frames.
  aos::TimerHandler *noise_timer_ = nullptr;
  bool noise_active_ = false;
  // The processed frame tags were last looked for in.
  int64_t looked_at_ns_ = -1;

  // The preview's buffers, kept between frames, and the sRGB curve's table.
  cv::Mat raw16_, bgr16_, linear_, bgr8_;
  std::vector<uint8_t> srgb_table_;
  // What AUTO_TUNE sets next, once frames show the last step's change, at
  // auto_at_.
  calibration::AutoStep auto_step_ = calibration::AutoStep::NONE;
  // Auto has asked for the gain, and waits for its solves to settle.
  bool auto_gain_started_ = false;
  // The gain code last sent to the camera, and when: frames until it
  // settles were taken at the one before.
  int sent_gain_code_ = -1;
  aos::monotonic_clock::time_point gain_sent_at_ =
      aos::monotonic_clock::min_time;
  // Solves of the gain still to try, each once the tags are measured at the
  // gain the last one set: from clipped tags, one undershoots.
  int gain_passes_ = 0;
  aos::monotonic_clock::time_point auto_at_;
  aos::monotonic_clock::time_point last_sent_ = aos::monotonic_clock::min_time;
  // Settings changed since they were last sent.
  bool send_due_ = false;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_TUNING_SESSION_H_
