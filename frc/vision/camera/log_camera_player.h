#ifndef FRC_VISION_CAMERA_LOG_CAMERA_PLAYER_H_
#define FRC_VISION_CAMERA_LOG_CAMERA_PLAYER_H_

#include <chrono>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "aos/events/event_loop.h"
#include "aos/events/logging/log_reader.h"
#include "aos/events/logging/logfile_sorting.h"
#include "aos/events/logging/replay_channels.h"
#include "frc/vision/vision_generated.h"

namespace frc::vision {

// Plays the camera images in a log as if they came from live cameras.  This
// replaces camera_reader for cameras which the robot doesn't have.
//
// The log's CameraImages on /cameraN are sent on the live /cameraN, with the
// same timing as in the log.  The bytes, size and format are the logged ones.
// The capture time is when the image is sent, and the capture_uuid is new.
//
// Frames which are more than kMaxLateness late are dropped.
class LogCameraPlayer {
 public:
  // How far ahead the log is read.
  static constexpr std::chrono::milliseconds kLookahead{250};
  // How late a frame can be sent.
  static constexpr std::chrono::milliseconds kMaxLateness{50};

  struct Statistics {
    // The number of frames sent, for each of the `cameras`.
    std::vector<int> sent;
    // The number of frames dropped because they were more than kMaxLateness
    // late.
    int late = 0;
    // The number of frames which AOS refused because they were sent too fast
    // for the channel.
    int refused = 0;
    // The number of times the log has been played to its end.
    int loops = 0;
  };

  // Plays the camera numbers in `cameras` from `log_files`.  `log_node` is the
  // node in the log to play them from.  It's ignored for a single node log.
  //
  // If `loop` is true, the log starts again when it ends.  Otherwise, `on_end`
  // is called if it's set, and nothing more is sent.
  LogCameraPlayer(aos::EventLoop *event_loop,
                  std::vector<aos::logger::LogFile> log_files,
                  std::string log_node, std::vector<int> cameras, bool loop,
                  std::function<void()> on_end = nullptr);
  ~LogCameraPlayer();

  LogCameraPlayer(const LogCameraPlayer &) = delete;
  LogCameraPlayer &operator=(const LogCameraPlayer &) = delete;

  const Statistics &statistics() const { return statistics_; }

 private:
  // One frame from the log, waiting to be sent.
  struct Frame {
    // The index into cameras_.
    size_t camera;
    // When it was sent in the log, relative to the first frame of the log.
    aos::monotonic_clock::duration offset;
    int32_t rows;
    int32_t cols;
    ImageFormat format;
    std::vector<uint8_t> data;
  };

  // Opens the log from its start, to play from now.
  void StartPass();
  // Reads the log until the newest queued frame is due at least kLookahead from
  // now, or until the log ends.
  void Fill();
  // Sends the frames which are due, and schedules itself for the next one.
  void Play();
  void Send(const Frame &frame);

  // Returns when to send `frame`.
  aos::monotonic_clock::time_point Due(const Frame &frame) const {
    return pass_start_ + frame.offset;
  }

  aos::EventLoop *const event_loop_;
  const std::vector<aos::logger::LogFile> log_files_;
  const std::string log_node_;
  const std::vector<int> cameras_;
  const bool loop_;
  const std::function<void()> on_end_;
  const aos::logger::ReplayChannels replay_channels_;

  std::vector<aos::Sender<CameraImage>> senders_;
  aos::TimerHandler *const timer_;

  // The log being read, and the event loop in its simulation.
  std::unique_ptr<aos::logger::LogReader> reader_;
  std::unique_ptr<aos::EventLoop> log_event_loop_;
  bool log_done_ = false;
  // When the first frame was sent in the log.  It plays at pass_start_.
  std::optional<aos::monotonic_clock::time_point> log_first_;
  aos::monotonic_clock::time_point pass_start_;

  std::deque<Frame> frames_;
  Statistics statistics_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CAMERA_LOG_CAMERA_PLAYER_H_
