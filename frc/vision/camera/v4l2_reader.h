#ifndef FRC_VISION_CAMERA_V4L2_READER_H_
#define FRC_VISION_CAMERA_V4L2_READER_H_

#include <sys/types.h>

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>

#include "absl/log/absl_check.h"
#include "absl/types/span.h"

#include "aos/containers/ring_buffer.h"
#include "aos/events/aio.h"
#include "aos/events/event_loop.h"
#include "aos/ftrace.h"
#include "aos/realtime.h"
#include "aos/scoped/scoped_fd.h"
#include "aos/util/threaded_consumer.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_status_generated.h"
#include "frc/vision/vision_generated.h"

namespace frc::vision {

// Reads images from a V4L2 capture device (aka camera).
class V4L2ReaderBase {
 public:
  // device_name is the name of the device file (like "/dev/video0").
  // image_channel is the channel to send images on
  // settings will be used to set the image width/height,
  V4L2ReaderBase(aos::EventLoop *event_loop, std::string_view device_name,
                 std::string_view image_channel,
                 const CameraStreamSettings *settings);

  V4L2ReaderBase(const V4L2ReaderBase &) = delete;
  V4L2ReaderBase &operator=(const V4L2ReaderBase &) = delete;

  virtual ~V4L2ReaderBase() {}

  // Reads the latest image.
  //
  // Returns false if no image was available since the last image was read.
  // Call LatestImage() to get a reference to the data, which will be valid
  // until this method is called again.
  bool ReadLatestImage();

  void MaybeEnqueue();

  // Sends the latest image.
  //
  // ReadLatestImage() must have returned a non-empty span the last time it was
  // called. After calling this, the data which was returned from
  // ReadLatestImage() will no longer be valid.
  void SendLatestImage();

  const CameraImage &LatestImage() {
    Buffer *const buffer = &buffers_[saved_buffer_.index];
    return *flatbuffers::GetTemporaryPointer(*buffer->builder.fbb(),
                                             buffer->message_offset);
  }

  // Sets the exposure duration of the camera. duration is the number of 100
  // microsecond units.
  virtual void SetExposure(size_t duration);

  // Sets the sensor gain.
  virtual void SetGain(size_t gain);

  // Switches from manual to auto exposure.
  void UseAutoExposure();

  // Reads the control `id`, which is a V4L2_CID_*.  Returns nullopt if the
  // camera doesn't have it.
  std::optional<CameraControlT> GetControl(uint32_t id);

  // Returns the time between frames from VIDIOC_G_PARM, as the numerator and
  // denominator of a fraction in seconds.  Returns nullopt if the driver
  // doesn't report it.
  std::optional<std::pair<uint32_t, uint32_t>> FramePeriod();

  // What VIDIOC_QUERYCAP reported when the device was opened.
  const std::string &driver() const { return driver_; }
  const std::string &card() const { return card_; }
  const std::string &bus_info() const { return bus_info_; }

  // Returns the open device's number, for finding it in sysfs.
  dev_t device_number();

  int rows() const { return rows_; }
  int cols() const { return cols_; }

  // The number of images sent since this was constructed.
  uint64_t images_sent() const { return images_sent_; }
  // The number of frames that the driver flagged as bad since this was
  // constructed.  They aren't sent.
  int64_t error_frames() const { return error_frames_; }

  // Sets whether the camera has a color sensor.  Its MJPEG images are sent as
  // MJPEG_COLOR if so, and as MJPEG_MONO if not.  The default is mono.
  void set_color(bool color) { color_ = color; }
  bool color() const { return color_; }

 protected:
  void StreamOff();
  void StreamOn();

  // Enqueues a buffer for v4l2 to stream into (expensive).
  void EnqueueBuffer(int buffer_index);

  // Initializations that need to happen in the main thread.
  //
  // Implementations of MarkBufferToBeEnqueued should call this before calling
  // EnqueueBuffer.
  void ReinitializeBuffer(int buffer_index) {
    ABSL_CHECK_GE(buffer_index, 0);
    ABSL_CHECK_LT(buffer_index, static_cast<int>(buffers_.size()));
    buffers_[buffer_index].InitializeMessage(ImageSize());
  }

  // Submits a buffer to be enqueued later in a lower priority thread.
  // Legacy V4L2Reader still does this in the main thread.
  virtual void MarkBufferToBeEnqueued(int buffer_index);

  int Ioctl(unsigned long number, void *arg);

  // Clamps `value` to the range which the camera takes for the control `id`,
  // and warns if that changes it.  Returns `value` if the range isn't
  // available.
  int ClampToControl(uint32_t id, int value);

  bool multiplanar() const { return multiplanar_; }

  // TODO(Brian): This concept won't exist once we start using variable-size
  // H.264 frames.
  size_t ImageSize() const { return image_size_; }

  const aos::ScopedFD &fd() { return fd_; };

  // Stops the stream, calls `while_stopped`, and starts the stream again.
  // `while_stopped` can change the image size and format.  Images which haven't
  // been sent yet are dropped.
  void RestartStream(const std::function<void()> &while_stopped);

  // Sets the format to send images as, instead of the one for the device's
  // pixel format.  nullopt goes back to that one.  This is for a device which
  // packs something else into a standard format, like raw Bayer in YUYV.
  void set_format_override(std::optional<ImageFormat> format) {
    format_override_ = format;
  }

  void ConfigureCameraFromConfig();

  static constexpr int kNumberBuffers = 4;

  const CameraStreamSettings *const stream_settings_;

 private:
  struct Buffer {
    void InitializeMessage(size_t max_image_size);

    void PrepareMessage(int rows, int cols, ImageFormat format,
                        size_t memory_size, size_t valid_size,
                        aos::monotonic_clock::time_point monotonic_eof);

    void Send() {
      builder.CheckOk(builder.Send(message_offset));
      message_offset = flatbuffers::Offset<CameraImage>();
    }

    absl::Span<const char> DataSpan(size_t image_size) {
      ABSL_CHECK(data_pointer != nullptr);
      return absl::Span<const char>(reinterpret_cast<char *>(data_pointer),
                                    image_size);
    }

    aos::Sender<CameraImage> sender;
    aos::Sender<CameraImage>::Builder builder;
    flatbuffers::Offset<CameraImage> message_offset;

    uint8_t *data_pointer = nullptr;
    std::string_view image_channel_;
  };

  struct BufferInfo {
    int index = -1;
    // Size of the memory block in bytes.
    int memory_size = -1;
    // Number of bytes of the block which are valid.
    // These don't match when both the starting and ending address need to be
    // aligned, but the length isn't aligned.
    int valid_size = -1;
    aos::monotonic_clock::time_point monotonic_eof =
        aos::monotonic_clock::min_time;

    explicit operator bool() const { return index != -1; }

    void Clear() {
      index = -1;
      memory_size = -1;
      valid_size = -1;
      monotonic_eof = aos::monotonic_clock::min_time;
    }
  };

  // Attempts to dequeue a buffer (nonblocking). Returns the index of the new
  // buffer, or BufferInfo() if there wasn't a frame to dequeue.  Frames which
  // the driver flagged with V4L2_BUF_FLAG_ERROR are requeued and skipped.
  BufferInfo DequeueBuffer();

  bool color_ = false;
  std::optional<ImageFormat> format_override_;

  // The number of frames dropped because the driver flagged them as errors.
  int64_t error_frames_ = 0;

  // The mmaped V4L2 buffers.
  std::array<Buffer, kNumberBuffers> buffers_;

  // If this is non-negative, it's the buffer number we're currently holding
  // onto.
  BufferInfo saved_buffer_;

  bool multiplanar_ = false;
  ImageFormat format_;
  int rows_ = 0;
  int cols_ = 0;
  // Image size reported by V4L2. This may not always be exactly rows * Cols.
  int image_size_ = 0;

  std::string driver_;
  std::string card_;
  std::string bus_info_;

  uint64_t images_sent_ = 0;

  aos::ScopedFD fd_;

  aos::EventLoop *event_loop_;
  aos::Ftrace ftrace_;

  std::string_view image_channel_;
};

// Generic V4L2 reader for pi's and older.
class V4L2Reader : public V4L2ReaderBase {
 public:
  V4L2Reader(aos::EventLoop *event_loop, std::string_view device_name,
             std::string_view image_channel,
             const CameraStreamSettings *settings);
};

// V4L2 Reader with MJPEG support.
class MjpegV4L2Reader : public V4L2ReaderBase {
 public:
  MjpegV4L2Reader(aos::EventLoop *event_loop, aos::Aio *aio,
                  std::string_view device_name, std::string_view image_channel,
                  const CameraStreamSettings *settings);

  ~MjpegV4L2Reader() override;

 private:
  aos::Aio *aio_;
};

// Rockpi specific v4l2 reader.  This assumes that the media device has been
// properly configured before this class is constructed.
class RockchipV4L2Reader : public V4L2ReaderBase {
 public:
  RockchipV4L2Reader(aos::EventLoop *event_loop, aos::Aio *aio,
                     std::string_view device_name,
                     std::string_view image_sensor_subdev,
                     std::string_view image_channel,
                     const CameraStreamSettings *settings);

  ~RockchipV4L2Reader() override;

  void SetExposure(size_t duration) override;

  void SetGain(size_t gain) override;
  void SetGainExt(size_t gain);

  void SetVerticalBlanking(size_t vblank);

 private:
  void OnImageReady();

  void MarkBufferToBeEnqueued(int buffer) override;

  int ImageSensorIoctl(unsigned long number, void *arg);

  aos::Aio *aio_;

  aos::ScopedFD image_sensor_fd_;

  static constexpr int kEnqueueFifoPriority = 1;

  aos::util::ThreadedConsumer<int, kNumberBuffers> buffer_requeuer_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CAMERA_V4L2_READER_H_
