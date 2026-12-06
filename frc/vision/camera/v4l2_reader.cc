#include "frc/vision/camera/v4l2_reader.h"

#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/types.h>

#include <algorithm>
#include <cstring>

#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"

#include "aos/uuid.h"

ABSL_FLAG(bool, ignore_timestamps, false,
          "Don't require timestamps on images.  Used to allow webcams");
ABSL_FLAG(uint32_t, imagewidth, 0,
          "Image capture resolution width in pixels. If zero, will use the "
          "settings from the CameraStreamSettings flatbuffer.");
ABSL_FLAG(uint32_t, imageheight, 0,
          "Image capture resolution height in pixels. If zero, will use the "
          "settings from the CameraStreamSettings flatbuffer.");
ABSL_FLAG(int32_t, imagefps, 0,
          "Image capture framerate, in Hz. If 0, will use the settings from "
          "the CameraStreamSettings flatbuffer.");
ABSL_FLAG(
    int32_t, isp_latency_ms, 0,
    "The EOF timestamp is the timestamp the image is received on the ORIN.  "
    "There can be external processing which isn't captured in this.  Subtract "
    "this offset from the EOF timestamp to get the actual capture time.");
namespace frc::vision {

V4L2ReaderBase::V4L2ReaderBase(aos::EventLoop *event_loop,
                               std::string_view device_name,
                               std::string_view image_channel,
                               const CameraStreamSettings *settings)
    : stream_settings_(settings),
      fd_(open(device_name.data(), O_RDWR | O_NONBLOCK)),
      event_loop_(event_loop),
      image_channel_(image_channel) {
  ABSL_PCHECK(fd_.get() != -1) << " Failed to open device " << device_name;

  // Seed this thread's UUID generator now, outside the realtime path; every
  // image gets a UUID::Random() later.
  aos::UUID::Random();

  // Figure out if we are multi-planar or not.
  {
    struct v4l2_capability capability;
    memset(&capability, 0, sizeof(capability));
    ABSL_PCHECK(Ioctl(VIDIOC_QUERYCAP, &capability) == 0);

    // Each is NUL-terminated, but bound them anyway.
    const auto field = [](const __u8 *data, size_t size) {
      const char *chars = reinterpret_cast<const char *>(data);
      return std::string(chars, strnlen(chars, size));
    };
    driver_ = field(capability.driver, sizeof(capability.driver));
    card_ = field(capability.card, sizeof(capability.card));
    bus_info_ = field(capability.bus_info, sizeof(capability.bus_info));

    ABSL_LOG(INFO) << "Opening " << device_name;
    ABSL_LOG(INFO) << "  driver " << driver_;
    ABSL_LOG(INFO) << "  card " << card_;
    ABSL_LOG(INFO) << "  bus_info " << bus_info_;
    if (capability.capabilities & V4L2_CAP_VIDEO_CAPTURE_MPLANE) {
      ABSL_LOG(INFO) << "  Multi-planar";
      multiplanar_ = true;
    }
  }

  // First, clean up after anybody else who left the device streaming.
  StreamOff();
}

void V4L2ReaderBase::ConfigureCameraFromConfig() {
  // If specified, set exposure; otherwise explicitly set auto-exposure.
  // Do this in a separate function from the V4L2ReaderBase constructor since
  // SetExposure() itself is virtual and should not be called from the base
  // constructor directly.
  if (stream_settings_->has_exposure_100us()) {
    SetExposure(stream_settings_->exposure_100us());
  } else {
    UseAutoExposure();
  }

  if (stream_settings_->has_gain()) {
    SetGain(stream_settings_->gain());
  }
}

namespace {
int AlignImageSize(int image_size) {
  return ((image_size - 1) / 128 + 1) * 128;
}
}  // namespace

void V4L2ReaderBase::StreamOn() {
  {
    struct v4l2_requestbuffers request;
    memset(&request, 0, sizeof(request));
    request.count = buffers_.size();
    request.type = multiplanar() ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                                 : V4L2_BUF_TYPE_VIDEO_CAPTURE;
    request.memory = V4L2_MEMORY_USERPTR;
    ABSL_PCHECK(Ioctl(VIDIOC_REQBUFS, &request) == 0);
    ABSL_CHECK_EQ(request.count, buffers_.size())
        << ": Kernel refused to give us the number of buffers we asked for";
  }

  {
    struct v4l2_format format;
    memset(&format, 0, sizeof(format));
    format.type = multiplanar() ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                                : V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ABSL_PCHECK(Ioctl(VIDIOC_G_FMT, &format) == 0);

    if (multiplanar()) {
      cols_ = format.fmt.pix_mp.width;
      rows_ = format.fmt.pix_mp.height;
      image_size_ = AlignImageSize(format.fmt.pix_mp.plane_fmt[0].sizeimage);
      ABSL_LOG(INFO) << "Format is " << cols_ << ", " << rows_;
      if (format.fmt.pix_mp.pixelformat == V4L2_PIX_FMT_MJPEG) {
        ABSL_CHECK_EQ(
            static_cast<int>(format.fmt.pix_mp.plane_fmt[0].bytesperline), 0);
        format_ = ImageFormat::MJPEG_MONO;
      } else if (format.fmt.pix_mp.pixelformat == V4L2_PIX_FMT_YUYV) {
        ABSL_CHECK_EQ(
            static_cast<int>(format.fmt.pix_mp.plane_fmt[0].bytesperline),
            cols_ * 2 /* bytes per pixel */);
        format_ = ImageFormat::YUYV422;
      } else {
        ABSL_LOG(FATAL) << ": Invalid pixel format";
      }

      ABSL_CHECK_EQ(format.fmt.pix_mp.num_planes, 1u);
    } else {
      cols_ = format.fmt.pix.width;
      rows_ = format.fmt.pix.height;
      image_size_ = AlignImageSize(format.fmt.pix.sizeimage);
      ABSL_LOG(INFO) << "Format is " << cols_ << ", " << rows_;
      if (format.fmt.pix.pixelformat == V4L2_PIX_FMT_MJPEG) {
        ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.bytesperline), 0);
        format_ = ImageFormat::MJPEG_MONO;
      } else if (format.fmt.pix_mp.pixelformat == V4L2_PIX_FMT_YUYV) {
        ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.bytesperline),
                      cols_ * 2 /* bytes per pixel */);
        format_ = ImageFormat::YUYV422;
      } else {
        ABSL_LOG(FATAL) << ": Invalid pixel format";
      }
    }
  }

  for (size_t i = 0; i < buffers_.size(); ++i) {
    // Senders can only be made before the event loop runs, so a restarted
    // stream keeps its first ones.
    if (!buffers_[i].sender.valid()) {
      buffers_[i].sender = event_loop_->MakeSender<CameraImage>(image_channel_);
    }
    MarkBufferToBeEnqueued(i);
  }
  got_good_frame_ = false;
  int type = multiplanar() ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                           : V4L2_BUF_TYPE_VIDEO_CAPTURE;
  ABSL_PCHECK(Ioctl(VIDIOC_STREAMON, &type) == 0);
}

void V4L2ReaderBase::MarkBufferToBeEnqueued(int buffer_index) {
  ReinitializeBuffer(buffer_index);
  EnqueueBuffer(buffer_index);
}

void V4L2ReaderBase::MaybeEnqueue() {
  // First, enqueue any old buffer we already have. This is the one which
  // may have been sent.
  if (saved_buffer_) {
    MarkBufferToBeEnqueued(saved_buffer_.index);
    saved_buffer_.Clear();
  }
  ftrace_.FormatEvent("Enqueued previous buffer %d", saved_buffer_.index);
}

bool V4L2ReaderBase::ReadLatestImage() {
  MaybeEnqueue();

  while (true) {
    const BufferInfo previous_buffer = saved_buffer_;
    saved_buffer_ = DequeueBuffer();
    ftrace_.FormatEvent("Dequeued %d", saved_buffer_.index);
    if (saved_buffer_) {
      // We got a new buffer. Return the previous one (if relevant) and keep
      // going.
      if (previous_buffer) {
        ftrace_.FormatEvent("Previous %d", previous_buffer.index);
        MarkBufferToBeEnqueued(previous_buffer.index);
      }
      continue;
    }
    if (!previous_buffer) {
      // There were no images to read. Return an indication of that.
      ftrace_.FormatEvent("No images to read");
      return false;
    }
    // We didn't get a new one, but we already got one in a previous
    // iteration, which means we found an image so return it.
    ftrace_.FormatEvent("Got saved buffer %d", saved_buffer_.index);
    saved_buffer_ = previous_buffer;
    buffers_[saved_buffer_.index].PrepareMessage(
        rows_, cols_,
        format_override_.has_value() ? *format_override_
        : format_ == ImageFormat::MJPEG_MONO && color_
            ? ImageFormat::MJPEG_COLOR
            : format_,
        saved_buffer_.memory_size, saved_buffer_.valid_size,
        saved_buffer_.monotonic_eof);
    return true;
  }
}

void V4L2ReaderBase::SendLatestImage() {
  buffers_[saved_buffer_.index].Send();
  ++images_sent_;

  MarkBufferToBeEnqueued(saved_buffer_.index);
  saved_buffer_.Clear();
}

void V4L2ReaderBase::SetExposure(size_t duration) {
  v4l2_control manual_control;
  manual_control.id = V4L2_CID_EXPOSURE_AUTO;
  manual_control.value = V4L2_EXPOSURE_MANUAL;
  ABSL_PCHECK(Ioctl(VIDIOC_S_CTRL, &manual_control) == 0);

  v4l2_control exposure_control;
  exposure_control.id = V4L2_CID_EXPOSURE_ABSOLUTE;
  // 100 micro s units
  exposure_control.value =
      ClampToControl(V4L2_CID_EXPOSURE_ABSOLUTE, static_cast<int>(duration));
  ABSL_PCHECK(Ioctl(VIDIOC_S_CTRL, &exposure_control) == 0);
}

void V4L2ReaderBase::UseAutoExposure() {
  v4l2_control control;
  control.id = V4L2_CID_EXPOSURE_AUTO;
  control.value = V4L2_EXPOSURE_AUTO;
  if (Ioctl(VIDIOC_S_CTRL, &control) != 0) {
    if (errno == EINVAL) {
      control.value = V4L2_EXPOSURE_APERTURE_PRIORITY;
      // Try setting V4L2_EXPOSURE_APERTURE_PRIORITY instead:
      ABSL_PCHECK(Ioctl(VIDIOC_S_CTRL, &control) == 0)
          << ": Failed to set auto-exposure.";
    } else {
      ABSL_PLOG(FATAL) << ": Failed to set auto-exposure.";
    }
  }
}

void V4L2ReaderBase::Buffer::InitializeMessage(size_t max_image_size) {
  message_offset = flatbuffers::Offset<CameraImage>();
  builder = aos::Sender<CameraImage>::Builder();
  builder = sender.MakeBuilder();
  // The kernel has an undocumented requirement that the buffer is aligned
  // to 128 bytes. If you give it a nonaligned pointer, it will return EINVAL
  // and only print something in dmesg with the relevant dynamic debug
  // prints turned on.
  builder.fbb()->StartIndeterminateVector(max_image_size, 1, 128,
                                          &data_pointer);
  ABSL_CHECK_EQ(reinterpret_cast<uintptr_t>(data_pointer) % 128, 0u)
      << ": Flatbuffers failed to align things as requested";
  ABSL_CHECK_EQ(max_image_size % 128, 0u)
      << ": Image size must be a multiple of 128";
}

void V4L2ReaderBase::Buffer::PrepareMessage(
    int rows, int cols, ImageFormat format, size_t memory_size,
    size_t valid_size, aos::monotonic_clock::time_point monotonic_eof) {
  // EndIndeterminateVector wants the data to be a length which is a multiple of
  // 4 (the size of uoffset_t).  The code responsible for packing the vector
  // will make sure the starting address is aligned.
  const auto data_offset =
      builder.fbb()->EndIndeterminateVector(memory_size, 1);

  ABSL_CHECK(data_pointer != nullptr);
  data_pointer = nullptr;

  // Now, trim any extra off the end of the vector by changing the length.
  flatbuffers::uoffset_t *length_offset =
      flatbuffers::GetMutableTemporaryPointer(
          *builder.fbb(),
          flatbuffers::Offset<flatbuffers::uoffset_t>(data_offset));

  *length_offset = valid_size;

  // Each image gets a fresh random UUID that everything derived from it
  // carries.  The generator was seeded in the constructor, so this doesn't
  // allocate.
  const aos::UUID capture_uuid = aos::UUID::Random();
  const auto capture_uuid_offset = builder.fbb()->CreateVector(
      capture_uuid.span().data(), capture_uuid.span().size());

  auto image_builder = builder.MakeBuilder<CameraImage>();
  image_builder.add_data(data_offset);
  image_builder.add_capture_uuid(capture_uuid_offset);
  image_builder.add_format(format);
  image_builder.add_rows(rows);
  image_builder.add_cols(cols);
  image_builder.add_monotonic_timestamp_ns(
      std::chrono::nanoseconds(
          monotonic_eof.time_since_epoch() -
          std::chrono::milliseconds(absl::GetFlag(FLAGS_isp_latency_ms)))
          .count());
  message_offset = image_builder.Finish();
}

int V4L2ReaderBase::Ioctl(unsigned long number, void *arg) {
  return ioctl(fd_.get(), number, arg);
}

int V4L2ReaderBase::ClampToControl(uint32_t id, int value) {
  v4l2_queryctrl query;
  memset(&query, 0, sizeof(query));
  query.id = id;
  if (Ioctl(VIDIOC_QUERYCTRL, &query) != 0) {
    return value;
  }
  const int clamped = std::clamp(value, query.minimum, query.maximum);
  if (clamped != value) {
    ABSL_LOG(WARNING) << query.name << " " << value << " is outside "
                      << query.minimum << " to " << query.maximum << "; using "
                      << clamped;
  }
  return clamped;
}

std::optional<V4L2ReaderBase::Control> V4L2ReaderBase::GetControl(uint32_t id) {
  v4l2_queryctrl query;
  memset(&query, 0, sizeof(query));
  query.id = id;
  if (Ioctl(VIDIOC_QUERYCTRL, &query) != 0 ||
      (query.flags & V4L2_CTRL_FLAG_DISABLED)) {
    return std::nullopt;
  }
  v4l2_control control;
  memset(&control, 0, sizeof(control));
  control.id = id;
  if (Ioctl(VIDIOC_G_CTRL, &control) != 0) {
    return std::nullopt;
  }
  return Control{
      .value = control.value,
      .minimum = query.minimum,
      .maximum = query.maximum,
      .step = query.step,
      .default_value = query.default_value,
      .inactive = (query.flags & V4L2_CTRL_FLAG_INACTIVE) != 0,
  };
}

std::optional<std::pair<uint32_t, uint32_t>> V4L2ReaderBase::FramePeriod() {
  v4l2_streamparm parm;
  memset(&parm, 0, sizeof(parm));
  parm.type = multiplanar() ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                            : V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (Ioctl(VIDIOC_G_PARM, &parm) != 0 ||
      !(parm.parm.capture.capability & V4L2_CAP_TIMEPERFRAME)) {
    return std::nullopt;
  }
  return std::make_pair(parm.parm.capture.timeperframe.numerator,
                        parm.parm.capture.timeperframe.denominator);
}

dev_t V4L2ReaderBase::device_number() {
  struct stat st;
  ABSL_PCHECK(fstat(fd_.get(), &st) == 0);
  return st.st_rdev;
}

V4L2ReaderBase::BufferInfo V4L2ReaderBase::DequeueBuffer() {
  struct v4l2_buffer buffer;
  memset(&buffer, 0, sizeof(buffer));
  buffer.memory = V4L2_MEMORY_USERPTR;
  size_t memory_size;
  size_t valid_size;
  if (multiplanar()) {
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    struct v4l2_plane planes[1];
    std::memset(planes, 0, sizeof(planes));
    buffer.m.planes = planes;
    buffer.length = 1;
    const int result = Ioctl(VIDIOC_DQBUF, &buffer);
    if (result == -1 && errno == EAGAIN) {
      return BufferInfo();
    }
    ABSL_PCHECK(result == 0) << ": VIDIOC_DQBUF failed";
    ABSL_CHECK_LT(buffer.index, buffers_.size());

    ABSL_CHECK_EQ(
        reinterpret_cast<uintptr_t>(buffers_[buffer.index].data_pointer),
        planes[0].m.userptr);

    ABSL_CHECK_EQ(ImageSize(), planes[0].length);
    memory_size = planes[0].length;
  } else {
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    const int result = Ioctl(VIDIOC_DQBUF, &buffer);
    if (result == -1 && errno == EAGAIN) {
      return BufferInfo();
    }
    ABSL_PCHECK(result == 0) << ": VIDIOC_DQBUF failed";
    ABSL_CHECK_LT(buffer.index, buffers_.size());
    ABSL_CHECK_EQ(
        reinterpret_cast<uintptr_t>(buffers_[buffer.index].data_pointer),
        buffer.m.userptr);
    ABSL_CHECK_EQ(ImageSize(), buffer.length);
    memory_size = buffer.length;
  }

  // uvcvideo (with nodrop=1, the default) still delivers frames which the
  // camera flagged as bad in its payload headers.  The usual cause is too
  // little isochronous bandwidth: the camera then drops the end of the frame,
  // which leaves a JPEG the decoder rejects.  Give the buffer straight back.
  //
  // The first frame after starting the stream is often flagged too, which is
  // expected, so only complain about bad frames after a good one.
  if (buffer.flags & V4L2_BUF_FLAG_ERROR) {
    ++error_frames_;
    ftrace_.FormatEvent("Dropped buffer %d flagged as an error", buffer.index);
    if (!got_good_frame_) {
      ABSL_LOG(INFO) << "Dropped a frame the driver flagged as bad while the "
                        "stream was starting";
    } else {
      ABSL_LOG_EVERY_N_SEC(WARNING, 10)
          << "Dropped a frame the driver flagged as bad (" << error_frames_
          << " so far).  If this keeps happening, the camera probably "
             "doesn't have enough USB bandwidth for its frame size and rate.";
    }
    MarkBufferToBeEnqueued(buffer.index);
    return DequeueBuffer();
  }
  got_good_frame_ = true;

  ABSL_CHECK(buffer.flags & V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC);
  if (!absl::GetFlag(FLAGS_ignore_timestamps)) {
    // Require that we have good timestamp on images
    ABSL_CHECK_EQ(buffer.flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK,
                  static_cast<uint32_t>(V4L2_BUF_FLAG_TSTAMP_SRC_EOF));
  }

  if (format_ == ImageFormat::MJPEG_MONO) {
    // The flatbuffer vector needs to have the starting address aligned to 4
    // bytes.  Move the memory block so that the starting address is 4 byte
    // aligned from the end.
    const size_t aligned_bytes_used = (buffer.bytesused + 3) & ~0x3;

    memmove(
        buffers_[buffer.index].data_pointer + memory_size - aligned_bytes_used,
        buffers_[buffer.index].data_pointer, buffer.bytesused);

    // Update the size now that we know we don't need it all.
    memory_size = aligned_bytes_used;
    valid_size = buffer.bytesused;
  } else {
    ABSL_CHECK_EQ(memory_size, buffer.bytesused);
    valid_size = memory_size;
  }

  return {static_cast<int>(buffer.index), static_cast<int>(memory_size),
          static_cast<int>(valid_size),
          aos::time::from_timeval(buffer.timestamp)};
}

void V4L2ReaderBase::EnqueueBuffer(int buffer_number) {
  ABSL_CHECK_GE(buffer_number, 0);
  ABSL_CHECK_LT(buffer_number, static_cast<int>(buffers_.size()));
  ABSL_CHECK(buffers_[buffer_number].data_pointer != nullptr);

  struct v4l2_buffer buffer;
  struct v4l2_plane planes[1];
  memset(&buffer, 0, sizeof(buffer));
  memset(&planes, 0, sizeof(planes));
  buffer.memory = V4L2_MEMORY_USERPTR;
  buffer.index = buffer_number;
  if (multiplanar()) {
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buffer.m.planes = planes;
    buffer.length = 1;
    planes[0].m.userptr =
        reinterpret_cast<uintptr_t>(buffers_[buffer_number].data_pointer);
    planes[0].length = ImageSize();
    planes[0].bytesused = planes[0].length;
  } else {
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.m.userptr =
        reinterpret_cast<uintptr_t>(buffers_[buffer_number].data_pointer);
    buffer.length = ImageSize();
  }

  ABSL_PCHECK(Ioctl(VIDIOC_QBUF, &buffer) == 0);
}

void V4L2ReaderBase::RestartStream(const std::function<void()> &while_stopped) {
  StreamOff();
  // Free the driver's buffers, or it won't take a new format (EBUSY).
  {
    struct v4l2_requestbuffers request;
    memset(&request, 0, sizeof(request));
    request.count = 0;
    request.type = multiplanar() ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                                 : V4L2_BUF_TYPE_VIDEO_CAPTURE;
    request.memory = V4L2_MEMORY_USERPTR;
    ABSL_PCHECK(Ioctl(VIDIOC_REQBUFS, &request) == 0);
  }
  // The kernel has given every buffer back; drop what was being built in
  // them, before StreamOn makes new senders.
  saved_buffer_.Clear();
  for (Buffer &buffer : buffers_) {
    buffer.message_offset = flatbuffers::Offset<CameraImage>();
    buffer.builder = aos::Sender<CameraImage>::Builder();
    buffer.data_pointer = nullptr;
  }
  while_stopped();
  StreamOn();
}

void V4L2ReaderBase::StreamOff() {
  int type = multiplanar() ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                           : V4L2_BUF_TYPE_VIDEO_CAPTURE;
  const int result = Ioctl(VIDIOC_STREAMOFF, &type);
  if (result == 0) {
    return;
  }
  // Some devices (like Alex's webcam) return this if streaming isn't
  // currently on, unlike what the documentations says should happen.
  if (errno == EBUSY) {
    return;
  }
  ABSL_PLOG(FATAL) << "VIDIOC_STREAMOFF failed";
}

V4L2Reader::V4L2Reader(aos::EventLoop *event_loop, std::string_view device_name,
                       std::string_view image_channel,
                       const CameraStreamSettings *settings)
    : V4L2ReaderBase(event_loop, device_name, image_channel, settings) {
  // Don't know why this magic call to SetExposure is required (before the
  // camera settings are configured) to make things work on boot of the pi, but
  // it seems to be-- without it, the image exposure is wrong (too dark). Note--
  // any valid value seems to work-- just choosing 1 for now

  SetExposure(1);

  struct v4l2_format format;
  memset(&format, 0, sizeof(format));
  format.type = multiplanar() ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                              : V4L2_BUF_TYPE_VIDEO_CAPTURE;

  const int width = absl::GetFlag(FLAGS_imagewidth) == 0
                        ? stream_settings_->image_width()
                        : absl::GetFlag(FLAGS_imagewidth);
  const int height = absl::GetFlag(FLAGS_imageheight) == 0
                         ? stream_settings_->image_height()
                         : absl::GetFlag(FLAGS_imageheight);
  format.fmt.pix.width = width;
  format.fmt.pix.height = height;
  format.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
  // This means we want to capture from a progressive (non-interlaced)
  // source.
  format.fmt.pix.field = V4L2_FIELD_NONE;
  ABSL_PCHECK(Ioctl(VIDIOC_S_FMT, &format) == 0);
  ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.width), width);
  ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.height), height);
  ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.bytesperline),
                width * 2 /* bytes per pixel */);

  ConfigureCameraFromConfig();

  StreamOn();
}

MjpegV4L2Reader::MjpegV4L2Reader(aos::EventLoop *event_loop, aos::Aio *aio,
                                 std::string_view device_name,
                                 std::string_view image_channel,
                                 const CameraStreamSettings *settings)
    : V4L2ReaderBase(event_loop, device_name, image_channel, settings),
      aio_(aio) {
  // Don't know why this magic call to SetExposure is required (before the
  // camera settings are configured) to make things work on boot of the pi, but
  // it seems to be-- without it, the image exposure is wrong (too dark). Note--
  // any valid value seems to work-- just choosing 1 for now
  SetExposure(1);

  struct v4l2_format format;
  memset(&format, 0, sizeof(format));
  format.type = multiplanar() ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                              : V4L2_BUF_TYPE_VIDEO_CAPTURE;

  const int width = absl::GetFlag(FLAGS_imagewidth) == 0
                        ? stream_settings_->image_width()
                        : absl::GetFlag(FLAGS_imagewidth);
  const int height = absl::GetFlag(FLAGS_imageheight) == 0
                         ? stream_settings_->image_height()
                         : absl::GetFlag(FLAGS_imageheight);
  format.fmt.pix.width = width;
  format.fmt.pix.height = height;
  format.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
  // This means we want to capture from a progressive (non-interlaced)
  // source.
  format.fmt.pix.field = V4L2_FIELD_NONE;
  ABSL_PCHECK(Ioctl(VIDIOC_S_FMT, &format) == 0);
  ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.width), width);
  ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.height), height);
  ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.bytesperline), 0);

  // Set framerate, if we have one to set.
  if (absl::GetFlag(FLAGS_imagefps) > 0 ||
      stream_settings_->has_frame_period()) {
    struct v4l2_streamparm setfps;
    memset(&setfps, 0, sizeof(struct v4l2_streamparm));
    setfps.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (absl::GetFlag(FLAGS_imagefps) == 0) {
      setfps.parm.capture.timeperframe.numerator =
          stream_settings_->frame_period()->numerator();
      setfps.parm.capture.timeperframe.denominator =
          stream_settings_->frame_period()->denominator();
    } else {
      setfps.parm.capture.timeperframe.numerator = 1;
      setfps.parm.capture.timeperframe.denominator =
          absl::GetFlag(FLAGS_imagefps);
    }
    ABSL_PCHECK(Ioctl(VIDIOC_S_PARM, &setfps) == 0);
    ABSL_LOG(INFO) << "framerate ended up at "
                   << setfps.parm.capture.timeperframe.numerator << "/"
                   << setfps.parm.capture.timeperframe.denominator;
  }

  ConfigureCameraFromConfig();

  StreamOn();
  aio_->OnReadable(fd().get(), [this]() {
    if (!ReadLatestImage()) {
      return;
    }

    SendLatestImage();
  });
}

MjpegV4L2Reader::~MjpegV4L2Reader() { aio_->DeleteFd(fd().get()); }

RockchipV4L2Reader::RockchipV4L2Reader(aos::EventLoop *event_loop,
                                       aos::Aio *aio,
                                       std::string_view device_name,
                                       std::string_view image_sensor_subdev,
                                       std::string_view image_channel,
                                       const CameraStreamSettings *settings)
    : V4L2ReaderBase(event_loop, device_name, image_channel, settings),
      aio_(aio),
      image_sensor_fd_(open(image_sensor_subdev.data(), O_RDWR | O_NONBLOCK)),
      buffer_requeuer_([this](int buffer) { EnqueueBuffer(buffer); },
                       kEnqueueFifoPriority) {
  ConfigureCameraFromConfig();
  ABSL_PCHECK(image_sensor_fd_.get() != -1)
      << " Failed to open device " << device_name;
  StreamOn();
  aio_->OnReadable(fd().get(), [this]() { OnImageReady(); });
}

RockchipV4L2Reader::~RockchipV4L2Reader() { aio_->DeleteFd(fd().get()); }

void RockchipV4L2Reader::MarkBufferToBeEnqueued(int buffer) {
  ReinitializeBuffer(buffer);
  buffer_requeuer_.Push(buffer);
}

void RockchipV4L2Reader::OnImageReady() {
  if (!ReadLatestImage()) {
    return;
  }

  SendLatestImage();
}

int RockchipV4L2Reader::ImageSensorIoctl(unsigned long number, void *arg) {
  return ioctl(image_sensor_fd_.get(), number, arg);
}

void RockchipV4L2Reader::SetExposure(size_t duration) {
  v4l2_control exposure_control;
  exposure_control.id = V4L2_CID_EXPOSURE;
  exposure_control.value = static_cast<int>(duration);
  ABSL_PCHECK(ImageSensorIoctl(VIDIOC_S_CTRL, &exposure_control) == 0);
}

void V4L2ReaderBase::SetGain(size_t gain) {
  v4l2_control gain_control;
  gain_control.id = V4L2_CID_GAIN;
  gain_control.value = ClampToControl(V4L2_CID_GAIN, static_cast<int>(gain));
  ABSL_PCHECK(ioctl(fd_.get(), VIDIOC_S_CTRL, &gain_control) == 0);
}

void RockchipV4L2Reader::SetGain(size_t gain) {
  v4l2_control gain_control;
  gain_control.id = V4L2_CID_GAIN;
  gain_control.value = static_cast<int>(gain);
  ABSL_PCHECK(ImageSensorIoctl(VIDIOC_S_CTRL, &gain_control) == 0);
}

void RockchipV4L2Reader::SetGainExt(size_t gain) {
  struct v4l2_ext_controls controls;
  memset(&controls, 0, sizeof(controls));
  struct v4l2_ext_control control[1];
  memset(&control, 0, sizeof(control));

  controls.ctrl_class = V4L2_CTRL_CLASS_IMAGE_SOURCE;
  controls.count = 1;
  controls.controls = control;
  control[0].id = V4L2_CID_ANALOGUE_GAIN;
  control[0].value = gain;

  ABSL_PCHECK(ImageSensorIoctl(VIDIOC_S_EXT_CTRLS, &controls) == 0);
}

void RockchipV4L2Reader::SetVerticalBlanking(size_t vblank) {
  struct v4l2_ext_controls controls;
  memset(&controls, 0, sizeof(controls));
  struct v4l2_ext_control control[1];
  memset(&control, 0, sizeof(control));

  controls.ctrl_class = V4L2_CTRL_CLASS_IMAGE_SOURCE;
  controls.count = 1;
  controls.controls = control;
  control[0].id = V4L2_CID_VBLANK;
  control[0].value = vblank;

  ABSL_PCHECK(ImageSensorIoctl(VIDIOC_S_EXT_CTRLS, &controls) == 0);
}

}  // namespace frc::vision
