// Prints and changes the vendor settings of a KAYETON UVC camera.  See
// kayeton_camera.h.
//
// This prints the settings, after applying any which are set by flags:
//   kayeton_camera_cli --device=/dev/video2
//   kayeton_camera_cli --device=/dev/video2 --shutter_us=1500 --gain=4
//
// The shutter only takes effect if the UVC auto_exposure control is set to
// manual.  Setting any UVC exposure control resets the shutter and gain.
//
// --raw_stats is for tuning the exposure and gains.  It streams a few raw
// frames, and prints the raw sensor levels of each color channel, to show
// whether the sensor clips.  Nothing else can be using the camera.
//
// It can also show which channels will clip in the processed image.  For that,
// pass the white balance and tone curve white level which the camera will use:
//   kayeton_camera_cli --device=/dev/video2 --shutter_us=1500 --gain=4 \
//     --raw_stats --white_balance=62,64,180 --srgb_white_level=1020
//
// --intrinsics_json stores a calibration's intrinsics and camera_id on the
// camera.  See stored_camera_info.h.
//   kayeton_camera_cli --device=/dev/video2 \
//     --intrinsics_json=calibration_orin1-1868-2_cam-26-01.json

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <optional>

#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/numbers.h"
#include "absl/strings/str_split.h"

#include "aos/init.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/scoped/scoped_fd.h"
#include "aos/time/time.h"
#include "aos/util/status.h"
#include "frc/vision/camera/kayeton_camera.h"
#include "frc/vision/camera/stored_camera_info.h"

ABSL_FLAG(std::string, device, "/dev/video0", "V4L2 device to open.");
ABSL_FLAG(int64_t, shutter_us, -1, "If >= 0, exposure time in microseconds.");
ABSL_FLAG(int64_t, gain, -1, "If >= 0, analog sensor gain.");
ABSL_FLAG(std::string, video_type, "", "If set, one of color, mono or raw.");
ABSL_FLAG(int64_t, black_level, -1, "If >= 0, sensor black level.");
ABSL_FLAG(int64_t, lens_correction, -1,
          "If >= 0, 1 enables lens shading correction, 0 disables it.");
ABSL_FLAG(int64_t, mirror_flip, -1,
          "If >= 0, 0 normal, 1 mirror, 2 flip, 3 mirror and flip.");
ABSL_FLAG(int64_t, trigger_mode, -1,
          "If >= 0, 0 free running, 1 software, 2 hardware, 3 command.");
ABSL_FLAG(int64_t, soft_trigger_frequency, -1,
          "If >= 0, frame rate in Hz for the software trigger mode.");
ABSL_FLAG(std::string, white_balance, "",
          "If set, red,green,blue gains; 0,0,0 selects auto white balance.");
ABSL_FLAG(bool, trigger, false, "Capture one frame in command trigger mode.");
ABSL_FLAG(int64_t, jpeg_quality, -1,
          "If >= 0, the MJPEG quality (50-95, on the firmware's scale).  Lasts "
          "until the camera is unplugged.");
ABSL_FLAG(std::string, intrinsics_json, "",
          "If set, a file with a CameraCalibration in JSON whose intrinsics "
          "and camera_id to store on the camera (in user data flash), "
          "replacing what is there.  Only the parts which belong to the camera "
          "are stored, and it needs a camera_id, YY-NN.");
ABSL_FLAG(bool, clear_intrinsics, false,
          "If true, erases the camera info (id and intrinsics) stored on the "
          "camera.");
ABSL_FLAG(double, linear_tone_gain, 0,
          "If > 0, loads the gamma table which makes the output gain * raw "
          "(see KayetonCamera::LinearGammaTable).  Only works while another "
          "program is streaming, since starting the stream reloads the "
          "factory table.");
ABSL_FLAG(double, analog_gain, 0,
          "If > 0, sets the sensor's analog gain to the closest step (1.0 to "
          "~14.6; overrides --gain).  Starting the stream resets it, so this "
          "only lasts while another program is streaming, or for "
          "--raw_stats.");
ABSL_FLAG(double, digital_gain, -1,
          "If >= 0, the sensor's global digital gain.  Lasts like "
          "--analog_gain.");
ABSL_FLAG(std::string, sensor_color_gains, "",
          "If set, red,green,blue sensor digital gains (1.0 is no change).  "
          "Lasts like --analog_gain.");
ABSL_FLAG(bool, raw_stats, false,
          "If true, streams raw frames (after applying the other flags) and "
          "prints each colour channel's raw levels, to check the exposure "
          "and gain for clipping.  Restores the video type afterwards.  "
          "Nothing else may be streaming from the camera.");
ABSL_FLAG(int32_t, raw_stats_frames, 8,
          "Number of raw frames to collect for --raw_stats.");
ABSL_FLAG(int32_t, raw_stats_width, 1920, "Image width for --raw_stats.");
ABSL_FLAG(int32_t, raw_stats_height, 1200, "Image height for --raw_stats.");
ABSL_FLAG(std::string, raw_stats_roi, "",
          "If set, x,y,width,height of the region --raw_stats measures, in "
          "pixels, e.g. around an AprilTag.  Bright lights in view always "
          "saturate, so the whole frame's statistics mostly show them.");
ABSL_FLAG(int32_t, raw_black_level, 42,
          "Raw value of black, for --raw_stats.  ~42 on the AR0234.");
ABSL_FLAG(double, srgb_white_level, 0,
          "If > 0, the srgb_white_level (raw value above black which maps to "
          "255) the camera will run with; --raw_stats then reports how much "
          "of each channel clips in the processed image, using "
          "--white_balance.");

namespace frc::vision {
namespace {

std::string_view VideoTypeName(KayetonCamera::VideoType type) {
  switch (type) {
    case KayetonCamera::VideoType::kColor:
      return "color";
    case KayetonCamera::VideoType::kMono:
      return "mono";
    case KayetonCamera::VideoType::kRaw:
      return "raw";
  }
  return "unknown";
}

// Writes the sensor gains which are set by flags.  Starting the stream resets
// them, so RawStats calls this after it starts streaming.
void ApplySensorGains(KayetonCamera *camera) {
  if (absl::GetFlag(FLAGS_analog_gain) > 0) {
    const double actual = aos::CheckExpected(
        camera->SetAnalogGain(absl::GetFlag(FLAGS_analog_gain)));
    std::cout << "analog_gain: " << actual << " (register 0x" << std::hex
              << KayetonCamera::AnalogGainCode(actual).first << std::dec
              << ")\n";
  }
  if (absl::GetFlag(FLAGS_digital_gain) >= 0) {
    aos::CheckExpected(
        camera->SetDigitalGain(absl::GetFlag(FLAGS_digital_gain)));
  }
  if (!absl::GetFlag(FLAGS_sensor_color_gains).empty()) {
    std::vector<std::string> parts =
        absl::StrSplit(absl::GetFlag(FLAGS_sensor_color_gains), ',');
    ABSL_CHECK_EQ(parts.size(), 3u) << ": --sensor_color_gains needs 3 values";
    KayetonColorGainsT gains;
    ABSL_CHECK(absl::SimpleAtof(parts[0], &gains.red));
    ABSL_CHECK(absl::SimpleAtof(parts[1], &gains.green));
    ABSL_CHECK(absl::SimpleAtof(parts[2], &gains.blue));
    aos::CheckExpected(camera->SetColorGains(gains));
  }
}

// Raw values are 10 bits.
constexpr int kRawLevels = 1024;
// Raw values at or above this count as saturated.
constexpr int kRawSaturated = 1020;

// A histogram of one color channel's raw values.
struct ChannelHistogram {
  std::string_view name;
  std::array<uint64_t, kRawLevels> counts{};
  uint64_t total = 0;

  // Returns the smallest raw value which has at least `fraction` of the samples
  // at or below it.
  int Percentile(double fraction) const {
    const uint64_t target =
        static_cast<uint64_t>(std::ceil(fraction * static_cast<double>(total)));
    uint64_t seen = 0;
    for (int i = 0; i < kRawLevels; ++i) {
      seen += counts[i];
      if (seen >= target) {
        return i;
      }
    }
    return kRawLevels - 1;
  }
  int Max() const {
    for (int i = kRawLevels - 1; i >= 0; --i) {
      if (counts[i] != 0) {
        return i;
      }
    }
    return 0;
  }
  double Mean() const {
    double sum = 0;
    for (int i = 0; i < kRawLevels; ++i) {
      sum += static_cast<double>(i) * counts[i];
    }
    return total == 0 ? 0 : sum / total;
  }
  // Returns the fraction of the samples which are at or above `level`.
  double FractionAtLeast(double level) const {
    uint64_t count = 0;
    for (int i = std::max(0, static_cast<int>(std::ceil(level)));
         i < kRawLevels; ++i) {
      count += counts[i];
    }
    return total == 0 ? 0 : static_cast<double>(count) / total;
  }
};

// Streams --raw_stats_frames raw frames, and prints statistics for each
// channel.  Leaves the video type as it was.
//
// `white_balance` is the white balance the camera will run with.  If it's set,
// and so is --srgb_white_level, this also predicts how much of each channel
// will clip in the processed image.
void RawStats(KayetonCamera *camera, int fd,
              std::optional<KayetonWhiteBalanceT> white_balance) {
  // Switch to raw, and start streaming.
  const KayetonCamera::VideoType previous_type =
      aos::CheckExpected(camera->GetVideoType());
  aos::CheckExpected(camera->SetVideoType(KayetonCamera::VideoType::kRaw));

  const int width = absl::GetFlag(FLAGS_raw_stats_width);
  const int height = absl::GetFlag(FLAGS_raw_stats_height);
  struct v4l2_format format;
  memset(&format, 0, sizeof(format));
  format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  format.fmt.pix.width = width;
  format.fmt.pix.height = height;
  format.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
  format.fmt.pix.field = V4L2_FIELD_NONE;
  ABSL_PCHECK(ioctl(fd, VIDIOC_S_FMT, &format) == 0);
  ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.width), width);
  ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.height), height);

  struct v4l2_requestbuffers request;
  memset(&request, 0, sizeof(request));
  request.count = 4;
  request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  request.memory = V4L2_MEMORY_MMAP;
  ABSL_PCHECK(ioctl(fd, VIDIOC_REQBUFS, &request) == 0);
  std::vector<std::pair<void *, size_t>> buffers;
  for (uint32_t i = 0; i < request.count; ++i) {
    struct v4l2_buffer buffer;
    memset(&buffer, 0, sizeof(buffer));
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    buffer.index = i;
    ABSL_PCHECK(ioctl(fd, VIDIOC_QUERYBUF, &buffer) == 0);
    void *data = mmap(nullptr, buffer.length, PROT_READ, MAP_SHARED, fd,
                      buffer.m.offset);
    ABSL_PCHECK(data != MAP_FAILED);
    buffers.emplace_back(data, buffer.length);
    ABSL_PCHECK(ioctl(fd, VIDIOC_QBUF, &buffer) == 0);
  }
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  ABSL_PCHECK(ioctl(fd, VIDIOC_STREAMON, &type) == 0);
  // Starting the stream resets the sensor's registers, so write the sensor
  // gains now.  The frames skipped below cover the time they take to apply.
  ApplySensorGains(camera);

  int roi_x = 0, roi_y = 0, roi_width = width, roi_height = height;
  if (!absl::GetFlag(FLAGS_raw_stats_roi).empty()) {
    std::vector<std::string> parts =
        absl::StrSplit(absl::GetFlag(FLAGS_raw_stats_roi), ',');
    ABSL_CHECK_EQ(parts.size(), 4u) << ": --raw_stats_roi needs x,y,w,h";
    ABSL_CHECK(absl::SimpleAtoi(parts[0], &roi_x));
    ABSL_CHECK(absl::SimpleAtoi(parts[1], &roi_y));
    ABSL_CHECK(absl::SimpleAtoi(parts[2], &roi_width));
    ABSL_CHECK(absl::SimpleAtoi(parts[3], &roi_height));
    ABSL_CHECK(roi_x >= 0 && roi_y >= 0 && roi_width > 0 && roi_height > 0 &&
               roi_x + roi_width <= width && roi_y + roi_height <= height)
        << ": --raw_stats_roi is outside the " << width << "x" << height
        << " image";
  }

  // The sensor is GRBG.  Even rows are green (Gr) and red, and odd rows are
  // blue and green (Gb).  These are indexed by (row & 1) * 2 + (column & 1).
  std::array<ChannelHistogram, 4> channels;
  channels[0].name = "green (Gr)";
  channels[1].name = "red";
  channels[2].name = "blue";
  channels[3].name = "green (Gb)";
  // Collect the histograms.  Skip the first frames, because the ones right
  // after switching to raw can still be processed images.
  constexpr int kSkipFrames = 10;
  const int frames = absl::GetFlag(FLAGS_raw_stats_frames);
  for (int frame = 0; frame < kSkipFrames + frames;) {
    struct pollfd poll_fd = {.fd = fd, .events = POLLIN, .revents = 0};
    ABSL_PCHECK(poll(&poll_fd, 1, 2000) >= 0);
    ABSL_CHECK(poll_fd.revents & POLLIN) << ": Timed out waiting for a frame";
    struct v4l2_buffer buffer;
    memset(&buffer, 0, sizeof(buffer));
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd, VIDIOC_DQBUF, &buffer) != 0) {
      ABSL_PCHECK(errno == EAGAIN);
      continue;
    }
    const bool usable =
        !(buffer.flags & V4L2_BUF_FLAG_ERROR) &&
        buffer.bytesused == static_cast<uint32_t>(width * height * 2);
    if (usable && frame >= kSkipFrames) {
      // Each pixel is 2 bytes of the YUYV stream.  Its value is
      // byte0 * 4 + (byte1 & 3).
      const uint8_t *data =
          static_cast<const uint8_t *>(buffers[buffer.index].first);
      for (int row = roi_y; row < roi_y + roi_height; ++row) {
        const uint8_t *pixel =
            data + (static_cast<size_t>(row) * width + roi_x) * 2;
        for (int column = roi_x; column < roi_x + roi_width;
             ++column, pixel += 2) {
          ChannelHistogram &channel = channels[(row & 1) * 2 + (column & 1)];
          ++channel.counts[pixel[0] * 4 + (pixel[1] & 3)];
          ++channel.total;
        }
      }
    }
    if (usable) {
      ++frame;
    }
    ABSL_PCHECK(ioctl(fd, VIDIOC_QBUF, &buffer) == 0);
  }
  ABSL_PCHECK(ioctl(fd, VIDIOC_STREAMOFF, &type) == 0);
  for (const auto &[data, length] : buffers) {
    munmap(data, length);
  }
  aos::CheckExpected(camera->SetVideoType(previous_type));

  const int black = absl::GetFlag(FLAGS_raw_black_level);
  const double white_level = absl::GetFlag(FLAGS_srgb_white_level);
  std::cout << "raw_stats: " << frames << " frames of " << width << "x"
            << height << ", region " << roi_x << "," << roi_y << " "
            << roi_width << "x" << roi_height << ", black " << black
            << ", sensor saturates at " << kRawSaturated << " ("
            << kRawSaturated - black << " above black)\n";
  std::cout << std::fixed << std::setprecision(1);
  for (size_t i = 0; i < channels.size(); ++i) {
    const ChannelHistogram &channel = channels[i];
    const int p999 = channel.Percentile(0.999);
    std::cout << "  " << std::setw(10) << channel.name << ": max "
              << channel.Max() << ", 99.9% " << p999 << ", 99% "
              << channel.Percentile(0.99) << ", mean " << channel.Mean()
              << ", saturated " << std::setprecision(3)
              << 100.0 * channel.FractionAtLeast(kRawSaturated) << "%"
              << std::setprecision(1) << ", 99.9% uses "
              << 100.0 * (p999 - black) / (kRawSaturated - black)
              << "% of the sensor's range\n";
    if (white_balance.has_value() && white_level > 0) {
      // White balance multiplies the level above black by gain / 64.  The tone
      // curve then maps white_level to 255.
      const uint32_t gain = i == 1   ? white_balance->red
                            : i == 2 ? white_balance->blue
                                     : white_balance->green;
      ABSL_CHECK_GT(gain, 0u);
      const double clip_raw = black + white_level * 64.0 / gain;
      std::cout << "  " << std::setw(10) << "" << "  with white balance "
                << gain << "/64: 99.9% comes out at "
                << 255.0 * KayetonCamera::SrgbEncode(
                               std::min(1.0, std::max(0, p999 - black) * gain /
                                                 64.0 / white_level))
                << "/255, clips (255) at raw " << clip_raw << ", "
                << std::setprecision(3)
                << 100.0 * channel.FractionAtLeast(clip_raw) << "% clipped\n"
                << std::setprecision(1);
    }
  }
}

int Main() {
  const std::string device = absl::GetFlag(FLAGS_device);
  aos::ScopedFD fd(open(device.c_str(), O_RDWR | O_NONBLOCK));
  ABSL_PCHECK(fd.get() != -1) << ": Failed to open " << device;
  std::unique_ptr<KayetonCamera> camera = KayetonCamera::MaybeOpen(fd.get());
  if (camera == nullptr) {
    ABSL_LOG(ERROR) << device << " is not a KAYETON camera";
    return 1;
  }

  if (absl::GetFlag(FLAGS_trigger_mode) >= 0) {
    aos::CheckExpected(
        camera->SetTriggerMode(static_cast<KayetonCamera::TriggerMode>(
            absl::GetFlag(FLAGS_trigger_mode))));
  }
  if (absl::GetFlag(FLAGS_soft_trigger_frequency) >= 0) {
    aos::CheckExpected(camera->SetSoftTriggerFrequency(
        absl::GetFlag(FLAGS_soft_trigger_frequency)));
  }
  if (!absl::GetFlag(FLAGS_video_type).empty()) {
    const std::string type = absl::GetFlag(FLAGS_video_type);
    KayetonCamera::VideoType video_type;
    if (type == "color") {
      video_type = KayetonCamera::VideoType::kColor;
    } else if (type == "mono") {
      video_type = KayetonCamera::VideoType::kMono;
    } else if (type == "raw") {
      video_type = KayetonCamera::VideoType::kRaw;
    } else {
      ABSL_LOG(FATAL) << "Unknown --video_type " << type;
    }
    aos::CheckExpected(camera->SetVideoType(video_type));
  }
  if (absl::GetFlag(FLAGS_gain) >= 0) {
    aos::CheckExpected(camera->SetSensorGain(absl::GetFlag(FLAGS_gain)));
  }
  if (absl::GetFlag(FLAGS_shutter_us) >= 0) {
    aos::CheckExpected(
        camera->SetSensorShutterUs(absl::GetFlag(FLAGS_shutter_us)));
  }
  if (absl::GetFlag(FLAGS_black_level) >= 0) {
    aos::CheckExpected(
        camera->SetSensorBlackLevel(absl::GetFlag(FLAGS_black_level)));
  }
  if (absl::GetFlag(FLAGS_lens_correction) >= 0) {
    aos::CheckExpected(
        camera->SetLensCorrection(absl::GetFlag(FLAGS_lens_correction) != 0));
  }
  if (absl::GetFlag(FLAGS_mirror_flip) >= 0) {
    aos::CheckExpected(
        camera->SetSensorMirrorFlip(static_cast<KayetonCamera::MirrorFlip>(
            absl::GetFlag(FLAGS_mirror_flip))));
  }
  // The camera doesn't report manual white balance gains, and reads back 0.  So
  // --raw_stats uses the flag.
  std::optional<KayetonWhiteBalanceT> white_balance_flag;
  if (!absl::GetFlag(FLAGS_white_balance).empty()) {
    std::vector<std::string> parts =
        absl::StrSplit(absl::GetFlag(FLAGS_white_balance), ',');
    ABSL_CHECK_EQ(parts.size(), 3u) << ": --white_balance needs 3 values";
    KayetonWhiteBalanceT gain;
    for (const auto &[part, value] :
         {std::pair{&parts[0], &gain.red}, std::pair{&parts[1], &gain.green},
          std::pair{&parts[2], &gain.blue}}) {
      uint32_t parsed;
      ABSL_CHECK(absl::SimpleAtoi(*part, &parsed));
      ABSL_CHECK_LE(parsed, 511u) << ": --white_balance is too big";
      *value = parsed;
    }
    aos::CheckExpected(camera->SetWhiteBalanceGain(gain));
    white_balance_flag = gain;
  }
  if (absl::GetFlag(FLAGS_trigger)) {
    aos::CheckExpected(camera->TriggerCommand());
  }
  if (absl::GetFlag(FLAGS_linear_tone_gain) > 0) {
    aos::CheckExpected(camera->SetGammaTable(KayetonCamera::LinearGammaTable(
        absl::GetFlag(FLAGS_linear_tone_gain))));
  }
  if (absl::GetFlag(FLAGS_jpeg_quality) >= 0) {
    aos::CheckExpected(
        camera->SetJpegQuality(absl::GetFlag(FLAGS_jpeg_quality)));
  }
  if (absl::GetFlag(FLAGS_clear_intrinsics)) {
    aos::CheckExpected(camera->WriteUserData(kStoredCameraInfoBlock, {}));
  }
  if (!absl::GetFlag(FLAGS_intrinsics_json).empty()) {
    const aos::FlatbufferDetachedBuffer<calibration::CameraCalibration>
        calibration = aos::JsonFileToFlatbuffer<calibration::CameraCalibration>(
            absl::GetFlag(FLAGS_intrinsics_json));
    const aos::FlatbufferDetachedBuffer<StoredCameraInfo> info =
        aos::CheckExpected(MakeStoredCameraInfo(
            calibration.message(),
            aos::realtime_clock::now().time_since_epoch().count()));
    aos::CheckExpected(WriteStoredCameraInfo(camera.get(), info.span()));
  }
  if (absl::GetFlag(FLAGS_raw_stats)) {
    RawStats(camera.get(), fd.get(), white_balance_flag);
  } else {
    ApplySensorGains(camera.get());
  }

  const KayetonCamera::GainRange gain =
      aos::CheckExpected(camera->SensorGain());
  const KayetonWhiteBalanceT white_balance =
      aos::CheckExpected(camera->GetWhiteBalanceGain());
  std::cout
      << "isp_version: " << aos::CheckExpected(camera->IspVersion()) << "\n"
      << "shutter_us: " << aos::CheckExpected(camera->SensorShutterUs()) << "\n"
      << "gain: " << gain.current << " (min " << gain.min << ", max "
      << gain.max << ", step " << gain.step << ")\n"
      << "video_type: "
      << VideoTypeName(aos::CheckExpected(camera->GetVideoType())) << "\n"
      << "black_level: " << aos::CheckExpected(camera->SensorBlackLevel())
      << "\n"
      << "lens_correction: " << aos::CheckExpected(camera->LensCorrection())
      << "\n"
      << "mirror_flip: "
      << static_cast<uint32_t>(aos::CheckExpected(camera->SensorMirrorFlip()))
      << "\n"
      << "trigger_mode: "
      << static_cast<uint32_t>(aos::CheckExpected(camera->GetTriggerMode()))
      << "\n"
      << "soft_trigger_frequency: "
      << aos::CheckExpected(camera->SoftTriggerFrequency()) << "\n"
      << "white_balance: " << white_balance.red << "," << white_balance.green
      << "," << white_balance.blue << "\n";

  aos::Result<std::optional<aos::FlatbufferVector<StoredCameraInfo>>> info =
      ReadStoredCameraInfo(camera.get());
  if (aos::HasError(info)) {
    std::cout << "camera_info: none (" << info.error() << ")\n";
  } else if (!info->has_value()) {
    std::cout << "camera_info: none (nothing stored)\n";
  } else {
    std::cout << "camera_info: "
              << aos::FlatbufferToJson(&(*info)->message(),
                                       {.multi_line = true})
              << "\n";
  }
  return 0;
}

}  // namespace
}  // namespace frc::vision

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);
  return frc::vision::Main();
}
