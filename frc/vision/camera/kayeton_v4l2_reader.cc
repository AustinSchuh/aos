#include "frc/vision/camera/kayeton_v4l2_reader.h"

#include <fcntl.h>
#include <linux/videodev2.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <string>

#include "absl/flags/declare.h"
#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"

#include "aos/flatbuffer_merge.h"
#include "aos/realtime.h"
#include "aos/scoped/scoped_fd.h"
#include "aos/util/status.h"
#include "frc/vision/camera/stored_camera_info.h"

ABSL_DECLARE_FLAG(uint32_t, imagewidth);
ABSL_DECLARE_FLAG(uint32_t, imageheight);
ABSL_DECLARE_FLAG(int32_t, imagefps);

namespace frc::vision {

bool KayetonV4L2Reader::IsKayetonCamera(std::string_view device_name) {
  const aos::ScopedFD fd(
      open(std::string(device_name).c_str(), O_RDWR | O_NONBLOCK));
  ABSL_PCHECK(fd.get() != -1) << ": Failed to open device " << device_name;
  return KayetonCamera::MaybeOpen(fd.get()) != nullptr;
}

KayetonV4L2Reader::KayetonV4L2Reader(aos::EventLoop *event_loop, aos::Aio *aio,
                                     std::string_view device_name,
                                     std::string_view image_channel,
                                     const CameraStreamSettings *settings,
                                     uint32_t pixel_format)
    : V4L2ReaderBase(event_loop, device_name, image_channel, settings),
      aio_(aio),
      pixel_format_(pixel_format),
      kayeton_(KayetonCamera::MaybeOpen(fd().get())) {
  ABSL_CHECK(kayeton_ != nullptr)
      << ": " << device_name << " isn't a KAYETON camera";
  ABSL_LOG(INFO) << "  KAYETON camera, ISP version "
                 << aos::CheckExpected(kayeton_->IspVersion());

  ReadStored();

  ABSL_CHECK(pixel_format_ == V4L2_PIX_FMT_MJPEG ||
             pixel_format_ == V4L2_PIX_FMT_YUYV);
  ABSL_CHECK(!multiplanar());

  SetFormat(/*raw=*/false);
  ConfigureCameraFromConfig();
  SetImageSettings(*stream_settings_);

  StreamOn();
  streaming_ = true;
  ResetPendingAfterStreamOn();
  aio_->OnReadable(fd().get(), [this]() { OnImageReady(); });
}

KayetonV4L2Reader::~KayetonV4L2Reader() { aio_->DeleteFd(fd().get()); }

void KayetonV4L2Reader::SetFormat(bool raw) {
  // Raw comes as YUYV, two bytes a pixel, whatever pixel_format_ is.
  const uint32_t pixel_format = raw ? V4L2_PIX_FMT_YUYV : pixel_format_;
  struct v4l2_format format;
  memset(&format, 0, sizeof(format));
  format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  const int width = absl::GetFlag(FLAGS_imagewidth) == 0
                        ? stream_settings_->image_width()
                        : absl::GetFlag(FLAGS_imagewidth);
  const int height = absl::GetFlag(FLAGS_imageheight) == 0
                         ? stream_settings_->image_height()
                         : absl::GetFlag(FLAGS_imageheight);
  format.fmt.pix.width = width;
  format.fmt.pix.height = height;
  format.fmt.pix.pixelformat = pixel_format;
  format.fmt.pix.field = V4L2_FIELD_NONE;
  ABSL_PCHECK(Ioctl(VIDIOC_S_FMT, &format) == 0);
  ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.width), width);
  ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.height), height);
  ABSL_CHECK_EQ(static_cast<int>(format.fmt.pix.bytesperline),
                pixel_format == V4L2_PIX_FMT_YUYV ? width * 2 : 0);

  // uvcvideo keeps whatever frame interval the last user of the device set,
  // so always set one.  At 30 fps the isochronous bandwidth uvcvideo reserves
  // can be too small for these cameras' larger frames, which then arrive cut
  // short, so default to 60 fps.  Raw is uncompressed, so it gets its full
  // bandwidth at any rate; 30 fps leaves room on the bus for other cameras.
  struct v4l2_streamparm setfps;
  memset(&setfps, 0, sizeof(setfps));
  setfps.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (raw) {
    setfps.parm.capture.timeperframe.numerator = 1;
    setfps.parm.capture.timeperframe.denominator = 30;
  } else if (absl::GetFlag(FLAGS_imagefps) > 0) {
    setfps.parm.capture.timeperframe.numerator = 1;
    setfps.parm.capture.timeperframe.denominator =
        absl::GetFlag(FLAGS_imagefps);
  } else if (stream_settings_->has_frame_period()) {
    setfps.parm.capture.timeperframe.numerator =
        stream_settings_->frame_period()->numerator();
    setfps.parm.capture.timeperframe.denominator =
        stream_settings_->frame_period()->denominator();
  } else {
    ABSL_VLOG(1) << "No frame_period set; using 60 fps.";
    setfps.parm.capture.timeperframe.numerator = 1;
    setfps.parm.capture.timeperframe.denominator = 60;
  }
  ABSL_PCHECK(Ioctl(VIDIOC_S_PARM, &setfps) == 0);
  ABSL_VLOG(1) << (raw ? "Raw" : "Processed") << " at "
               << setfps.parm.capture.timeperframe.numerator << "/"
               << setfps.parm.capture.timeperframe.denominator << " s a frame";
}

void KayetonV4L2Reader::SetRaw(bool raw) {
  ABSL_VLOG(1) << (raw ? "Switching to raw" : "Switching back from raw");
  const auto change = [this, raw]() {
    aos::CheckExpected(
        kayeton_->SetVideoType(raw ? KayetonCamera::VideoType::kRaw
                               : video_type_ == KayetonVideoType::MONO
                                   ? KayetonCamera::VideoType::kMono
                                   : KayetonCamera::VideoType::kColor));
    SetFormat(raw);
  };
  if (streaming_) {
    RestartStream(change);
  } else {
    // Still being constructed: the constructor starts the stream.
    change();
  }
  raw_ = raw;
  set_format_override(
      raw ? std::optional<ImageFormat>(ImageFormat::BAYER_GRBG10)
          : std::nullopt);
  ResetPendingAfterStreamOn();
  // The first frames after switching can still be the other kind.
  drop_frames_until_ =
      aos::monotonic_clock::now() + std::chrono::milliseconds(400);
}

void KayetonV4L2Reader::OnImageReady() {
  if (!ReadLatestImage()) {
    return;
  }
  // The firmware loads its own tables when streaming starts, so ours go in
  // once frames arrive.  Not sending the image leaves the buffer for the next
  // ReadLatestImage to requeue.
  if (ApplyPendingSettings(aos::monotonic_clock::time_point(
          std::chrono::nanoseconds(LatestImage().monotonic_timestamp_ns())))) {
    ++frames_dropped_;
    return;
  }
  SendLatestImage();
}

void KayetonV4L2Reader::SetExposure(size_t duration) {
  if (duration == 0) {
    UseAutoExposure();
    // That hands the shutter and gain to the ISP.
    applied_shutter_us_.reset();
    sensor_gains_pending_ = true;
    return;
  }
  EnsureManualExposure();
  aos::CheckExpected(kayeton_->SetSensorShutterUs(duration * 100));
  applied_shutter_us_ = duration * 100;
}

void KayetonV4L2Reader::SetGain(size_t gain) {
  const KayetonCamera::GainRange range =
      aos::CheckExpected(kayeton_->SensorGain());
  const uint32_t clamped = std::clamp<size_t>(gain, range.min, range.max);
  if (clamped != gain) {
    ABSL_VLOG(1) << "Clamping gain " << gain << " to " << clamped
                 << ", the camera supports " << range.min << " to "
                 << range.max;
  }
  aos::CheckExpected(kayeton_->SetSensorGain(clamped));
  gain_ = clamped;
  // That rewrote the analog gain register; put analog_gain back.
  sensor_gains_pending_ = true;
}

void KayetonV4L2Reader::EnsureManualExposure() {
  v4l2_control control;
  control.id = V4L2_CID_EXPOSURE_AUTO;
  ABSL_PCHECK(Ioctl(VIDIOC_G_CTRL, &control) == 0);
  if (control.value == V4L2_EXPOSURE_MANUAL) {
    return;
  }
  control.value = V4L2_EXPOSURE_MANUAL;
  ABSL_PCHECK(Ioctl(VIDIOC_S_CTRL, &control) == 0);

  // Writing any UVC exposure control resets the vendor shutter and gain to 0,
  // which hands them back to the ISP.  Never write exposure_time_absolute
  // (its units are nonlinear anyway), and put the gain back.
  const KayetonCamera::GainRange range =
      aos::CheckExpected(kayeton_->SensorGain());
  aos::CheckExpected(kayeton_->SetSensorGain(gain_.value_or(range.min)));
  sensor_gains_pending_ = true;
  applied_shutter_us_.reset();
}

bool KayetonV4L2Reader::SetControl(uint32_t id, int32_t value,
                                   std::optional<int32_t> *last) {
  if (*last == value) {
    return false;
  }
  v4l2_control control;
  control.id = id;
  control.value = value;
  ABSL_PCHECK(Ioctl(VIDIOC_S_CTRL, &control) == 0)
      << ": Failed to set V4L2 control 0x" << std::hex << id << " to "
      << std::dec << value;
  *last = value;
  return true;
}

void KayetonV4L2Reader::SetImageSettings(const CameraStreamSettings &settings) {
  if (settings.has_sharpness() &&
      SetControl(V4L2_CID_SHARPNESS, settings.sharpness(), &sharpness_)) {
    // That put the edge gains back.
    sharpening_pending_ = disable_sharpening_;
  }
  if (settings.has_brightness()) {
    SetControl(V4L2_CID_BRIGHTNESS, settings.brightness(), &brightness_);
  }
  if (settings.has_contrast()) {
    SetControl(V4L2_CID_CONTRAST, settings.contrast(), &contrast_);
  }
  if (settings.has_saturation()) {
    SetControl(V4L2_CID_SATURATION, settings.saturation(), &saturation_);
  }
  if (settings.has_gamma()) {
    SetControl(V4L2_CID_GAMMA, settings.gamma(), &gamma_);
  }
  SetIspSettings(settings.kayeton());
}

void KayetonV4L2Reader::SetIspSettings(const KayetonIspSettings *settings) {
  // Settings which aren't in the config go back to the camera's defaults, so
  // values left behind by other programs (the camera keeps them across
  // resets) don't leak in.
  const KayetonVideoType requested =
      settings != nullptr ? settings->video_type() : KayetonVideoType::COLOR;
  const bool raw = requested == KayetonVideoType::RAW;
  // video_type_ is what processed images are: what they go back to after raw.
  const KayetonVideoType video_type =
      raw ? video_type_.value_or(KayetonVideoType::COLOR) : requested;
  if (video_type_ != video_type && !raw) {
    aos::CheckExpected(
        kayeton_->SetVideoType(video_type == KayetonVideoType::MONO
                                   ? KayetonCamera::VideoType::kMono
                                   : KayetonCamera::VideoType::kColor));
    // That turns the 2x gain on again for color.
    double_gain_pending_ = true;
  }
  video_type_ = video_type;
  set_color(video_type != KayetonVideoType::MONO);
  if (raw != raw_) {
    SetRaw(raw);
  }

  std::optional<KayetonCamera::WhiteBalanceGain> white_balance;
  if (settings != nullptr && settings->has_white_balance()) {
    const KayetonWhiteBalance *gains = settings->white_balance();
    white_balance = KayetonCamera::WhiteBalanceGain{
        .red = gains->red(), .green = gains->green(), .blue = gains->blue()};
    ABSL_CHECK_GT(white_balance->green, 0u)
        << ": A zero green white balance gain selects auto white balance; "
           "leave white_balance out instead.";
  }
  if (white_balance_ != white_balance) {
    aos::CheckExpected(kayeton_->SetWhiteBalanceGain(
        white_balance.value_or(KayetonCamera::WhiteBalanceGain{})));
    white_balance_ = white_balance;
  }

  // What feeds the gamma table depends on the video type and the 2x gain.
  const bool double_gain = settings != nullptr && settings->color_double_gain();
  const KayetonCamera::ToneInput tone_input =
      video_type == KayetonVideoType::MONO ? KayetonCamera::ToneInput::kMono
      : double_gain ? KayetonCamera::ToneInput::kColorDoubleGain
                    : KayetonCamera::ToneInput::kColor;
  std::optional<KayetonCamera::GammaTable> gamma_table;
  if (settings != nullptr) {
    ABSL_CHECK_LE(
        settings->has_linear_tone_gain() + settings->has_srgb_tone_gain() +
            settings->has_srgb_white_level() + settings->has_gamma_table(),
        1)
        << ": Set at most one of linear_tone_gain, srgb_tone_gain, "
           "srgb_white_level and gamma_table.";
  }
  if (settings != nullptr && settings->has_linear_tone_gain()) {
    ABSL_CHECK_GT(settings->linear_tone_gain(), 0.0f);
    gamma_table = KayetonCamera::LinearGammaTable(settings->linear_tone_gain(),
                                                  tone_input);
  } else if (settings != nullptr && settings->has_srgb_tone_gain()) {
    ABSL_CHECK_GT(settings->srgb_tone_gain(), 0.0f);
    gamma_table =
        KayetonCamera::SrgbGammaTable(settings->srgb_tone_gain(), tone_input);
  } else if (settings != nullptr && settings->has_srgb_white_level()) {
    ABSL_CHECK_GT(settings->srgb_white_level(), 0.0f);
    gamma_table = KayetonCamera::SrgbGammaTable(
        255.0 / settings->srgb_white_level(), tone_input);
  } else if (settings != nullptr && settings->has_gamma_table()) {
    ABSL_CHECK_EQ(settings->gamma_table()->size(),
                  KayetonCamera::kGammaTableSize);
    gamma_table.emplace();
    std::copy(settings->gamma_table()->begin(), settings->gamma_table()->end(),
              gamma_table->begin());
  }

  std::optional<uint8_t> jpeg_quality;
  if (settings != nullptr && settings->has_jpeg_quality()) {
    jpeg_quality = settings->jpeg_quality();
    ABSL_CHECK_GE(*jpeg_quality, KayetonCamera::kMinJpegQuality);
    ABSL_CHECK_LE(*jpeg_quality, KayetonCamera::kMaxJpegQuality);
  }
  if (jpeg_quality_ != jpeg_quality) {
    jpeg_quality_pending_ = jpeg_quality.has_value();
    jpeg_quality_ = jpeg_quality;
  }

  std::optional<KayetonCamera::NoiseFilter> noise_filter;
  if (settings != nullptr && settings->has_noise_filter()) {
    switch (settings->noise_filter()) {
      case KayetonNoiseFilter::OFF:
        noise_filter = KayetonCamera::NoiseFilter::kOff;
        break;
      case KayetonNoiseFilter::MEDIUM:
        noise_filter = KayetonCamera::NoiseFilter::kMedium;
        break;
      case KayetonNoiseFilter::FULL:
        noise_filter = KayetonCamera::NoiseFilter::kFull;
        break;
    }
  }
  if (noise_filter_ != noise_filter) {
    if (!noise_filter.has_value() && noise_filter_.has_value()) {
      ABSL_VLOG(1) << "The factory noise filter comes back when "
                      "streaming restarts.";
    }
    noise_filter_pending_ = noise_filter.has_value();
    noise_filter_ = noise_filter;
  }

  // shutter_us overrides exposure_100us, which SetExposure writes (and notes
  // in applied_shutter_us_), so write it whenever it isn't what's there.
  if (settings != nullptr && settings->has_shutter_us() &&
      applied_shutter_us_ != settings->shutter_us()) {
    EnsureManualExposure();
    aos::CheckExpected(kayeton_->SetSensorShutterUs(settings->shutter_us()));
    applied_shutter_us_ = settings->shutter_us();
  }

  // Sensor gains.  SetSensorGain and EnsureManualExposure (above, and in
  // SetGain and SetExposure) rewrite the analog gain, and starting the stream
  // reloads them all, so they go out with the next frame after any of those.
  std::optional<double> analog_gain;
  if (settings != nullptr && settings->has_analog_gain()) {
    // A float: the nearest one to kMaxAnalogGain (14.576) is a hair over it,
    // so check against the floats nearest the limits, then clamp.
    ABSL_CHECK_GE(settings->analog_gain(),
                  static_cast<float>(KayetonCamera::kMinAnalogGain));
    ABSL_CHECK_LE(settings->analog_gain(),
                  static_cast<float>(KayetonCamera::kMaxAnalogGain));
    analog_gain = std::clamp<double>(settings->analog_gain(),
                                     KayetonCamera::kMinAnalogGain,
                                     KayetonCamera::kMaxAnalogGain);
  }
  const double digital_gain =
      settings != nullptr && settings->has_digital_gain()
          ? settings->digital_gain()
          : 1.0;
  ABSL_CHECK_GE(digital_gain, 0.0);
  ABSL_CHECK_LE(digital_gain, KayetonCamera::kMaxDigitalGain);
  KayetonCamera::ColorGains color_gains;
  if (settings != nullptr && settings->has_sensor_color_gains()) {
    color_gains = KayetonCamera::ColorGains{
        .red = settings->sensor_color_gains()->red(),
        .green = settings->sensor_color_gains()->green(),
        .blue = settings->sensor_color_gains()->blue()};
  }
  if (analog_gain_ != analog_gain || digital_gain_ != digital_gain ||
      !(color_gains_ == color_gains)) {
    analog_gain_ = analog_gain;
    digital_gain_ = digital_gain;
    color_gains_ = color_gains;
    sensor_gains_pending_ = true;
  }

  // Writing the UVC sharpness control puts the edge gains back, so
  // SetImageSettings turns them off again when it writes it, as does
  // starting the stream; otherwise only a change needs writing.
  const bool disable_sharpening =
      settings != nullptr && settings->disable_sharpening();
  if (disable_sharpening && !disable_sharpening_) {
    sharpening_pending_ = true;
  }
  if (disable_sharpening_ && !disable_sharpening) {
    ABSL_VLOG(1) << "Sharpening comes back when the sharpness control is "
                    "written or streaming restarts.";
  }
  disable_sharpening_ = disable_sharpening;

  if (double_gain != double_gain_) {
    double_gain_ = double_gain;
    double_gain_pending_ = true;
  }

  std::optional<KayetonCamera::ColorMatrix> color_matrix;
  if (settings != nullptr && settings->has_color_matrix()) {
    ABSL_CHECK_EQ(settings->color_matrix()->size(), 9u)
        << ": color_matrix needs 9 entries.";
    color_matrix.emplace();
    std::copy(settings->color_matrix()->begin(),
              settings->color_matrix()->end(), color_matrix->begin());
  }
  if (color_matrix_ != color_matrix) {
    // Ours, or back to the factory's: the camera keeps the matrix last
    // written until streaming restarts, so writing nothing would leave one
    // taken away in use.
    color_matrix_pending_ = color_matrix.has_value() || color_matrix_.has_value();
    color_matrix_ = color_matrix;
  }

  if (gamma_table_ != gamma_table) {
    if (gamma_table.has_value()) {
      gamma_table_pending_ = true;
    } else if (gamma_table_.has_value()) {
      ABSL_VLOG(1) << "The factory gamma table comes back when streaming "
                      "restarts.";
      gamma_table_pending_ = false;
    }
    gamma_table_ = gamma_table;
  }
}

void KayetonV4L2Reader::ResetPendingAfterStreamOn() {
  // Starting the stream reloads the firmware's register lists: the gamma
  // table, noise filter, sharpening, colour matrix and sensor gains.  Set the
  // JPEG quality once streaming too, to be sure stream setup doesn't reset
  // it.
  gamma_table_pending_ = gamma_table_.has_value();
  jpeg_quality_pending_ = jpeg_quality_.has_value();
  noise_filter_pending_ = noise_filter_.has_value();
  sharpening_pending_ = disable_sharpening_;
  // The firmware turns the 2x gain on for color as it starts streaming.
  double_gain_pending_ = true;
  color_matrix_pending_ = color_matrix_.has_value();
  sensor_gains_pending_ = true;
  // Until they're written again, the camera's are the factory's.
  applied_ = Applied();
}

bool KayetonV4L2Reader::ApplyPendingSettings(
    aos::monotonic_clock::time_point monotonic_eof) {
  // Long enough for a frame which started exposing before the table was
  // loaded to finish reading out and arrive.
  constexpr std::chrono::milliseconds kSettleTime{100};
  if (raw_) {
    // The ISP's settings don't touch raw images, and are applied again on
    // leaving raw (starting the stream reloads them); the sensor's do.
    if (sensor_gains_pending_) {
      if (analog_gain_.has_value()) {
        applied_analog_gain_ =
            aos::CheckExpected(kayeton_->SetAnalogGain(*analog_gain_));
      }
      aos::CheckExpected(kayeton_->SetDigitalGain(digital_gain_));
      aos::CheckExpected(kayeton_->SetColorGains(color_gains_));
      sensor_gains_pending_ = false;
    }
    return monotonic_eof < drop_frames_until_;
  }
  if (jpeg_quality_pending_) {
    // Doesn't corrupt frames, so nothing to drop.
    aos::CheckExpected(kayeton_->SetJpegQuality(*jpeg_quality_));
    jpeg_quality_pending_ = false;
    applied_.jpeg_quality = jpeg_quality_;
    ABSL_VLOG(1) << "Set the KAYETON JPEG quality to "
                 << static_cast<int>(*jpeg_quality_);
  }
  if (noise_filter_pending_) {
    aos::CheckExpected(kayeton_->SetNoiseFilter(*noise_filter_));
    noise_filter_pending_ = false;
    applied_.noise_filter = noise_filter_;
    ABSL_VLOG(1) << "Set the KAYETON noise filter to "
                 << static_cast<int>(*noise_filter_);
  }
  if (sensor_gains_pending_) {
    if (analog_gain_.has_value()) {
      const double actual =
          aos::CheckExpected(kayeton_->SetAnalogGain(*analog_gain_));
      if (applied_analog_gain_ != actual) {
        ABSL_VLOG(1) << "Set the sensor analog gain to " << actual
                     << " (asked for " << *analog_gain_ << ")";
        applied_analog_gain_ = actual;
      }
    }
    aos::CheckExpected(kayeton_->SetDigitalGain(digital_gain_));
    aos::CheckExpected(kayeton_->SetColorGains(color_gains_));
    sensor_gains_pending_ = false;
  }
  if (double_gain_pending_) {
    // Mono has it off whatever; color as configured.
    aos::CheckExpected(kayeton_->SetDoubleGain(
        double_gain_ && video_type_ != KayetonVideoType::MONO));
    double_gain_pending_ = false;
    applied_.double_gain = double_gain_;
  }
  if (sharpening_pending_) {
    aos::CheckExpected(kayeton_->DisableSharpening());
    sharpening_pending_ = false;
    applied_.sharpening_off = true;
    ABSL_VLOG(1) << "Turned the KAYETON edge sharpening off";
  }
  if (color_matrix_pending_) {
    aos::CheckExpected(kayeton_->SetColorMatrix(
        color_matrix_.value_or(KayetonCamera::kFactoryColorMatrix)));
    color_matrix_pending_ = false;
    applied_.color_matrix = color_matrix_.has_value();
    ABSL_VLOG(1) << "Set the KAYETON colour matrix"
                 << (color_matrix_.has_value() ? "" : " back to the factory's");
  }
  if (gamma_table_pending_) {
    ABSL_CHECK(gamma_table_.has_value());
    aos::CheckExpected(kayeton_->SetGammaTable(*gamma_table_));
    gamma_table_pending_ = false;
    applied_.gamma_table = true;
    drop_frames_until_ = aos::monotonic_clock::now() + kSettleTime;
    ABSL_VLOG(1) << "Loaded the KAYETON gamma table";
    return true;
  }
  return monotonic_eof < drop_frames_until_;
}

void KayetonV4L2Reader::ReadStored() {
  stored_camera_info_.reset();
  stored_error_.clear();
  aos::Result<std::optional<aos::FlatbufferVector<StoredCameraInfo>>> info =
      ReadStoredCameraInfo(kayeton_.get());
  if (aos::HasError(info)) {
    stored_error_ = info.error().message();
    ABSL_LOG(WARNING) << "  Can't read the camera info stored on the camera: "
                      << stored_error_;
  } else if (!info->has_value()) {
    ABSL_LOG(INFO) << "  No camera info stored on the camera";
  } else {
    stored_camera_info_.emplace(std::move(**info));
    const StoredCameraInfo &message = stored_camera_info_->message();
    ABSL_LOG(INFO) << "  Camera info stored on the camera, camera_id \""
                   << (message.has_camera_id()
                           ? message.camera_id()->string_view()
                           : std::string_view())
                   << "\", calibration_timestamp "
                   << (message.has_calibration()
                           ? message.calibration()->calibration_timestamp()
                           : 0);
  }
}

void KayetonV4L2Reader::Store(const StoreCameraInfo &request) {
  // Erasing and programming the flash blocks for a while, and its errors are
  // built as strings: not realtime work.  It's done rarely, when a person
  // asks, and the frames it holds up are only late.
  aos::ScopedNotRealtime not_realtime;
  store_sequence_ = request.sequence();
  if (!request.has_info()) {
    store_error_ = "No camera info to store";
    return;
  }
  const aos::Status written = WriteStoredCameraInfo(
      kayeton_.get(),
      absl::Span<const uint8_t>(request.info()->data(), request.info()->size()));
  store_error_ =
      aos::HasError(written) ? std::string(written.error().message()) : "";
  ABSL_LOG(INFO) << "Stored camera info on the camera: "
                 << (store_error_.empty() ? "ok" : store_error_);
  ReadStored();
}

flatbuffers::Offset<KayetonStatus> KayetonV4L2Reader::PackStatus(
    flatbuffers::FlatBufferBuilder *fbb) const {
  const flatbuffers::Offset<StoredCameraInfo> stored =
      stored_camera_info_.has_value()
          // Copied by its extent, which doesn't allocate, unlike
          // RecursiveCopyFlatBuffer: this runs in realtime.
          ? aos::CopyFlatBuffer(&stored_camera_info_->message(), fbb)
          : flatbuffers::Offset<StoredCameraInfo>();
  const flatbuffers::Offset<flatbuffers::String> stored_error =
      stored_error_.empty() ? flatbuffers::Offset<flatbuffers::String>()
                            : fbb->CreateString(stored_error_);
  const flatbuffers::Offset<flatbuffers::String> store_error =
      store_sequence_.has_value() ? fbb->CreateString(store_error_)
                                  : flatbuffers::Offset<flatbuffers::String>();
  KayetonStatus::Builder status(*fbb);
  if (!stored.IsNull()) {
    status.add_stored(stored);
  }
  if (!stored_error.IsNull()) {
    status.add_stored_error(stored_error);
  }
  if (store_sequence_.has_value()) {
    status.add_store_sequence(*store_sequence_);
    status.add_store_error(store_error);
  }
  status.add_video_type(raw_ ? KayetonVideoType::RAW
                             : video_type_.value_or(KayetonVideoType::COLOR));
  if (applied_shutter_us_.has_value()) {
    status.add_shutter_us(*applied_shutter_us_);
  }
  if (applied_analog_gain_.has_value()) {
    status.add_analog_gain(*applied_analog_gain_);
  }
  status.add_digital_gain(digital_gain_);
  if (white_balance_.has_value() && white_balance_->has_value()) {
    status.add_white_balance_red((*white_balance_)->red);
    status.add_white_balance_green((*white_balance_)->green);
    status.add_white_balance_blue((*white_balance_)->blue);
  }
  if (applied_.jpeg_quality.has_value()) {
    status.add_jpeg_quality(*applied_.jpeg_quality);
  }
  if (applied_.noise_filter.has_value()) {
    switch (*applied_.noise_filter) {
      case KayetonCamera::NoiseFilter::kOff:
        status.add_noise_filter(KayetonNoiseFilter::OFF);
        break;
      case KayetonCamera::NoiseFilter::kMedium:
        status.add_noise_filter(KayetonNoiseFilter::MEDIUM);
        break;
      case KayetonCamera::NoiseFilter::kFull:
        status.add_noise_filter(KayetonNoiseFilter::FULL);
        break;
    }
  }
  status.add_sharpening_off(applied_.sharpening_off);
  status.add_double_gain(raw_ || video_type_ == KayetonVideoType::MONO
                             ? false
                             : applied_.double_gain);
  status.add_color_matrix_loaded(applied_.color_matrix);
  status.add_gamma_table_loaded(applied_.gamma_table);
  status.add_frames_dropped(frames_dropped_);
  return status.Finish();
}

}  // namespace frc::vision
