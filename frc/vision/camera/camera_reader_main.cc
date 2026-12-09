#include <linux/videodev2.h>

#include <memory>
#include <string>

#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"

#include "aos/events/shm_event_loop.h"
#include "aos/init.h"
#include "aos/logging/logging.h"
#include "frc/constants/constants_sender_lib.h"
#include "frc/vision/camera/camera_status.h"
#include "frc/vision/camera/kayeton_v4l2_reader.h"
#include "frc/vision/camera/v4l2_reader.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/require_realtime.h"
#include "frc/vision/stream_settings.h"

ABSL_FLAG(std::string, config, "aos_config.json",
          "Path to the config file to use.");
ABSL_FLAG(std::string, channel, "/camera", "What camera channel to use.");
ABSL_FLAG(std::string, viddevice, "/dev/video0", "What video device to use.");
ABSL_FLAG(int32_t, exposure, -1,
          "Exposure time, in 100us increments; 0 implies auto exposure; -1 "
          "defers to the constants file.");
ABSL_FLAG(bool, yuyv, false,
          "If true, stream uncompressed YUYV instead of MJPEG (KAYETON "
          "cameras only).  The image must fit in the image channel's "
          "max_size.");

namespace frc::vision {

void CameraReaderMain() {
  aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));

  frc::constants::WaitForConstants<CameraConstants>(&config.message());

  aos::ShmEventLoop event_loop(&config.message());

  const frc::constants::ConstantsFetcher<CameraConstants> calibration_data(
      &event_loop);

  ABSL_CHECK(calibration_data.constants().has_default_camera_stream_settings())
      << ": Must provide camera stream settings for camera initialization.";

  // The settings for this camera.  They are the robot's defaults, with this
  // camera's own settings merged over them.
  const std::optional<int> camera_number =
      CameraNumberOfChannel(absl::GetFlag(FLAGS_channel));
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> settings_buffer =
      camera_number.has_value()
          ? StreamSettingsFor(calibration_data.constants(), *camera_number)
          : MergeStreamSettings(
                calibration_data.constants().default_camera_stream_settings(),
                nullptr);
  const CameraStreamSettings *const stream_settings =
      &settings_buffer.message();

  uint32_t last_exposure = stream_settings->exposure_100us();
  uint32_t last_gain = stream_settings->gain();

  // KAYETON cameras need their own reader, which controls the sensor and ISP
  // through the vendor extension unit.  Having that unit is how they are
  // recognized.
  const std::string device = absl::GetFlag(FLAGS_viddevice);
  std::unique_ptr<V4L2ReaderBase> v4l2_reader;
  // Only set for KAYETON cameras.  They have image processing settings too.
  KayetonV4L2Reader *kayeton_reader = nullptr;
  if (KayetonV4L2Reader::IsKayetonCamera(device)) {
    auto reader = std::make_unique<KayetonV4L2Reader>(
        &event_loop, event_loop.aio(), device, absl::GetFlag(FLAGS_channel),
        stream_settings,
        absl::GetFlag(FLAGS_yuyv) ? V4L2_PIX_FMT_YUYV : V4L2_PIX_FMT_MJPEG);
    kayeton_reader = reader.get();
    v4l2_reader = std::move(reader);
  } else {
    ABSL_CHECK(!absl::GetFlag(FLAGS_yuyv))
        << ": --yuyv is only supported on KAYETON cameras.";
    v4l2_reader = std::make_unique<MjpegV4L2Reader>(
        &event_loop, event_loop.aio(), device, absl::GetFlag(FLAGS_channel),
        stream_settings);
  }
  // If the exposure flag is set to override the constants, use it.
  const int32_t exposure_flag = absl::GetFlag(FLAGS_exposure);
  if (exposure_flag >= 0) {
    last_exposure = exposure_flag;
    if (exposure_flag > 0) {
      ABSL_LOG(INFO)
          << "Setting camera to Manual Exposure mode with exposure = "
          << exposure_flag << " or "
          << static_cast<double>(exposure_flag) / 10.0 << " ms";
      v4l2_reader->SetExposure(exposure_flag);
    } else {
      ABSL_LOG(INFO) << "Setting camera to use Auto Exposure";
      v4l2_reader->UseAutoExposure();
    }
  }

  CameraStatusSender status_sender(&event_loop, v4l2_reader.get(),
                                   absl::GetFlag(FLAGS_viddevice),
                                   absl::GetFlag(FLAGS_channel));
  // A KAYETON camera's reader sets this from the video type.  For the others,
  // it depends on the camera's model.
  if (kayeton_reader == nullptr) {
    v4l2_reader->set_color(IsColor(status_sender.model()));
  } else {
    // Report the settings the camera has been given in the status.
    status_sender.set_kayeton_status(
        [kayeton_reader](flatbuffers::FlatBufferBuilder *fbb) {
          return kayeton_reader->PackStatus(fbb);
        });
  }
  ABSL_LOG(INFO) << "Images are " << (v4l2_reader->color() ? "color" : "mono");

  event_loop.MakeWatcher(
      "/camera", [&v4l2_reader, kayeton_reader, &last_exposure,
                  &last_gain](const CameraStreamSettings &settings) {
        if (settings.has_exposure_100us() &&
            settings.exposure_100us() != last_exposure) {
          // 0 means auto exposure, like it does in the constants.
          if (settings.exposure_100us() == 0) {
            // AOS_LOG doesn't allocate, unlike ABSL_LOG.  This can be realtime.
            AOS_LOG(INFO, "Switching to auto exposure\n");
            v4l2_reader->UseAutoExposure();
          } else {
            AOS_LOG(INFO, "Setting exposure to %.1f ms\n",
                    settings.exposure_100us() / 10.0);
            v4l2_reader->SetExposure(settings.exposure_100us());
          }
          last_exposure = settings.exposure_100us();
        }

        if (settings.has_gain() && last_gain != settings.gain()) {
          v4l2_reader->SetGain(settings.gain());
          last_gain = settings.gain();
        }

        if (kayeton_reader != nullptr) {
          kayeton_reader->SetImageSettings(settings);
        }
      });

  // calibration_server sends this to store a calibration on a KAYETON camera.
  // It can't do that itself, because this process owns the camera.
  if (kayeton_reader != nullptr) {
    event_loop.MakeWatcher("/camera",
                           [kayeton_reader](const StoreCameraInfo &request) {
                             kayeton_reader->Store(request);
                           });
  }

  // Run realtime, with the priority from the config.
  RequireRealtime(&event_loop);
  event_loop.Run();
}

}  // namespace frc::vision

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);
  frc::vision::CameraReaderMain();
}
