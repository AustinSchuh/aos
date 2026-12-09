#include <algorithm>
#include <chrono>
#include <string>
#include <string_view>
#include <thread>

#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/status/status.h"

#include "absl/strings/str_cat.h"

#include "aos/events/shm_event_loop.h"
#include "aos/flatbuffer_merge.h"
#include "aos/flatbuffers.h"
#include "aos/init.h"
#include "aos/time/time.h"
#include "frc/orin/gpu_apriltag.h"
#include "frc/vision/calibration/calibration_validator.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_status_generated.h"
#include "frc/vision/detector_calibration_generated.h"
#include "frc/vision/detection/camera_own_calibration.h"
#include "frc/vision/require_realtime.h"
#include "frc/vision/stream_settings.h"

ABSL_FLAG(std::string, channel, "/camera", "Channel name");
ABSL_FLAG(std::string, config, "aos_config.json",
          "Path to the config file to use.");

ABSL_FLAG(uint32_t, width, 0,
          "Width of the image in pixels. Set to zero to use values from the "
          "constants channel.");
ABSL_FLAG(uint32_t, height, 0,
          "Height of the image in pixels. Set to zero to use values from the "
          "constants channel.");
ABSL_FLAG(bool, flash_calibration, true,
          "If true, and the camera keeps a calibration in its own flash (a "
          "KAYETON's, as camera_reader reports it), detect with that camera's "
          "intrinsics, not the constants': the robot's constants still give "
          "where it's mounted.");
ABSL_FLAG(int32_t, flash_wait_ms, 10000,
          "How long to wait at startup for camera_reader to say what the "
          "camera keeps in its flash, before using the constants'.");
ABSL_FLAG(bool, linearize_edges, true,
          "If true and the camera stream settings say the camera produces "
          "sRGB encoded images, undo the encoding before refining tag edges.");

namespace frc::vision {

const calibration::CameraCalibration *FindCameraCalibration(
    const CameraConstants &calibration_data, std::string_view node_name,
    int camera_number) {
  ABSL_CHECK(calibration_data.has_calibration());
  for (const calibration::CameraCalibration *candidate :
       *calibration_data.calibration()) {
    if (candidate->node_name()->string_view() != node_name ||
        candidate->camera_number() != camera_number) {
      continue;
    }
    return candidate;
  }
  ABSL_LOG(FATAL) << ": Failed to find camera calibration for " << node_name
                  << " and camera number " << camera_number;
}

// Dies unless the detector can undistort every point of a width x height
// image with calibration, or constants waives the calibration.  The build
// validates calibrations at default_camera_stream_settings' size, but --width
// and --height can change it, and the deployed constants can differ.
void CheckCalibration(const CameraConstants &constants,
                      const calibration::CameraCalibration &calibration,
                      int width, int height) {
  const aos::monotonic_clock::time_point start = aos::monotonic_clock::now();
  CalibrationReport report;
  const absl::Status status =
      ValidateCalibration(calibration, width, height, &report);
  const std::string_view camera_id =
      calibration.has_camera_id() ? calibration.camera_id()->string_view()
                                  : std::string_view();
  ABSL_LOG(INFO) << "Validated camera_id \"" << camera_id
                 << "\" calibration_timestamp "
                 << calibration.calibration_timestamp() << " in "
                 << std::chrono::duration<double, std::milli>(
                        aos::monotonic_clock::now() - start)
                        .count()
                 << " ms: " << report;
  if (status.ok()) {
    return;
  }
  const bool waived =
      constants.has_waived_calibrations() &&
      std::any_of(constants.waived_calibrations()->begin(),
                  constants.waived_calibrations()->end(),
                  [&](const CalibrationId *waiver) {
                    return (waiver->has_camera_id()
                                ? waiver->camera_id()->string_view()
                                : std::string_view()) == camera_id &&
                           waiver->calibration_timestamp() ==
                               calibration.calibration_timestamp();
                  });
  ABSL_CHECK(waived) << ": The calibration of camera_id \"" << camera_id
                     << "\" (calibration_timestamp "
                     << calibration.calibration_timestamp()
                     << ") fails validation at " << width << "x" << height
                     << ", so the detector can't reliably undistort all of "
                        "the image:\n"
                     << status.message() << "\nRecalibrate the camera at "
                     << width << "x" << height
                     << ", run it at the size it was calibrated at, or add "
                        "its camera_id and calibration_timestamp to the "
                        "robot's waived_calibrations to run it anyway.";
  ABSL_LOG(WARNING) << "The calibration of camera_id \"" << camera_id
                    << "\" fails validation at " << width << "x" << height
                    << ", and runs anyway because it is in "
                       "waived_calibrations:\n"
                    << status.message();
}

// The calibration to detect with, and where it came from.
struct CalibrationInUse {
  aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> calibration;
  CalibrationSource source;
  // Why it's the constants', when it is.
  std::string why;
};

// The robot's calibration of this camera, with the camera's own parts
// (intrinsics, distortion, its id, when, and the board) from what it keeps in
// its flash, if it keeps a calibration there.  What belongs to the robot,
// where the camera's mounted, stays the constants'.  Waits up to
// --flash_wait_ms for camera_reader to say.
CalibrationInUse CalibrationToUse(aos::EventLoop *event_loop, int camera,
                                  const calibration::CameraCalibration &robots) {
  const auto constants = [&](std::string why) {
    ABSL_LOG(INFO) << "Camera " << camera
                   << ": using the constants' calibration: " << why;
    return CalibrationInUse{
        .calibration = aos::RecursiveCopyFlatBuffer(&robots),
        .source = CalibrationSource::CONSTANTS,
        .why = std::move(why)};
  };
  if (!absl::GetFlag(FLAGS_flash_calibration)) {
    return constants("told not to use the camera's own (--noflash_calibration)");
  }
  aos::Fetcher<CameraStatus> status_fetcher =
      event_loop->MakeFetcher<CameraStatus>(absl::StrCat("/camera", camera));
  const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::milliseconds(absl::GetFlag(FLAGS_flash_wait_ms));
  while (!status_fetcher.Fetch()) {
    if (std::chrono::steady_clock::now() > deadline) {
      return constants(absl::StrCat("camera_reader didn't say what the camera ",
                                    "keeps within ",
                                    absl::GetFlag(FLAGS_flash_wait_ms),
                                    " ms of starting"));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  const CameraStatus &status = *status_fetcher;
  if (!status.has_kayeton()) {
    return constants("the camera has no flash to keep a calibration in");
  }
  if (!status.kayeton()->has_stored() ||
      !status.kayeton()->stored()->has_calibration()) {
    return constants("the camera keeps no calibration in its flash");
  }
  const calibration::CameraCalibration &own =
      *status.kayeton()->stored()->calibration();
  if (!own.has_intrinsics() || own.intrinsics()->size() != 9 ||
      !own.has_dist_coeffs()) {
    return constants("the calibration in the camera's flash is incomplete");
  }
  aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> merged =
      WithCamerasOwn(robots, own);
  const std::string_view constants_id =
      robots.has_camera_id() ? robots.camera_id()->string_view() : "";
  const std::string_view camera_id =
      merged.message().has_camera_id()
          ? merged.message().camera_id()->string_view()
          : "";
  ABSL_LOG(INFO) << "Using camera " << camera
                 << "'s own calibration, camera_id \"" << camera_id
                 << "\" calibration_timestamp "
                 << merged.message().calibration_timestamp()
                 << ", from its flash";
  if (constants_id != camera_id) {
    ABSL_LOG(WARNING) << "The constants' calibration of camera " << camera
                      << " is camera_id \"" << constants_id
                      << "\", but the camera is \"" << camera_id
                      << "\": using the camera's, mounted where the "
                         "constants say";
  }
  return CalibrationInUse{.calibration = std::move(merged),
                          .source = CalibrationSource::CAMERA_FLASH,
                          .why = ""};
}

// What the detector says about its calibration, built before it runs
// realtime, so sending it only copies.
aos::FlatbufferDetachedBuffer<DetectorCalibration> DetectorCalibrationMessage(
    const CalibrationInUse &in_use) {
  flatbuffers::FlatBufferBuilder fbb;
  fbb.ForceDefaults(true);
  const auto calibration = aos::CopyFlatBuffer(&in_use.calibration.message(), &fbb);
  const auto why = fbb.CreateString(in_use.why);
  DetectorCalibration::Builder builder(fbb);
  builder.add_source(in_use.source);
  builder.add_why(why);
  builder.add_calibration(calibration);
  fbb.Finish(builder.Finish());
  return aos::FlatbufferDetachedBuffer<DetectorCalibration>(fbb.Release());
}

void GpuApriltagDetector() {
  aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));

  frc::constants::WaitForConstants<CameraConstants>(&config.message());

  aos::ShmEventLoop event_loop(&config.message());

  const frc::constants::ConstantsFetcher<CameraConstants> calibration_data(
      &event_loop);

  ABSL_CHECK_GE(absl::GetFlag(FLAGS_channel).length(), 8u)
      << ": Channel name must be of the form /cameraX*";
  int camera_id = std::stoi(absl::GetFlag(FLAGS_channel).substr(7, 1));
  const CalibrationInUse in_use = CalibrationToUse(
      &event_loop, camera_id,
      *FindCameraCalibration(calibration_data.constants(),
                             event_loop.node()->name()->string_view(),
                             camera_id));
  const frc::vision::calibration::CameraCalibration *calibration =
      &in_use.calibration.message();
  // Which it is, for the page: now, and each second, so a page opened later
  // sees it.
  const aos::FlatbufferDetachedBuffer<DetectorCalibration> in_use_message =
      DetectorCalibrationMessage(in_use);
  aos::Sender<DetectorCalibration> in_use_sender =
      event_loop.MakeSender<DetectorCalibration>(
          absl::StrCat("/camera", camera_id));
  aos::TimerHandler *const in_use_timer = event_loop.AddTimer(
      [&]() { in_use_sender.CheckOk(in_use_sender.Send(in_use_message)); });
  event_loop.OnRun([&]() {
    in_use_timer->Schedule(event_loop.monotonic_now(), std::chrono::seconds(1));
  });

  ABSL_CHECK(calibration_data.constants().has_default_camera_stream_settings())
      << ": Must provide camera stream settings for image width/height.";

  // This camera's settings: the robot's, with its own over them.
  const aos::FlatbufferDetachedBuffer<CameraStreamSettings> settings_buffer =
      StreamSettingsFor(calibration_data.constants(), camera_id);
  const CameraStreamSettings *const stream_settings =
      &settings_buffer.message();

  const uint32_t width = absl::GetFlag(FLAGS_width) > 0
                             ? absl::GetFlag(FLAGS_width)
                             : stream_settings->image_width();
  const uint32_t height = absl::GetFlag(FLAGS_height) > 0
                              ? absl::GetFlag(FLAGS_height)
                              : stream_settings->image_height();
  CheckCalibration(calibration_data.constants(), *calibration, width, height);

  frc::apriltag::ApriltagDetector detector(
      &event_loop, absl::GetFlag(FLAGS_channel), calibration, width, height);

  if (absl::GetFlag(FLAGS_linearize_edges) && stream_settings->has_kayeton() &&
      (stream_settings->kayeton()->has_srgb_tone_gain() ||
       stream_settings->kayeton()->has_srgb_white_level())) {
    ABSL_LOG(INFO) << "Images are sRGB encoded; linearizing them to refine "
                      "tag edges";
    detector.SetEdgeLinearization(
        frc::apriltag::GpuDetector::SrgbEdgeLinearization());
  }

  detector.PinMemory(&event_loop);

  // TODO(austin): Figure out our core pinning strategy.
  // event_loop.SetRuntimeAffinity(aos::MakeCpusetFromCpus({5}));

  // Realtime, at the priority the config gives it.
  RequireRealtime(&event_loop);

  ABSL_LOG(INFO) << "Running event loop";
  // TODO(austin): Pre-warm it...
  event_loop.Run();
}

}  // namespace frc::vision

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);
  frc::vision::GpuApriltagDetector();

  return 0;
}
