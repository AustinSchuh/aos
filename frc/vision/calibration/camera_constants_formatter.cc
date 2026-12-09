#include <set>
#include <string>
#include <string_view>

#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/str_cat.h"

#include "aos/flatbuffers.h"
#include "aos/init.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/util/file.h"
#include "frc/vision/calibration/calibration_validator.h"
#include "frc/vision/camera_constants_list_generated.h"

namespace frc::vision {
namespace {

std::string_view StringOrEmpty(const flatbuffers::String *string) {
  return string == nullptr ? std::string_view() : string->string_view();
}

// Validates the calibrations of one entry at its
// default_camera_stream_settings size.  Logs each problem and returns false if
// there were any.
bool ValidateEntry(std::string_view robot, const CameraConstants &data) {
  const CameraStreamSettings *settings = data.default_camera_stream_settings();
  if (settings == nullptr || settings->image_width() == 0 ||
      settings->image_height() == 0) {
    ABSL_LOG(ERROR) << robot
                    << " has calibrations but no "
                       "default_camera_stream_settings image size to "
                       "validate them at.";
    return false;
  }
  const int width = settings->image_width();
  const int height = settings->image_height();
  bool valid = true;
  for (const calibration::CameraCalibration *calibration :
       *data.calibration()) {
    CalibrationReport report;
    const aos::Status status =
        ValidateCalibration(*calibration, width, height, &report);
    const std::string name = absl::StrCat(
        robot, " node \"", StringOrEmpty(calibration->node_name()),
        "\" camera ", calibration->camera_number(), " (camera_id \"",
        StringOrEmpty(calibration->camera_id()), "\", calibration_timestamp ",
        calibration->calibration_timestamp(), ")");
    if (status.has_value()) {
      ABSL_VLOG(1) << name << ": " << report;
      continue;
    }
    ABSL_LOG(ERROR)
        << name << " fails validation at its robot's "
        << "default_camera_stream_settings size, " << width << "x" << height
        << ":\n"
        << status.error().message() << "\n"
        << report << "\n"
        << "The AprilTag detector can't reliably undistort all of the image "
           "with it.  Recalibrate the camera at "
        << width << "x" << height
        << " with //frc/vision:intrinsics_calibration, or fix "
           "default_camera_stream_settings if the camera captures at another "
           "size.";
    valid = false;
  }
  return valid;
}

// Validates every calibration of every entry at the entry's
// default_camera_stream_settings size, which apriltag_detector runs it at
// unless --width and --height say otherwise.  Logs each problem and returns
// false if there were any.
bool ValidateCalibrations(const CameraConstantsList &constants) {
  bool valid = true;
  for (const TeamAndCameraConstants *entry : *constants.constants()) {
    if (!entry->has_data()) {
      continue;
    }
    const CameraConstants &data = *entry->data();
    const std::string robot =
        absl::StrCat("team ", entry->team(), " robot \"",
                     StringOrEmpty(entry->robot_name()), "\"");

    if (data.has_calibration() && !ValidateEntry(robot, data)) {
      valid = false;
    }

    // All of a robot's cameras run at the same image size and frame rate, so
    // the settings for one camera can't set those.
    if (data.has_camera_stream_settings()) {
      std::set<int> cameras;
      for (const CameraStreamSettingsOverride *camera :
           *data.camera_stream_settings()) {
        if (!cameras.insert(camera->camera_number()).second) {
          ABSL_LOG(ERROR) << robot << " has camera_stream_settings for camera "
                          << camera->camera_number() << " twice.";
          valid = false;
        }
        const CameraStreamSettings *settings = camera->settings();
        if (settings != nullptr &&
            (settings->has_image_width() || settings->has_image_height() ||
             settings->has_frame_period())) {
          ABSL_LOG(ERROR)
              << robot << " camera " << camera->camera_number()
              << "'s camera_stream_settings set its image size or "
                 "frame_period.  Those are the robot's: set them in "
                 "default_camera_stream_settings.";
          valid = false;
        }
      }
    }
  }
  return valid;
}

}  // namespace
}  // namespace frc::vision

int main(int argc, char **argv) {
  ::aos::InitGoogle(&argc, &argv);

  ABSL_CHECK(argc == 3)
      << ": Expected input and output json files to be passed in.";

  aos::FlatbufferDetachedBuffer<frc::vision::CameraConstantsList> constants =
      aos::JsonFileToFlatbuffer<frc::vision::CameraConstantsList>(argv[1]);

  // Make sure the file is valid json before we output a formatted version.
  ABSL_CHECK(constants.message().constants() != nullptr)
      << ": Failed to parse " << std::string(argv[2]);

  if (!frc::vision::ValidateCalibrations(constants.message())) {
    return 1;
  }

  aos::util::WriteStringToFileOrDie(
      std::string(argv[2]),
      aos::FlatbufferToJson(constants, {.multi_line = true}));

  return 0;
}
