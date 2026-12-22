#include "frc/vision/setup/robot_constants.h"

#include <sys/stat.h>

#include <filesystem>
#include <fstream>
#include <system_error>

#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/ascii.h"

#include "aos/flatbuffer_merge.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/util/file.h"
#include "frc/vision/camera/camera_status.h"

namespace frc::vision {

RobotName ChooseRobotName(const RobotSetup *saved,
                          const std::optional<std::string> &robotname_file) {
  if (saved != nullptr && saved->has_robot_name() &&
      saved->robot_name()->size() > 0) {
    return {.name = saved->robot_name()->str(),
            .source = RobotNameSource::SAVED};
  }
  if (robotname_file.has_value()) {
    std::string name(absl::StripAsciiWhitespace(*robotname_file));
    if (!name.empty()) {
      return {.name = std::move(name),
              .source = RobotNameSource::ROBOTNAME_FILE};
    }
  }
  return {};
}

std::optional<aos::FlatbufferDetachedBuffer<RobotSetup>> ReadRobotSetup(
    const std::string &path) {
  const std::optional<std::string> json =
      aos::util::MaybeReadFileToString(path);
  if (!json.has_value()) {
    return std::nullopt;
  }
  aos::FlatbufferDetachedBuffer<RobotSetup> setup =
      aos::JsonToFlatbuffer<RobotSetup>(*json);
  if (setup.span().empty()) {
    ABSL_LOG(ERROR) << "Ignoring " << path << ", which isn't RobotSetup JSON";
    return std::nullopt;
  }
  return setup;
}

bool WriteRobotSetup(const std::string &path, const RobotSetup &setup) {
  // Write to a temporary file and rename it over the old one.  That way, a
  // crash can't leave a partly written file.
  const std::string temporary = path + ".tmp";
  {
    std::ofstream file(temporary, std::ios::trunc);
    file << aos::FlatbufferToJson(&setup, {.multi_line = true}) << "\n";
    file.flush();
    if (!file) {
      return false;
    }
  }
  std::error_code error;
  std::filesystem::rename(temporary, path, error);
  return !error;
}

std::vector<std::optional<CameraModel>> DetectCameras(
    const std::vector<std::string> &devices, std::string_view sysfs) {
  std::vector<std::optional<CameraModel>> models;
  for (const std::string &device : devices) {
    struct stat status;
    if (stat(device.c_str(), &status) != 0) {
      models.push_back(std::nullopt);
      continue;
    }
    const std::optional<UsbDevice> usb = ReadUsbDevice(sysfs, status.st_rdev);
    models.push_back(
        usb.has_value()
            ? IdentifyCamera(usb->vendor_id, usb->product_id, usb->product)
            : CameraModel::UNKNOWN);
  }
  return models;
}

bool IsIdentified(CameraModel model) {
  return model != CameraModel::UNKNOWN && model != CameraModel::ARDUCAM_GENERIC;
}

CameraModel ChooseCameraModel(
    const std::vector<std::optional<CameraModel>> &detected,
    const RobotSetup *saved) {
  for (const std::optional<CameraModel> &model : detected) {
    if (model.has_value() && IsIdentified(*model)) {
      return *model;
    }
  }
  return saved != nullptr ? saved->camera_model() : CameraModel::UNKNOWN;
}

const TeamAndCameraConstants *FindRobot(const CameraConstantsList &list,
                                        uint32_t team, std::string_view name) {
  if (!list.has_constants() || name.empty()) {
    return nullptr;
  }
  for (const TeamAndCameraConstants *robot : *list.constants()) {
    if (robot->team() == team && robot->has_robot_name() &&
        robot->robot_name()->string_view() == name && robot->has_data()) {
      return robot;
    }
  }
  return nullptr;
}

aos::FlatbufferDetachedBuffer<CameraConstants> ConstantsForRobot(
    const CameraConstantsList &list, uint32_t team, std::string_view name,
    CameraModel model) {
  if (const TeamAndCameraConstants *robot = FindRobot(list, team, name)) {
    // Copy this one table at a time, which shares the vtables.  Copying the
    // memory of the parsed JSON as it is would be too big for /constants.
    flatbuffers::FlatBufferBuilder fbb;
    fbb.ForceDefaults(true);
    fbb.Finish(aos::RecursiveCopyFlatBuffer(robot->data(), &fbb));
    return aos::FlatbufferDetachedBuffer<CameraConstants>(fbb.Release());
  }

  // Find the settings for the model, or UNKNOWN's if it has none.
  const CameraStreamSettings *settings = nullptr;
  if (list.has_camera_model_settings()) {
    for (const CameraModelSettings *candidate : *list.camera_model_settings()) {
      if (candidate->model() == model ||
          (settings == nullptr && candidate->model() == CameraModel::UNKNOWN)) {
        settings = candidate->settings();
      }
    }
  }
  ABSL_CHECK(settings != nullptr)
      << ": constants.json has no camera_model_settings for "
      << EnumNameCameraModel(model) << " or UNKNOWN";

  flatbuffers::FlatBufferBuilder fbb;
  fbb.ForceDefaults(true);
  const auto settings_offset = aos::CopyFlatBuffer(settings, &fbb);
  const auto calibrations_offset = fbb.CreateVector(
      std::vector<flatbuffers::Offset<calibration::CameraCalibration>>());
  CameraConstants::Builder builder(fbb);
  builder.add_calibration(calibrations_offset);
  builder.add_default_camera_stream_settings(settings_offset);
  fbb.Finish(builder.Finish());
  return aos::FlatbufferDetachedBuffer<CameraConstants>(fbb.Release());
}

const calibration::CameraCalibration *FindCalibration(
    const CameraConstants &constants, std::string_view node_name,
    int camera_number) {
  if (!constants.has_calibration()) {
    return nullptr;
  }
  for (const calibration::CameraCalibration *calibration :
       *constants.calibration()) {
    if (calibration->has_node_name() &&
        calibration->node_name()->string_view() == node_name &&
        calibration->camera_number() == camera_number) {
      return calibration;
    }
  }
  return nullptr;
}

bool HasPosition(const calibration::CameraCalibration &calibration) {
  return calibration.has_fixed_extrinsics() &&
         calibration.fixed_extrinsics()->has_data() &&
         calibration.fixed_extrinsics()->data()->size() == 16u;
}

}  // namespace frc::vision
