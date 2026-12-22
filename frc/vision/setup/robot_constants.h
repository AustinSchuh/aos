#ifndef FRC_VISION_SETUP_ROBOT_CONSTANTS_H_
#define FRC_VISION_SETUP_ROBOT_CONSTANTS_H_

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "aos/flatbuffers.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_constants_list_generated.h"
#include "frc/vision/setup/robot_setup_generated.h"
#include "frc/vision/setup/robot_setup_status_generated.h"

namespace frc::vision {

// The robot's name, and where it came from.
struct RobotName {
  std::string name;
  RobotNameSource source = RobotNameSource::NONE;
};

// Returns the name saved from the web page, if there is one, or else the one in
// the robotname file.  `saved` may be null.  `robotname_file` is the file's
// contents.  The name is empty if there is neither.
RobotName ChooseRobotName(const RobotSetup *saved,
                          const std::optional<std::string> &robotname_file);

// Reads RobotSetup JSON from `path`.  Returns nullopt if the file doesn't exist
// or can't be parsed.
std::optional<aos::FlatbufferDetachedBuffer<RobotSetup>> ReadRobotSetup(
    const std::string &path);
// Writes `setup` to `path` as JSON.  Returns false if that failed.
bool WriteRobotSetup(const std::string &path, const RobotSetup &setup);

// Returns the model of the camera at each of `devices`, like "/dev/videoa", or
// nullopt if nothing is plugged in there.  This uses their USB IDs, and doesn't
// open them.  `sysfs` is where sysfs is mounted.
std::vector<std::optional<CameraModel>> DetectCameras(
    const std::vector<std::string> &devices, std::string_view sysfs = "/sys");

// Returns whether `model` is a specific model.  It isn't if the camera's USB
// IDs weren't enough to tell.
bool IsIdentified(CameraModel model);

// Returns the model whose settings the robot should use.  There is only one,
// because all of a robot's cameras run at the same image size.
//
// This is the first of `detected` which was identified, or else the saved
// model.  `saved` may be null.  Returns UNKNOWN if there is neither.
CameraModel ChooseCameraModel(
    const std::vector<std::optional<CameraModel>> &detected,
    const RobotSetup *saved);

// Returns the robot's entry in constants.json, or nullptr if it doesn't have
// one.
const TeamAndCameraConstants *FindRobot(const CameraConstantsList &list,
                                        uint32_t team, std::string_view name);

// Returns the constants for a robot.
//
// If the robot has an entry in constants.json, this returns that entry's.
// Otherwise, it returns the settings for `model` from camera_model_settings,
// and no calibrations.  That is enough to stream video.  Programs which need
// calibrations should use WaitForCalibrations.
aos::FlatbufferDetachedBuffer<CameraConstants> ConstantsForRobot(
    const CameraConstantsList &list, uint32_t team, std::string_view name,
    CameraModel model);

// Returns the calibration of a camera, or nullptr if the constants don't have
// one.
const calibration::CameraCalibration *FindCalibration(
    const CameraConstants &constants, std::string_view node_name,
    int camera_number);

// Returns whether a calibration has the camera's position on the robot, which
// is fixed_extrinsics.
bool HasPosition(const calibration::CameraCalibration &calibration);

}  // namespace frc::vision

#endif  // FRC_VISION_SETUP_ROBOT_CONSTANTS_H_
