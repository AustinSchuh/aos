#ifndef FRC_VISION_SETUP_WAIT_FOR_CALIBRATIONS_H_
#define FRC_VISION_SETUP_WAIT_FOR_CALIBRATIONS_H_

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "aos/configuration.h"
#include "frc/vision/camera_constants_generated.h"

namespace frc::vision {

// What a program needs to know about its cameras.
enum class CalibrationNeeds {
  // Each camera needs a calibration.
  kIntrinsics,
  // Each camera needs a calibration which has its position on the robot, which
  // is fixed_extrinsics.
  kPosition,
};

// Returns a description of what `cameras` need which isn't in the constants,
// for logging.  Returns nullopt if nothing is missing.
std::optional<std::string> MissingCalibrations(const CameraConstants &constants,
                                               std::string_view node_name,
                                               const std::vector<int> &cameras,
                                               CalibrationNeeds needs);

// Blocks until /constants has what `cameras` need.  Use this instead of
// frc::constants::WaitForConstants<CameraConstants>, before going realtime.
//
// A robot which isn't fully set up gets constants without calibrations.  See
// ConstantsForRobot.  With this, programs which need them wait and log what is
// missing, instead of crashing over and over.
//
// Returns false if the program was asked to exit first, with SIGTERM.  The
// caller should exit then.
[[nodiscard]] bool WaitForCalibrations(const aos::Configuration *config,
                                       const std::vector<int> &cameras,
                                       CalibrationNeeds needs);

}  // namespace frc::vision

#endif  // FRC_VISION_SETUP_WAIT_FOR_CALIBRATIONS_H_
