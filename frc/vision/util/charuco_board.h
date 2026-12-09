#ifndef FRC_VISION_UTIL_CHARUCO_BOARD_H_
#define FRC_VISION_UTIL_CHARUCO_BOARD_H_

#include <ostream>
#include <string>
#include <vector>

#include "opencv2/aruco/charuco.hpp"

#include "aos/util/status.h"
#include "frc/vision/calibration_generated.h"

namespace frc::vision {

namespace calibration {
// Here, with BoardSpecT, for it to be found from any namespace.
std::ostream &operator<<(std::ostream &os, const BoardSpecT &spec);
}  // namespace calibration

// A board with a name, for the page's list.
struct NamedBoard {
  std::string name;
  calibration::BoardSpecT spec;
};

// The boards the calibration tools have used, by the flags that chose them.
std::vector<NamedBoard> BoardPresets();

// The first of them, which the calibration tools use unless told otherwise.  A
// BoardSpecT itself starts with every field 0.
calibration::BoardSpecT DefaultBoard();

// Whether `spec` describes a board OpenCV can detect: at least 3 squares each
// way, a marker smaller than its square, and a dictionary with a marker for
// every white square.
[[nodiscard]] aos::Status ValidateBoardSpec(
    const calibration::BoardSpecT &spec);

// The OpenCV board for `spec`, which must be valid.
cv::Ptr<cv::aruco::CharucoBoard> MakeCharucoBoard(
    const calibration::BoardSpecT &spec);

}  // namespace frc::vision

#endif  // FRC_VISION_UTIL_CHARUCO_BOARD_H_
