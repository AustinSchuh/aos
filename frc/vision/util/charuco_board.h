#ifndef FRC_VISION_UTIL_CHARUCO_BOARD_H_
#define FRC_VISION_UTIL_CHARUCO_BOARD_H_

#include <array>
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

// The OpenCV board for `spec`, which must be valid, for its functions which
// take one.  Everything else takes the spec.
cv::Ptr<cv::aruco::CharucoBoard> MakeCharucoBoard(
    const calibration::BoardSpecT &spec);

// OpenCV's predefined dictionary `id`, like cv::aruco::DICT_4X4_50.
cv::Ptr<cv::aruco::Dictionary> PredefinedDictionary(int id);

// A board's inner corners, by id, in meters, x across it and y down it.
std::vector<cv::Point3f> ChessboardCorners(const calibration::BoardSpecT &spec);

// The dictionary its markers are from.
cv::Ptr<cv::aruco::Dictionary> BoardDictionary(
    const calibration::BoardSpecT &spec);

// Each of its markers: its id, and its corners, clockwise from its top left.
struct BoardMarker {
  int id;
  std::array<cv::Point3f, 4> corners;
};

std::vector<BoardMarker> BoardMarkers(const calibration::BoardSpecT &spec);

// The inner corners that were found in one image of a board: their ids, and
// where each one is in the image, in pixels from the upper left corner of the
// first pixel.  See calibration.fbs.  The lens's distortion is still in them,
// because that's what an intrinsics calibration needs.
struct CharucoCapture {
  std::vector<int> ids;
  std::vector<cv::Point2f> corners;
};

// The board as printed, edge to edge, `square_px` pixels a square: inner corner
// (i, j), from 1, is at (i, j) * square_px - 0.5.
cv::Mat DrawBoard(const calibration::BoardSpecT &spec, int square_px);

}  // namespace frc::vision

#endif  // FRC_VISION_UTIL_CHARUCO_BOARD_H_
