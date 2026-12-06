#ifndef FRC_VISION_CALIBRATION_FOCUS_TARGET_H_
#define FRC_VISION_CALIBRATION_FOCUS_TARGET_H_

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "opencv2/core.hpp"

#include "frc/vision/util/vision_util_lib.h"

namespace frc::vision {

// The focus target: a US letter sheet with two 4x4 ArUco markers above a
// 24-spoke Siemens star, two measuring marks to check its printed size, and
// instructions.  The markers find it and give its distance; the star's blur
// says how well the lens is focused.  Five sheets, 0 to 4, each with its own
// markers (2 n and 2 n + 1, DICT_4X4_50), so several can be seen at once.
//
// Lengths are millimeters on the sheet as designed, from its top left
// corner, x across and y down.
namespace focus_target {
inline constexpr int kSheets = 5;
inline constexpr double kSheetWidthMm = 215.9;
inline constexpr double kSheetHeightMm = 279.4;
inline constexpr double kMarkerMm = 75.0;
inline constexpr std::array<double, 2> kMarkerXMm = {29.95, 110.95};
inline constexpr double kMarkerYMm = 12.0;
inline constexpr double kStarXMm = 107.95;
inline constexpr double kStarYMm = 170.0;
inline constexpr double kStarRadiusMm = 75.0;
inline constexpr int kSpokes = 24;
// The measuring marks: A across, B down, each this long between its ticks.
inline constexpr double kMarkMm = 150.0;
}  // namespace focus_target

// The sheet, as an SVG to print at its size.
std::string FocusTargetSvg(int sheet);

// The sheet, as a one page US letter PDF to print at 100%: the same drawing
// as FocusTargetSvg, in vectors, with the standard Helvetica fonts.
std::string FocusTargetPdf(int sheet);

// The sheet, grey, `pixels_per_mm` across, without its text: for tests and
// the simulated robot.
cv::Mat RenderFocusTarget(int sheet, double pixels_per_mm);

// The sheet's shade at (x_mm, y_mm), as designed: 0 black or 255 white;
// nullopt off the sheet.  For drawing it exactly, as in tests and the
// simulated robot.
std::optional<uint8_t> FocusTargetShade(int sheet, double x_mm, double y_mm);

// How the sheet printed, as measured: the marks A (across) and B (down), over
// what they should be.
struct PrintScale {
  double across = 1.0;
  double down = 1.0;
};

// One target, measured in an image.
struct FocusTargetMeasurement {
  int sheet = -1;
  // How many of its two markers were found.
  int markers = 0;
  // The star's centre, found from the star itself, and its radius, in
  // pixels.
  cv::Point2d centre;
  double radius_px = 0.0;
  // The blur: the diameter of the defocus disk that best explains how the
  // spokes' contrast falls toward the centre, in pixels.  nullopt if it
  // couldn't be measured.
  std::optional<double> blur_px;
  // How far the star's centre is along the camera's axis, meters, and how
  // the sheet sits: its tilt from square to the camera's axis (parallel to
  // the sensor, as on a wall square to the camera), degrees, and that as a
  // turn (positive: its right side farther) and a tip (positive: its bottom
  // farther).  From the markers, with `lens`.
  double distance_m = 0.0;
  double tilt_deg = 0.0;
  double turn_deg = 0.0;
  double tip_deg = 0.0;
  // The sheet's outline in the image, from its top left corner around.
  std::array<cv::Point2f, 4> outline;
};

// Every focus target in `gray`, with its markers found.  `lens` gives
// distances and angles; before a calibration, the guess at one.
std::vector<FocusTargetMeasurement> MeasureFocusTargets(const cv::Mat &gray,
                                                        const CameraLens &lens,
                                                        PrintScale scale);

// What a defocus disk of diameter 1 leaves of a sine's contrast at spatial
// frequency `f` (cycles per unit): 2 J1(pi f) / (pi f).  Signed.
double DiskTransfer(double f);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_FOCUS_TARGET_H_
