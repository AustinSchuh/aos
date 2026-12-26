#ifndef FRC_VISION_CALIBRATION_FOCUS_TARGET_H_
#define FRC_VISION_CALIBRATION_FOCUS_TARGET_H_

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "opencv2/core.hpp"

#include "frc/vision/util/vision_util_lib.h"

namespace frc::vision {

// The focus target to print.  It's a US letter sheet with two ArUco markers
// above a Siemens star, which has 24 black and white wedges.  The markers
// locate the sheet and give its distance.  How blurry the star is says how well
// the lens is focused.
//
// There are 5 different sheets, 0 to 4, so that several can be seen at once.
// Sheet n has the markers 2n and 2n + 1 from DICT_4X4_50.  Each sheet also has
// two measuring marks, to check the size it printed at, and instructions.
//
// Lengths are in millimeters on the sheet as designed, from its top left
// corner, with x to the right and y down.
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
// The number of wedges in the star, black and white together.
inline constexpr int kSpokes = 24;
// The length of the measuring marks, between their ticks.  Mark A is
// horizontal, and mark B is vertical.
inline constexpr double kMarkMm = 150.0;
}  // namespace focus_target

// Returns a PDF with every sheet, one to a US letter page, to print at 100%.
std::string FocusTargetsPdf();

// Returns a gray image of the sheet, without its text.  This is for tests and
// the simulated robot.
cv::Mat RenderFocusTarget(int sheet, double pixels_per_mm);

// Returns the color of the sheet at (x_mm, y_mm) as designed, either 0 for
// black or 255 for white.  Returns nullopt outside of the sheet.  The text
// isn't included.  Tests use this to draw the sheet exactly.
std::optional<uint8_t> FocusTargetShade(int sheet, double x_mm, double y_mm);

// The size that the sheet printed at.  These are the measured lengths of mark A
// (across) and mark B (down), divided by kMarkMm.
struct PrintScale {
  double across = 1.0;
  double down = 1.0;
};

// What was measured from one sheet in an image.  Pixel coordinates are measured
// from the upper left corner of the first pixel.  See intrinsics in
// calibration.fbs.
struct FocusTargetMeasurement {
  int sheet = -1;
  // How many of its two markers were found.
  int markers = 0;
  // The center of the star and its mean radius, in pixels.
  cv::Point2d center;
  double radius_px = 0.0;
  // How blurry the star is, as the diameter of the defocus disk in pixels.  A
  // point of light that is out of focus makes a disk this big.  nullopt if it
  // couldn't be measured.
  std::optional<double> blur_px;
  // How far away the star's center is, along the camera's axis, in meters.
  double distance_m = 0.0;
  // The angle between the sheet and the camera's sensor, in degrees.  It's 0
  // for a sheet on a wall that the camera faces squarely, wherever it is in the
  // image.
  double tilt_deg = 0.0;
  // The sheet's yaw and pitch in the camera's frame, in degrees.  That frame
  // has x to the right, y down and z forward.  Yaw is about y, and is positive
  // if the left side of the sheet is farther away.  Pitch is about x, and is
  // positive if the bottom is farther away.
  //
  // The sheet's rotation is Ry(yaw) * Rx(pitch) * Rz(roll).
  double yaw_deg = 0.0;
  double pitch_deg = 0.0;
  // The corners of the sheet in the image, clockwise from its top left.
  std::array<cv::Point2f, 4> outline;
};

// Measures the focus targets in `gray`.  At least one of a sheet's markers has
// to be detected.  Sheets whose star can't be located are left out.
//
// `scale` is the size that the sheets printed at.  `lens` can be a guess if the
// camera isn't calibrated yet.  The blur will still be accurate, but the
// distances will be off toward the edges of a wide lens.
std::vector<FocusTargetMeasurement> MeasureFocusTargets(const cv::Mat &gray,
                                                        const CameraLens &lens,
                                                        PrintScale scale);

// Returns the fraction of a sine wave's contrast that is left after it's
// blurred by being out of focus.  That spreads each point into a disk, and
// `cycles_per_disk` is how many cycles of the wave fit across the disk.
//
// The result is negative where the blur swaps light and dark.
double ContrastAfterDefocus(double cycles_per_disk);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_FOCUS_TARGET_H_
