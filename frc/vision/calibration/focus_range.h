#ifndef FRC_VISION_CALIBRATION_FOCUS_RANGE_H_
#define FRC_VISION_CALIBRATION_FOCUS_RANGE_H_

#include <optional>

namespace frc::vision {

// Returns the hyperfocal distance H, in meters.  That's the nearest distance
// that is in focus when the lens is focused at infinity:
//
//   H = f^2 / (N c) + f
//
// f is `focal_length_mm` and N is `f_number`.  c is the largest blur that still
// counts as in focus, `blur_px` pixels that are each `pixel_pitch_um` wide.
//
// Returns nullopt unless all of the arguments are positive.
std::optional<double> HyperfocalDistance(double focal_length_mm,
                                         double f_number, double pixel_pitch_um,
                                         double blur_px);

// Anything farther away than this, in meters, counts as infinity.  The field is
// only about 16 m long.
inline constexpr double kInfinityM = 20.0;

// The range of distances that are in focus.  far_m is infinity if there is no
// far limit, or if it's past kInfinityM.
struct FocusRange {
  double near_m;
  double far_m;
  double hyperfocal_m;
};

// Returns the range that is in focus when the lens is focused at `focus_m`, in
// meters.  0 or less means that it's focused at infinity.  The other arguments,
// and when this returns nullopt, are the same as for HyperfocalDistance().
std::optional<FocusRange> InFocus(double focal_length_mm, double f_number,
                                  double pixel_pitch_um, double blur_px,
                                  double focus_m);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_FOCUS_RANGE_H_
