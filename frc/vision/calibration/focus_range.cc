#include "frc/vision/calibration/focus_range.h"

#include <limits>

namespace frc::vision {

std::optional<double> HyperfocalDistance(double focal_length_mm,
                                         double f_number, double pixel_pitch_um,
                                         double blur_px) {
  if (!(focal_length_mm > 0) || !(f_number > 0) || !(pixel_pitch_um > 0) ||
      !(blur_px > 0)) {
    return std::nullopt;
  }
  const double c_mm = blur_px * pixel_pitch_um / 1000.0;
  return (focal_length_mm * focal_length_mm / (f_number * c_mm) +
          focal_length_mm) /
         1000.0;
}

std::optional<FocusRange> InFocus(double focal_length_mm, double f_number,
                                  double pixel_pitch_um, double blur_px,
                                  double focus_m) {
  const std::optional<double> hyperfocal =
      HyperfocalDistance(focal_length_mm, f_number, pixel_pitch_um, blur_px);
  if (!hyperfocal.has_value()) {
    return std::nullopt;
  }
  // With the lens focused at s, distances from H s / (H + s) to H s / (H - s)
  // are in focus.  At s = H, the far limit reaches infinity and the near limit
  // is H / 2.  Focused at infinity, the near limit is H.
  const double H = *hyperfocal;
  const double infinity = std::numeric_limits<double>::infinity();
  if (!(focus_m > 0)) {
    return FocusRange{.near_m = H, .far_m = infinity, .hyperfocal_m = H};
  }
  const double s = focus_m;
  const double far = s < H ? H * s / (H - s) : infinity;
  return FocusRange{.near_m = H * s / (H + s),
                    .far_m = far <= kInfinityM ? far : infinity,
                    .hyperfocal_m = H};
}

}  // namespace frc::vision
