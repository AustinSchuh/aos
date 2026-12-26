#include "frc/vision/calibration/focus_range.h"

#include <cmath>

#include "gtest/gtest.h"

namespace frc::vision::testing {
namespace {

// This is an AR0234 with a 3.3 mm f/1.1 lens.
TEST(FocusRangeTest, HyperfocalDistance) {
  EXPECT_NEAR(*HyperfocalDistance(3.3, 1.1, 3.0, 1.0), 3.3033, 1e-4);
  EXPECT_NEAR(*HyperfocalDistance(3.3, 1.1, 3.0, 2.0), 1.6533, 1e-4);
  EXPECT_FALSE(HyperfocalDistance(0.0, 1.1, 3.0, 2.0).has_value());
  EXPECT_FALSE(HyperfocalDistance(3.3, 1.1, 3.0, 0.0).has_value());
}

// Focused at infinity, everything past H is in focus.  Focused at H, everything
// past H / 2 is.  Focused closer than that, there is a far limit too.
TEST(FocusRangeTest, InFocusDependsOnWhereItsFocused) {
  const FocusRange infinity = *InFocus(3.3, 1.1, 3.0, 2.0, 0.0);
  EXPECT_NEAR(infinity.near_m, 1.6533, 1e-4);
  EXPECT_TRUE(std::isinf(infinity.far_m));
  const FocusRange hyperfocal = *InFocus(3.3, 1.1, 3.0, 2.0, 1.6533);
  EXPECT_NEAR(hyperfocal.near_m, 0.8267, 1e-3);
  EXPECT_TRUE(std::isinf(hyperfocal.far_m));
  // The far limit counts as infinity if it's past the field.  Focused just
  // short of H, it's about 9 km.  Focused at 1.5 m, it's about 16.2 m, which
  // isn't past the field.
  EXPECT_TRUE(std::isinf(InFocus(3.3, 1.1, 3.0, 2.0, 1.653)->far_m));
  EXPECT_NEAR(InFocus(3.3, 1.1, 3.0, 2.0, 1.5)->far_m, 1.6533 * 1.5 / 0.1533,
              1e-2);
  const FocusRange near = *InFocus(3.3, 1.1, 3.0, 2.0, 1.0);
  EXPECT_NEAR(near.near_m, 1.6533 / 2.6533, 1e-3);
  EXPECT_NEAR(near.far_m, 1.6533 / 0.6533, 1e-3);
}

}  // namespace
}  // namespace frc::vision::testing
