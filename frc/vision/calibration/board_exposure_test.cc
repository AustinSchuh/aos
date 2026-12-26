#include "frc/vision/calibration/board_exposure.h"

#include <algorithm>
#include <chrono>

#include "gtest/gtest.h"

#include "frc/vision/calibration/tuning.h"

namespace frc::vision::testing {
namespace {

namespace chrono = std::chrono;

// Returns how bright the board's white is in an image taken with the exposure
// `e`.  `reflects` is how bright the board is.  At 1, it's exactly white at
// 1000 us and a gain of 1.
double White(const Exposure &e, double reflects) {
  return 255 * tuning::SrgbEncode(
                   std::min(1.0, reflects * e.shutter_us * e.gain / 1000));
}

// A few updates should bring the board to the right brightness, whether it
// starts out dark or bright.
TEST(BoardExposureTest, BringsTheBoardToTheSameWhite) {
  for (const double reflects : {0.005, 0.02, 0.1, 1.0}) {
    BoardExposure exposure({.shutter_us = 5000, .gain = 11.6});
    aos::monotonic_clock::time_point now(chrono::seconds(10));
    for (int i = 0; i < 10; ++i) {
      if (const auto next =
              exposure.Look(now, White(exposure.now(), reflects))) {
        exposure.Set(now, *next);
      }
      now += chrono::seconds(1);
    }
    EXPECT_NEAR(White(exposure.now(), reflects), kBoardWhite, 22) << reflects;
    EXPECT_LE(exposure.now().shutter_us, 16000);
    EXPECT_LE(exposure.now().gain, 14.6);
  }
}

// More light should come from the shutter first, and then from the gain.  Only
// after that should it come from a shutter that is long enough to smear a
// moving board.
TEST(BoardExposureTest, LongShuttersLast) {
  const Exposure bright = ExposureForWhite({4000, 2.0}, kBoardWhite);
  EXPECT_NEAR(bright.shutter_us, 8000, 1);
  EXPECT_NEAR(bright.gain, 1.0, 0.01);
  const Exposure dim = ExposureForWhite({5000, 11.6}, 150);
  EXPECT_NEAR(dim.shutter_us, 8000, 1);
  EXPECT_GT(dim.gain, 11.6);
  const Exposure dimmest = ExposureForWhite({8000, 14.5}, 100);
  EXPECT_NEAR(dimmest.shutter_us, 16000, 1);
}

TEST(BoardExposureTest, WaitsForAChangeToShowAndForgetsWithoutABoard) {
  BoardExposure exposure({.shutter_us = 5000, .gain = 11.6});
  aos::monotonic_clock::time_point now(chrono::seconds(10));
  // Without a board, the exposure should stay as it was saved.
  EXPECT_FALSE(exposure.Look(now, std::nullopt).has_value());
  // This is close enough to leave alone.
  EXPECT_FALSE(exposure.Look(now, 195).has_value());
  const std::optional<Exposure> brighter = exposure.Look(now, 100);
  ASSERT_TRUE(brighter.has_value());
  exposure.Set(now, *brighter);
  EXPECT_FALSE(exposure.Look(now + chrono::milliseconds(300), 100).has_value());
  EXPECT_FALSE(exposure.Look(now + chrono::milliseconds(1000), std::nullopt)
                   .has_value());
  const std::optional<Exposure> back =
      exposure.Look(now + chrono::seconds(5), std::nullopt);
  ASSERT_TRUE(back.has_value());
  EXPECT_EQ(back->shutter_us, 5000);
  EXPECT_EQ(back->gain, 11.6);
}

TEST(BoardExposureTest, WhiteIsTheBoardsNotTheRoomsAround) {
  // The room is bright.  The board is dim, with black and white squares.
  cv::Mat gray(400, 600, CV_8U, cv::Scalar(240));
  std::vector<cv::Point2f> corners;
  for (int y = 0; y < 8; ++y) {
    for (int x = 0; x < 12; ++x) {
      gray(cv::Rect(100 + 30 * x, 80 + 30 * y, 30, 30)) =
          (x + y) % 2 == 0 ? 30 : 90;
      if (x > 0 && y > 0) corners.emplace_back(100 + 30 * x, 80 + 30 * y);
    }
  }
  EXPECT_EQ(BoardWhite(gray, corners), 90);
  corners.resize(3);
  EXPECT_FALSE(BoardWhite(gray, corners).has_value());
}

// Glare on part of the board shouldn't count as its white, because the rest of
// the board would end up too dark.  When most of it is washed out, it should
// count.
TEST(BoardExposureTest, WhiteIsNotTheGlares) {
  cv::Mat board(400, 600, CV_8U, cv::Scalar(20));
  std::vector<cv::Point2f> corners;
  for (int y = 0; y < 8; ++y) {
    for (int x = 0; x < 12; ++x) {
      board(cv::Rect(100 + 30 * x, 80 + 30 * y, 30, 30)) =
          (x + y) % 2 == 0 ? 30 : 150;
      if (x > 0 && y > 0) corners.emplace_back(100 + 30 * x, 80 + 30 * y);
    }
  }
  // Wash out more than a fifth of the board.
  cv::Mat glare = board.clone();
  glare(cv::Rect(240, 80, 120, 130)) = 255;
  EXPECT_EQ(BoardWhite(glare, corners), 150);
  // Wash out about half of it.
  glare(cv::Rect(130, 80, 180, 240)) = 255;
  EXPECT_EQ(BoardWhite(glare, corners), 255);
}

}  // namespace
}  // namespace frc::vision::testing
