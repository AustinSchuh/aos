#include "frc/vision/util/charuco_board.h"

#include "gtest/gtest.h"

namespace frc::vision::testing {

TEST(CharucoBoardTest, PresetsAreValid) {
  ASSERT_FALSE(BoardPresets().empty());
  for (const NamedBoard &preset : BoardPresets()) {
    EXPECT_TRUE(ValidateBoardSpec(preset.spec).has_value()) << preset.name;
  }
}

TEST(CharucoBoardTest, RefusesBadBoards) {
  calibration::BoardSpecT spec = DefaultBoard();
  spec.squares_x = 2;
  EXPECT_FALSE(ValidateBoardSpec(spec).has_value());

  spec = DefaultBoard();
  spec.marker_length = spec.square_length;
  EXPECT_FALSE(ValidateBoardSpec(spec).has_value());

  spec = DefaultBoard();
  spec.square_length = 0.0;
  EXPECT_FALSE(ValidateBoardSpec(spec).has_value());

  spec = DefaultBoard();
  spec.dictionary = calibration::ArucoDictionary::UNKNOWN;
  EXPECT_FALSE(ValidateBoardSpec(spec).has_value());

  // 15x15 needs 112 markers, more than DICT_5X5_100 has.
  spec = DefaultBoard();
  spec.squares_x = 15;
  spec.squares_y = 15;
  EXPECT_FALSE(ValidateBoardSpec(spec).has_value());
  spec.dictionary = calibration::ArucoDictionary::DICT_5X5_250;
  EXPECT_TRUE(ValidateBoardSpec(spec).has_value());
}

TEST(CharucoBoardTest, MakesTheBoard) {
  const calibration::BoardSpecT spec = DefaultBoard();
  cv::Ptr<cv::aruco::CharucoBoard> board = MakeCharucoBoard(spec);
  EXPECT_EQ(board->getChessboardSize(), cv::Size(14, 9));
  EXPECT_FLOAT_EQ(board->getSquareLength(), 0.04f);
  EXPECT_FLOAT_EQ(board->getMarkerLength(), 0.03f);
  // The inner corners: 13x8.
#if CV_VERSION_MINOR >= 9
  EXPECT_EQ(board->getChessboardCorners().size(), 13u * 8u);
#else
  EXPECT_EQ(board->chessboardCorners.size(), 13u * 8u);
#endif
}

}  // namespace frc::vision::testing
