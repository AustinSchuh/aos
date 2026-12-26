#include "frc/vision/util/charuco_board.h"

#include <array>
#include <cmath>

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
  // Its inner corners, 13x8, are where we say.
#if CV_VERSION_MINOR >= 9
  const std::vector<cv::Point3f> theirs = board->getChessboardCorners();
#else
  const std::vector<cv::Point3f> theirs = board->chessboardCorners;
#endif
  const std::vector<cv::Point3f> ours = ChessboardCorners(spec);
  ASSERT_EQ(ours.size(), 13u * 8u);
  ASSERT_EQ(theirs.size(), ours.size());
  for (size_t i = 0; i < ours.size(); ++i) {
    EXPECT_LT(cv::norm(ours[i] - theirs[i]), 1e-6) << i;
  }
}

// Where the print has each marker and inner corner is where the board says they
// are: a marker's border is black just inside its corners, and around an inner
// corner black and white squares alternate.
TEST(CharucoBoardTest, DrawsWhatItSays) {
  const calibration::BoardSpecT spec = DefaultBoard();
  constexpr int kSquare = 56;
  const cv::Mat print = DrawBoard(spec, kSquare);
  ASSERT_EQ(print.size(), cv::Size(14 * kSquare, 9 * kSquare));
  const double scale = kSquare / spec.square_length;
  const auto at = [&](cv::Point3f p, double dx, double dy) -> int {
    return print.at<uint8_t>(std::lround(p.y * scale - 0.5 + dy),
                             std::lround(p.x * scale - 0.5 + dx));
  };
  const std::vector<BoardMarker> markers = BoardMarkers(spec);
  EXPECT_EQ(markers.size(), 63u);
  EXPECT_EQ(BoardDictionary(spec)->markerSize, 5);
  for (const BoardMarker &marker : markers) {
    // Clockwise from the top left.
    constexpr std::array<std::array<int, 2>, 4> kIn = {
        {{1, 1}, {-1, 1}, {-1, -1}, {1, -1}}};
    for (int c = 0; c < 4; ++c) {
      EXPECT_EQ(at(marker.corners[c], 3 * kIn[c][0], 3 * kIn[c][1]), 0)
          << marker.id;
      EXPECT_EQ(at(marker.corners[c], -3 * kIn[c][0], -3 * kIn[c][1]), 255)
          << marker.id;
    }
  }
  for (const cv::Point3f &corner : ChessboardCorners(spec)) {
    EXPECT_EQ(at(corner, -3, -3), at(corner, 3, 3));
    EXPECT_EQ(at(corner, 3, -3), at(corner, -3, 3));
    EXPECT_NE(at(corner, 3, 3), at(corner, 3, -3));
  }
}

}  // namespace frc::vision::testing
