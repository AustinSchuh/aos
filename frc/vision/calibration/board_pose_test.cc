#include "frc/vision/calibration/board_pose.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "gtest/gtest.h"
#include "opencv2/calib3d.hpp"

#include "frc/vision/calibration/simulated_views.h"

namespace frc::vision::testing {
namespace {

// The rotations should be the same as OpenCV's, and convert back.
TEST(BoardPoseTest, RotationsMatchOpenCv) {
  for (const cv::Vec3d &rvec :
       {cv::Vec3d(0, 0, 0), cv::Vec3d(1e-9, 0, 0), cv::Vec3d(0.3, -0.5, 1.2),
        cv::Vec3d(-2, 1, 0.5), cv::Vec3d(0, 0, 3.1)}) {
    cv::Matx33d expected;
    cv::Rodrigues(rvec, expected);
    const Eigen::Matrix3d R = RotationMatrix(rvec);
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        EXPECT_NEAR(R(i, j), expected(i, j), 1e-12) << rvec;
      }
    }
    EXPECT_LT(cv::norm(RotationVector(R) - rvec), 1e-8) << rvec;
  }
}

// When only some of the board's points are given, the distances are to those
// points, and not to the whole board.  The board is tilted, so the points in
// one half of it cover a smaller range of distances.
TEST(BoardPoseTest, DistancesOfThePointsSeen) {
  const calibration::BoardSpecT board = DefaultBoard();
  const auto [rvec, tvec] =
      PoseAt(Pinhole(1000), board, {728, 544}, 1.0, 0.5, 0.0);
  const std::vector<cv::Point3f> corners = ChessboardCorners(board);
  // The corners in the half of the board with the smallest y.
  std::vector<cv::Point3f> top;
  for (const cv::Point3f &c : corners) {
    if (c.y < board.squares_y * board.square_length / 2) top.push_back(c);
  }
  const double board_near = NearestDistance(board, rvec, tvec);
  const double board_far = FarthestDistance(board, rvec, tvec);
  const double near = NearestDistance(top, rvec, tvec);
  const double far = FarthestDistance(top, rvec, tvec);
  EXPECT_LT(board_near, board_far);
  // This may be the nearer half or the farther one.  Either way, its range is
  // smaller.
  EXPECT_GE(near, board_near);
  EXPECT_LE(far, board_far);
  EXPECT_TRUE(near > board_near + 0.05 || far < board_far - 0.05);
  EXPECT_TRUE(
      std::isinf(NearestDistance(std::vector<cv::Point3f>{}, rvec, tvec)));
}

// The tilt is positive when the right side or the bottom has to go farther
// away.
TEST(BoardPoseTest, TiltBetweenSaysWhichSideGoesBack) {
  const double k40 = 40 * std::numbers::pi / 180;
  const cv::Vec3d flat(0, 0, 0);
  // Rotating about -y, which points up, moves the end of the x axis toward +z,
  // which is farther away.
  EXPECT_NEAR(TiltBetween(flat, {0, -k40, 0})[0], 40, 1e-6);
  EXPECT_NEAR(TiltBetween(flat, {0, -k40, 0})[1], 0, 1e-6);
  EXPECT_NEAR(TiltBetween({0, -k40, 0}, flat)[0], -40, 1e-6);
  // Rotating about x moves the end of the y axis farther away.
  EXPECT_NEAR(TiltBetween(flat, {k40, 0, 0})[1], 40, 1e-6);
  // Turning the board in its own plane doesn't tilt it.
  EXPECT_NEAR(cv::norm(TiltBetween(flat, {0, 0, 3})), 0, 1e-6);
}

// The turn is clockwise as the camera sees it, no matter how the board is
// tilted.  A board that is turned half way around counts as the same.
TEST(BoardPoseTest, TurnBetweenIsInTheBoardsPlane) {
  const auto turned = [](double degrees, double tilt) {
    cv::Matx33d in_plane, tilted;
    cv::Rodrigues(cv::Vec3d(0, 0, degrees * std::numbers::pi / 180), in_plane);
    cv::Rodrigues(cv::Vec3d(0.3 * tilt, -tilt, 0), tilted);
    cv::Vec3d rvec;
    cv::Rodrigues(tilted * in_plane, rvec);
    return rvec;
  };
  // x points right and y points down, so rotating about z is clockwise.
  EXPECT_NEAR(TurnBetween(turned(25, 0), turned(0, 0)), 25, 1e-6);
  EXPECT_NEAR(TurnBetween(turned(0, 0), turned(25, 0)), -25, 1e-6);
  EXPECT_NEAR(TurnBetween(turned(35, 0.7), turned(10, 0.7)), 25, 1e-6);
  EXPECT_NEAR(TurnBetween(turned(10, 0.0), turned(10, 0.7)), 0, 1e-6);
  EXPECT_NEAR(TurnBetween(turned(190, 0.7), turned(5, 0.7)), 5, 1e-6);
  EXPECT_NEAR(TurnBetween(turned(-175, 0.7), turned(10, 0.7)), -5, 1e-6);
}

// The outline goes through the corners of the board, and its sides are curved
// by the lens.
TEST(BoardPoseTest, BoardLinesBendAsTheLensDoes) {
  const calibration::BoardSpecT board = DefaultBoard();
  const auto [rvec, tvec] =
      PoseAt(Acof10118(), board, {500, 900}, 0.9, 0.3, 0.2);
  const std::vector<std::vector<cv::Point2f>> lines =
      ProjectBoardLines(Acof10118(), board, rvec, tvec);
  ASSERT_EQ(lines.size(), 5u);
  ASSERT_EQ(lines[0].size(), 64u);
  const std::array<cv::Point3f, 4> outline = BoardOutline(board);
  const std::vector<cv::Point2f> corners = Acof10118().Project(
      std::vector<cv::Point3f>(outline.begin(), outline.end()), rvec, tvec);
  double most = 0;
  for (int side = 0; side < 4; ++side) {
    const cv::Point2f a = corners[side], b = corners[(side + 1) % 4];
    EXPECT_LT(cv::norm(lines[0][16 * side] - a), 0.01) << side;
    // How far the middle of each side is from the straight line between its
    // ends.
    const cv::Point2f along = (b - a) / cv::norm(b - a);
    most = std::max<double>(most,
                            std::abs(along.cross(lines[0][16 * side + 8] - a)));
  }
  EXPECT_GT(most, 5);
}

TEST(BoardPoseTest, OverlapOfOutlines) {
  const std::array<cv::Point2f, 4> a = {cv::Point2f(0, 0), cv::Point2f(10, 0),
                                        cv::Point2f(10, 10),
                                        cv::Point2f(0, 10)};
  const std::array<cv::Point2f, 4> b = {cv::Point2f(5, 0), cv::Point2f(15, 0),
                                        cv::Point2f(15, 10),
                                        cv::Point2f(5, 10)};
  const std::array<cv::Point2f, 4> far = {
      cv::Point2f(50, 50), cv::Point2f(60, 50), cv::Point2f(60, 60),
      cv::Point2f(50, 60)};
  EXPECT_NEAR(IntersectionOverUnion(a, a), 1.0, 1e-6);
  EXPECT_NEAR(IntersectionOverUnion(a, b), 50.0 / 150.0, 1e-6);
  EXPECT_NEAR(IntersectionOverUnion(a, far), 0.0, 1e-6);
}

}  // namespace
}  // namespace frc::vision::testing
