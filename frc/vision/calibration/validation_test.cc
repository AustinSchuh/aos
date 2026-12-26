#include "frc/vision/calibration/validation.h"

#include <cmath>

#include "gtest/gtest.h"
#include "opencv2/calib3d.hpp"

#include "frc/vision/util/charuco_board.h"

namespace frc::vision::testing {
namespace {

constexpr int kWidth = 1600, kHeight = 1304;

Lens TrueLens() {
  return {(cv::Mat_<double>(3, 3) << 1000, 0, 800, 0, 1000, 650, 0, 0, 1),
          (cv::Mat_<double>(1, 5) << -0.25, 0.08, 0, 0, -0.01)};
}

// The true camera without its distortion.  This is wrong near the edges of the
// image.
Lens NoDistortion() {
  return {TrueLens().camera_matrix, cv::Mat::zeros(1, 5, CV_64F)};
}

// Returns the board's corners as the true camera sees them.  The center of the
// board is at (x, y, z), in meters.  It faces the camera, and is then turned
// about its vertical axis by `yaw` radians.
CharucoCapture View(const calibration::BoardSpecT &board, double x, double y,
                    double z, double yaw = 0.0) {
  const cv::Vec3d rvec(0, yaw, 0);
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  const cv::Size squares(board.squares_x, board.squares_y);
  const cv::Vec3d center(squares.width * board.square_length / 2,
                         squares.height * board.square_length / 2, 0);
  const cv::Mat t = cv::Mat(cv::Vec3d(x, y, z)) - R * cv::Mat(center);
  std::vector<cv::Point2f> projected;
  const Lens lens = TrueLens();
  cv::projectPoints(ChessboardCorners(board), rvec, cv::Vec3d(t),
                    lens.camera_matrix, lens.dist_coeffs, projected);
  CharucoCapture capture;
  for (size_t i = 0; i < projected.size(); ++i) {
    if (projected[i].x >= 0 && projected[i].x < kWidth && projected[i].y >= 0 &&
        projected[i].y < kHeight) {
      capture.ids.push_back(i);
      capture.corners.push_back(projected[i]);
    }
  }
  return capture;
}

double Rms(const std::vector<cv::Point2f> &residuals) {
  double sum = 0;
  for (const cv::Point2f &r : residuals) {
    sum += r.dot(r);
  }
  return std::sqrt(sum / residuals.size());
}

TEST(ValidationTest, StraightnessSeesDistortion) {
  const calibration::BoardSpecT board = DefaultBoard();
  // Put the board in a corner of the image, where the distortion is strongest.
  const CharucoCapture capture = View(board, -0.45, -0.35, 1.2, 0.3);
  ASSERT_GT(capture.ids.size(), 20u);
  const auto right = StraightnessResiduals(board, capture, TrueLens());
  ASSERT_TRUE(right.has_value());
  EXPECT_LT(Rms(*right), 1e-3);
  const auto wrong = StraightnessResiduals(board, capture, NoDistortion());
  ASSERT_TRUE(wrong.has_value());
  EXPECT_GT(Rms(*wrong), 1.0);
}

TEST(ValidationTest, RigiditySeesWhatMovesSmallTargets) {
  const calibration::BoardSpecT board = DefaultBoard();
  const CharucoCapture capture = View(board, 0.35, 0.25, 1.4, -0.4);
  for (bool across : {true, false}) {
    const auto right = BoardRigidity(board, capture, TrueLens(), across);
    ASSERT_TRUE(right.has_value());
    EXPECT_LT(right->translation_m, 1e-4);
    EXPECT_LT(right->rotation_rad, 1e-4);
    const auto wrong = BoardRigidity(board, capture, NoDistortion(), across);
    ASSERT_TRUE(wrong.has_value());
    EXPECT_GT(wrong->translation_m + wrong->rotation_rad, 1e-3);
  }
}

// Returns a tag as the true camera sees it at (x, y, z), in meters.  The
// corners are in OpenCV's order.
Tag ProjectTag(int id, double x, double y, double z, double size) {
  const float half = size / 2;
  const std::vector<cv::Point3f> object = {
      {-half, half, 0}, {half, half, 0}, {half, -half, 0}, {-half, -half, 0}};
  // Make the tag face the camera.  Its y axis points up, and the image's points
  // down.  Then turn it a little, because the pose of a square is ambiguous
  // when it's exactly face on.
  cv::Mat R, flip, turn;
  cv::Rodrigues(cv::Vec3d(M_PI, 0, 0), flip);
  cv::Rodrigues(cv::Vec3d(0.15, 0.25, 0), turn);
  R = turn * flip;
  cv::Vec3d rvec;
  cv::Rodrigues(R, rvec);
  Tag tag{id, {}};
  const Lens lens = TrueLens();
  cv::projectPoints(object, rvec, cv::Vec3d(x, y, z), lens.camera_matrix,
                    lens.dist_coeffs, tag.corners);
  return tag;
}

// Tags' corners are measured from the upper left corner of the first pixel,
// like a calibration is.
TEST(ValidationTest, DetectsTagsFromThePixelsCorner) {
  constexpr int kSide = 200;
  const cv::Point kAt(100, 80);
  cv::Mat tag;
#if CV_VERSION_MINOR >= 9
  cv::aruco::generateImageMarker(
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11), 7,
      kSide, tag, 1);
#else
  cv::aruco::drawMarker(
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11), 7,
      kSide, tag, 1);
#endif
  cv::Mat image(400, 500, CV_8U, cv::Scalar(255));
  tag.copyTo(image(cv::Rect(kAt, tag.size())));
  const std::vector<Tag> tags = DetectAprilTags(image);
  ASSERT_EQ(tags.size(), 1u);
  EXPECT_EQ(tags[0].id, 7);
  cv::Point2f middle(0, 0);
  for (const cv::Point2f &corner : tags[0].corners) middle += corner / 4;
  EXPECT_NEAR(middle.x, kAt.x + kSide / 2, 0.1);
  EXPECT_NEAR(middle.y, kAt.y + kSide / 2, 0.1);
}

TEST(ValidationTest, TagPairsKeepTheirDistance) {
  constexpr double kSize = 0.1651;
  TagPairTracker right(cv::Size(kWidth, kHeight), 8);
  TagPairTracker wrong(cv::Size(kWidth, kHeight), 8);
  // Move a rig with two tags 0.5 m apart around the image, out to its edges.
  for (double x : {-0.7, 0.0, 0.7}) {
    for (double y : {-0.55, 0.0, 0.55}) {
      const Tag a = ProjectTag(3, x - 0.25, y, 2.0, kSize);
      const Tag b = ProjectTag(7, x + 0.25, y, 2.0, kSize);
      const auto measured = TagPair(a, b, kSize, TrueLens());
      ASSERT_TRUE(measured.has_value());
      right.Add({3, 7}, *measured);
      // With the wrong lens, a tag may not fit well enough to measure.
      if (const auto off = TagPair(a, b, kSize, NoDistortion())) {
        wrong.Add({3, 7}, *off);
      }
    }
  }
  ASSERT_EQ(right.pair(), std::make_pair(3, 7));
  EXPECT_NEAR(right.MedianDistance(), 0.5, 1e-3);
  EXPECT_LT(right.DistanceGrid().Worst(), 1e-4);
  EXPECT_GT(wrong.DistanceGrid().Worst(), 2e-3);
}

TEST(ValidationTest, GridAveragesWhereThingsLand) {
  ValidationGrid grid(cv::Size(100, 50), 4);
  EXPECT_EQ(grid.rows(), 2);
  grid.Add(1.0, {10, 10});
  grid.Add(3.0, {20, 10});
  grid.Add(10.0, {90, 40});
  EXPECT_EQ(grid.count(), 3);
  EXPECT_EQ(grid.Median(), 3.0);
  EXPECT_EQ(grid.Worst(), 10.0);
  const std::vector<float> means = grid.Means();
  ASSERT_EQ(means.size(), 8u);
  EXPECT_EQ(means[0], 2.0f);
  EXPECT_EQ(means[7], 10.0f);
  EXPECT_LT(means[1], 0.0f);
}

}  // namespace
}  // namespace frc::vision::testing
