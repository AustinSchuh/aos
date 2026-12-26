#include "frc/vision/util/corner_matching.h"

#include <optional>
#include <vector>

#include "gtest/gtest.h"
#include "opencv2/imgproc.hpp"

#include "frc/vision/util/charuco_board.h"

extern "C" {
#include "third_party/apriltag/apriltag.h"
#include "third_party/apriltag/tag36h11.h"
}

namespace frc::vision::testing {
namespace {

constexpr int kSquare = 20;

// Returns a blurred, dim and noisy image of `print`, as a camera facing it
// would take.  `fine` pixels of `print` become kSquare pixels of the image, and
// its upper left corner is at `at`.
cv::Mat Show(const cv::Mat &print, int fine, cv::Point2d at, cv::Size size) {
  // Draw it at 4 times the resolution and average that down, since a sensor's
  // pixel averages the light over its area.
  constexpr int kOver = 4;
  const double scale = static_cast<double>(kSquare * kOver) / fine;
  const cv::Matx23d warp(scale, 0, at.x * kOver - 0.5 + scale * 0.5, 0, scale,
                         at.y * kOver - 0.5 + scale * 0.5);
  cv::Mat shown, image;
  cv::warpAffine(print, shown, warp, size * kOver, cv::INTER_LINEAR,
                 cv::BORDER_CONSTANT, cv::Scalar(255));
  cv::resize(shown, shown, size, 0, 0, cv::INTER_AREA);
  shown.convertTo(shown, CV_32F, 0.4, 40);
  cv::GaussianBlur(shown, shown, cv::Size(0, 0), 0.9);
  cv::Mat noise(size, CV_32F);
  cv::theRNG().state = 7;
  cv::randn(noise, 0, 2);
  shown += noise;
  shown.convertTo(image, CV_8U);
  return image;
}

// An image of a board facing the camera, with kSquare pixels to a square and
// the board's upper left corner at `at`.  Corner() returns where a corner
// really is.
struct Picture {
  Picture(const calibration::BoardSpecT &spec, cv::Point2d at, cv::Size size)
      : board(spec), at(at), across(spec.squares_x - 1) {
    constexpr int kFine = 56;
    image = Show(DrawBoard(board, kFine), kFine, at, size);
  }

  cv::Point2f Corner(int id) const {
    return cv::Point2d(at.x + (id % across + 1) * kSquare,
                       at.y + (id / across + 1) * kSquare);
  }

  calibration::BoardSpecT board;
  cv::Point2d at;
  int across;
  cv::Mat image;
};

const cv::Matx33d kSquareOn(kSquare, 0, 0, 0, kSquare, 0, 0, 0, 1);

// FitHomography recovers a known homography, and refuses points on a line.
TEST(CornerMatchingTest, FitsAHomography) {
  const cv::Matx33d truth(20, 3, 700, -4, 18, 500, 0.01, -0.006, 1);
  std::vector<cv::Point2f> from, to;
  for (int y = -2; y <= 2; ++y) {
    for (int x = -2; x <= 2; ++x) {
      const cv::Vec3d q = truth * cv::Vec3d(x, y, 1);
      from.emplace_back(x, y);
      to.emplace_back(q[0] / q[2], q[1] / q[2]);
    }
  }
  const std::optional<cv::Matx33d> H = FitHomography(from, to);
  ASSERT_TRUE(H.has_value());
  EXPECT_LT(cv::norm(*H * (1 / (*H)(2, 2)) - truth), 1e-2);
  EXPECT_FALSE(FitHomography({{0, 0}, {1, 0}, {2, 0}, {3, 0}, {4, 0}},
                             {{0, 0}, {9, 1}, {18, 2}, {27, 3}, {36, 4}})
                   .has_value());
  EXPECT_FALSE(FitHomography({{0, 0}, {1, 0}, {0, 1}}, {{0, 0}, {9, 0}, {0, 9}})
                   .has_value());
}

// Find() gets to the true corner from a guess up to 2 pixels away.
TEST(CornerMatchingTest, FindsACornerFromNearby) {
  const Picture picture(DefaultBoard(), {30.3, 40.6}, {340, 260});
  const CornerMatcher matcher(picture.board);
  for (int id = 0; id < 104; id += 5) {
    for (const cv::Point2f off :
         {cv::Point2f(0, 0), cv::Point2f(1.4, -1.4), cv::Point2f(-1, 1.7)}) {
      const std::optional<CornerMatcher::Match> match =
          matcher.Find(picture.image, id, picture.Corner(id) + off, kSquareOn);
      ASSERT_TRUE(match.has_value()) << id;
      EXPECT_LT(cv::norm(match->corner - picture.Corner(id)), 0.06) << id;
      EXPECT_GT(match->likeness, 0.95) << id;
    }
  }
}

// Find() still converges when the edges of the patch line up exactly with the
// image's pixels.
TEST(CornerMatchingTest, SettlesLinedUpWithThePixels) {
  for (const cv::Point2d at : {cv::Point2d(30, 40), cv::Point2d(29.5, 39.5)}) {
    const Picture picture(DefaultBoard(), at, {340, 260});
    const CornerMatcher matcher(picture.board);
    for (int id = 0; id < 104; ++id) {
      const std::optional<CornerMatcher::Match> match =
          matcher.Find(picture.image, id,
                       picture.Corner(id) + cv::Point2f(0.6, 0.4), kSquareOn);
      ASSERT_TRUE(match.has_value()) << id << " at " << at;
      EXPECT_LT(cv::norm(match->corner - picture.Corner(id)), 0.06)
          << id << " at " << at;
    }
  }
}

// Find() refuses a blank image, and the wrong corner.  Another board has
// checkerboard corners in the same places, so a few of those do match, but most
// are refused.
TEST(CornerMatchingTest, NotWhereItIsnt) {
  const Picture picture(DefaultBoard(), {30.3, 40.6}, {340, 260});
  calibration::BoardSpecT other_spec = DefaultBoard();
  other_spec.dictionary = calibration::ArucoDictionary::DICT_4X4_250;
  const Picture other(other_spec, {30.3, 40.6}, {340, 260});
  const CornerMatcher matcher(picture.board);
  int others = 0;
  for (int id = 0; id < 104; ++id) {
    EXPECT_FALSE(matcher
                     .Find(cv::Mat(260, 340, CV_8U, cv::Scalar(128)), id,
                           picture.Corner(id), kSquareOn)
                     .has_value());
    if (id % 13 < 12) {
      EXPECT_FALSE(
          matcher.Find(picture.image, id, picture.Corner(id + 1), kSquareOn)
              .has_value())
          << id;
    }
    const std::optional<CornerMatcher::Match> match =
        matcher.Find(other.image, id, other.Corner(id), kSquareOn);
    if (match.has_value()) {
      ++others;
      EXPECT_LT(cv::norm(match->corner - other.Corner(id)), 0.5) << id;
    }
  }
  EXPECT_LT(others, 26);
}

// Given a few corners in the middle, FindAll() finds all of the others which
// are at least a quarter of a square inside the image.
TEST(CornerMatchingTest, FindsTheRestUpToTheEdge) {
  // The board's first row and column of squares are almost entirely outside the
  // image, which puts its first corners 5 and 6 pixels from the edges.
  const Picture picture(DefaultBoard(), {5.3 - kSquare, 6.4 - kSquare},
                        {300, 200});
  const CornerMatcher matcher(picture.board);
  CharucoCapture middle;
  for (const int id : {43, 44, 45, 56, 57, 58, 69, 70, 71}) {
    middle.ids.push_back(id);
    middle.corners.push_back(picture.Corner(id) + cv::Point2f(0.5, -0.4));
  }
  const auto [ids, corners] = matcher.FindAll(picture.image, middle);
  EXPECT_EQ(ids.size(), 104u);
  for (size_t k = 0; k < ids.size(); ++k) {
    EXPECT_EQ(ids[k], static_cast<int>(k));
    EXPECT_LT(cv::norm(corners[k] - picture.Corner(ids[k])), 0.12) << ids[k];
  }
}

// CornerMatcher and the AprilTag detector measure pixels from the same place,
// the upper left corner of the first pixel.  If they didn't, a calibration made
// with one would be half a pixel off for the other.
TEST(CornerMatchingTest, MeasuresFromWhereAprilTagDoes) {
  constexpr int kFine = 56;
  apriltag_family_t *family = tag36h11_create();
  apriltag_detector_t *detector = apriltag_detector_create();
  apriltag_detector_add_family(detector, family);
  image_u8_t *cells = apriltag_to_image(family, 7);
  cv::Mat tag;
  cv::resize(
      cv::Mat(cells->height, cells->width, CV_8U, cells->buf, cells->stride),
      tag, cv::Size(), kFine, kFine, cv::INTER_NEAREST);
  for (const cv::Point2d at : {cv::Point2d(30, 40), cv::Point2d(30.3, 40.7)}) {
    cv::Mat image = Show(tag, kFine, at, {340, 280});
    image_u8_t view{.width = image.cols,
                    .height = image.rows,
                    .stride = static_cast<int>(image.step),
                    .buf = image.data};
    zarray_t *found = apriltag_detector_detect(detector, &view);
    ASSERT_EQ(zarray_size(found), 1);
    apriltag_detection_t *detection;
    zarray_get(found, 0, &detection);
    cv::Point2d middle(0, 0);
    for (const auto &p : detection->p) middle += cv::Point2d(p[0], p[1]) / 4;
    // The tag detector is accurate to about a tenth of a pixel.
    EXPECT_LT(cv::norm(middle - at - cv::Point2d(5, 5) * kSquare), 0.25);
    apriltag_detections_destroy(found);

    const Picture picture(DefaultBoard(), at, {340, 260});
    const CornerMatcher matcher(picture.board);
    cv::Point2d off(0, 0);
    for (int id = 0; id < 104; ++id) {
      const std::optional<CornerMatcher::Match> match =
          matcher.Find(picture.image, id, picture.Corner(id), kSquareOn);
      ASSERT_TRUE(match.has_value()) << id;
      off += cv::Point2d(match->corner - picture.Corner(id)) / 104;
    }
    // warpAffine doesn't draw the board any more accurately than this.
    EXPECT_LT(cv::norm(off), 0.05);
  }
  image_u8_destroy(cells);
  apriltag_detector_destroy(detector);
  tag36h11_destroy(family);
}

}  // namespace
}  // namespace frc::vision::testing
