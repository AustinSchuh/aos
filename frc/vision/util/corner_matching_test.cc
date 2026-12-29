#include "frc/vision/util/corner_matching.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <optional>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"

#include "frc/vision/util/charuco_board.h"
#include "frc/vision/util/vision_util_lib.h"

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

const cv::Size kWideSize(1920, 1200);

// A wide lens.  With `off` = 1, it's wrong by about as much as a solve from a
// few captures is.
CameraLens WideLens(double off = 0) {
  return CameraLens{
      .camera_matrix = (cv::Mat_<double>(3, 3) << 1110 + 2 * off, 0, 966 + off,
                        0, 1110 + 2 * off, 570, 0, 0, 1),
      .dist_coeffs = (cv::Mat_<double>(4, 1) << -0.1223 + 0.002 * off, 0.0371,
                      -0.0203, 0.0043),
      .distortion_model = calibration::DistortionModel::KANNALA_BRANDT};
}

// Returns an image of the board at (rvec, tvec), as a camera with WideLens()
// would see it.  It's rendered at 4 times the size and averaged down, and then
// blur and noise are added.
cv::Mat ShowThroughWideLens(const calibration::BoardSpecT &board,
                            const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  // For each pixel, undistort it to get its ray, find where the ray hits the
  // board, and look that place up in a drawing of the board.
  constexpr int kFine = 56, kOver = 4;
  const cv::Mat print = DrawBoard(board, kFine);
  const CameraLens lens = WideLens();
  const cv::Rect around =
      cv::boundingRect(lens.Project(ChessboardCorners(board), rvec, tvec));
  const cv::Rect region = cv::Rect(around.x - 60, around.y - 60,
                                   around.width + 120, around.height + 120) &
                          cv::Rect(cv::Point(0, 0), kWideSize);
  cv::Matx33d R;
  cv::Rodrigues(rvec, R);
  const cv::Vec3d origin = R.t() * tvec;
  cv::Mat map(region.size() * kOver, CV_32FC2);
  for (int y = 0; y < map.rows; ++y) {
    std::vector<cv::Point2f> pixels;
    for (int x = 0; x < map.cols; ++x) {
      pixels.emplace_back(region.x + (x + 0.5f) / kOver,
                          region.y + (y + 0.5f) / kOver);
    }
    const std::vector<cv::Point2f> rays = lens.Undistort(pixels);
    for (int x = 0; x < map.cols; ++x) {
      const cv::Vec3d ray = R.t() * cv::Vec3d((rays[x].x - 966) / 1110,
                                              (rays[x].y - 570) / 1110, 1);
      const double along = origin[2] / ray[2];
      const double scale = kFine / board.square_length;
      map.at<cv::Vec2f>(y, x) = {
          static_cast<float>((along * ray[0] - origin[0]) * scale - 0.5),
          static_cast<float>((along * ray[1] - origin[1]) * scale - 0.5)};
    }
  }
  cv::Mat big, small, image(kWideSize, CV_32F, cv::Scalar(200));
  cv::remap(print, big, map, cv::noArray(), cv::INTER_LINEAR,
            cv::BORDER_CONSTANT, cv::Scalar(255));
  cv::resize(big, small, region.size(), 0, 0, cv::INTER_AREA);
  small.convertTo(image(region), CV_32F, 160.0 / 255, 40);
  cv::GaussianBlur(image, image, cv::Size(0, 0), 0.75);
  cv::Mat noise(kWideSize, CV_32F);
  cv::randn(noise, 0, 2.5);
  image += noise;
  image.convertTo(image, CV_8U);
  return image;
}

CameraLens MakeLens(calibration::DistortionModel model, double f, double cx,
                    double cy, const std::vector<double> &dist_coeffs) {
  return CameraLens{
      .camera_matrix = (cv::Mat_<double>(3, 3) << f, 0, cx, 0, f, cy, 0, 0, 1),
      .dist_coeffs = cv::Mat(dist_coeffs, /*copyData=*/true),
      .distortion_model = model};
}

// Checks the map of undistorted pixels at every pixel of an image.
//
// Distorting a pixel's place in the map should give the pixel back.  This uses
// OpenCV's distortion, which is a formula.  Undoing the distortion takes
// iteration, so the map can be wrong where this isn't.
void CheckEveryPixel(const CameraLens &lens, cv::Size size) {
  SCOPED_TRACE(::testing::Message() << lens.dist_coeffs.t());
  const UndistortedPixels pixels(lens, size);
  ASSERT_EQ(pixels.image_size(), size);
  const cv::Matx33d K(lens.camera_matrix);
  // The biggest errors, in pixels of the image.  Slope isn't as accurate at the
  // edges, where it uses the slope one pixel in.
  double worst = 0, worst_slope = 0, worst_edge_slope = 0;
  // Pixels where an error isn't a number, which std::max would miss.
  int not_numbers = 0;
  int unlike_the_map = 0;
  for (int y = 0; y < size.height; ++y) {
    // For each pixel, distort its place in the map, and then the places one
    // step along the slope from there: right, left, down and up.
    std::vector<cv::Point3f> rays;
    for (int x = 0; x < size.width; ++x) {
      const Eigen::Vector2d at = pixels.At({x, y});
      const Eigen::Matrix2d slope = pixels.Slope({x, y});
      // Undistorting the pixel's middle on its own should match the map.
      if (!((pixels.Undistort({x + 0.5, y + 0.5}) - at).norm() < 1e-3)) {
        ++unlike_the_map;
      }
      for (const Eigen::Vector2d &p : {at, Eigen::Vector2d(at + slope.col(0)),
                                       Eigen::Vector2d(at - slope.col(0)),
                                       Eigen::Vector2d(at + slope.col(1)),
                                       Eigen::Vector2d(at - slope.col(1))}) {
        rays.emplace_back((p.x() - K(0, 2)) / K(0, 0),
                          (p.y() - K(1, 2)) / K(1, 1), 1);
      }
    }
    const std::vector<cv::Point2f> there =
        lens.Project(rays, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0));
    for (int x = 0; x < size.width; ++x) {
      const cv::Point2f *p = &there[5 * x];
      const double off = cv::norm(p[0] - cv::Point2f(x + 0.5f, y + 0.5f));
      // Each step along the slope should move by one pixel.
      const double slope_off =
          std::max(cv::norm((p[1] - p[2]) / 2 - cv::Point2f(1, 0)),
                   cv::norm((p[3] - p[4]) / 2 - cv::Point2f(0, 1)));
      if (!std::isfinite(off + slope_off)) ++not_numbers;
      worst = std::max(worst, off);
      const bool edge =
          x == 0 || y == 0 || x + 1 == size.width || y + 1 == size.height;
      double &worst_here = edge ? worst_edge_slope : worst_slope;
      worst_here = std::max(worst_here, slope_off);
    }
  }
  EXPECT_EQ(not_numbers, 0);
  EXPECT_EQ(unlike_the_map, 0);
  EXPECT_LT(worst, 1e-3);
  EXPECT_LT(worst_slope, 1e-3);
  EXPECT_LT(worst_edge_slope, 0.02);
}

TEST(UndistortedPixelsTest, EveryPixelIsRight) {
  using calibration::DistortionModel;
  CheckEveryPixel(WideLens(), kWideSize);
  // The corners are 78 degrees off of the axis.
  CheckEveryPixel(MakeLens(DistortionModel::KANNALA_BRANDT, 700, 960, 600,
                           {0.09, 0.01, -0.004, 0.0005}),
                  kWideSize);
  CheckEveryPixel(MakeLens(DistortionModel::OPENCV, 1400, 950, 610,
                           {-0.17, 0.05, 0.0003, -0.0002, -0.008}),
                  kWideSize);
  // These are from real cameras.  cv::undistortPoints is off by several pixels
  // near the edges for the last two.
  const cv::Size size(1600, 1304);
  CheckEveryPixel(MakeLens(DistortionModel::OPENCV_RATIONAL, 1975.3914,
                           845.55774, 714.27136,
                           {4.9640107, 28.203037, 0.0017149766, 0.0028228099,
                            -7.03876, 4.8832226, 27.268967, -6.7799025}),
                  size);
  CheckEveryPixel(
      MakeLens(DistortionModel::OPENCV_RATIONAL, 957.05194, 777.78656, 635.345,
               {-0.4875787, -1.4030111, 0.00050264795, 0.00035454056, 1.2730694,
                -0.6688318, -1.0017642, 1.0162728}),
      size);
  CheckEveryPixel(
      MakeLens(DistortionModel::OPENCV_RATIONAL, 1022.2208, 771.2888, 673.2005,
               {1.3086939, -6.2919665, 0.0008388586, -0.0021705164, 4.1051095,
                1.056216, -5.7163051, 3.7731104}),
      size);
}

// Returns where `lens` puts the undistorted pixel `at` in the image.  This is
// OpenCV's distortion, which has a formula, so it's as accurate as a float.
Eigen::Vector2d Distort(const CameraLens &lens, const Eigen::Vector2d &at) {
  const cv::Matx33d K(lens.camera_matrix);
  const cv::Point2f p =
      lens.Project({cv::Point3f((at.x() - K(0, 2)) / K(0, 0),
                                (at.y() - K(1, 2)) / K(1, 1), 1)},
                   cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0))[0];
  return {p.x, p.y};
}

// The optical axis isn't distorted, even though its radius is 0.
TEST(UndistortedPixelsTest, OpticalAxis) {
  const Eigen::Vector2d axis(966.5, 570.5);
  const UndistortedPixels pixels(
      MakeLens(calibration::DistortionModel::KANNALA_BRANDT, 1110, axis.x(),
               axis.y(), {-0.1223, 0.0371, -0.0203, 0.0043}),
      kWideSize);
  EXPECT_EQ(pixels.At({966, 570}), axis);
  EXPECT_EQ(pixels.Undistort(axis), axis);
  EXPECT_LT((pixels.Slope({966, 570}) - Eigen::Matrix2d::Identity()).norm(),
            1e-3);
}

// Where a lens folds over, pixels past the fold see nothing.  The rest use the
// ray nearer to the axis.  The last 2 pixels before the fold may be either.
TEST(UndistortedPixelsTest, FoldsAreNan) {
  // These fold inside the image.  The second one's distorted radius grows again
  // farther out.  So some pixels have a second ray, which is the wrong one.
  for (const auto &[lens, fold] :
       {std::pair(MakeLens(calibration::DistortionModel::KANNALA_BRANDT, 1110,
                           966, 570, {-0.25, -0.05, 0, 0}),
                  1.0),
        std::pair(MakeLens(calibration::DistortionModel::KANNALA_BRANDT, 1110,
                           966, 570, {-0.6, 0.15, 0, 0}),
                  std::sqrt((1.8 - std::sqrt(1.8 * 1.8 - 3)) / 1.5)),
        std::pair(MakeLens(calibration::DistortionModel::OPENCV, 1110, 966, 570,
                           {-0.35, 0, 0, 0, 0}),
                  std::atan(std::sqrt(1 / 1.05)))}) {
    SCOPED_TRACE(::testing::Message() << lens.dist_coeffs.t());
    // The radius of the fold in the image and undistorted, in pixels.
    const double undistorted_radius = 1110 * std::tan(fold);
    const Eigen::Vector2d axis(966, 570);
    const double radius =
        (Distort(lens, axis + Eigen::Vector2d(undistorted_radius, 0)) - axis)
            .norm();
    const UndistortedPixels pixels(lens, kWideSize);
    int seen = 0, unseen = 0;
    for (int y = 0; y < kWideSize.height; ++y) {
      for (int x = 0; x < kWideSize.width; ++x) {
        const cv::Point pixel(x, y);
        const Eigen::Vector2d middle(x + 0.5, y + 0.5);
        const Eigen::Vector2d at = pixels.At(pixel);
        const double r = (middle - axis).norm();
        if (r > radius) {
          EXPECT_TRUE(at.array().isNaN().all()) << pixel;
          ++unseen;
        } else if (r < radius - 2) {
          EXPECT_LT((Distort(lens, at) - middle).norm(), 1e-3) << pixel;
          EXPECT_LT((at - axis).norm(), undistorted_radius) << pixel;
          ++seen;
        }
      }
    }
    EXPECT_GT(seen, 1000);
    EXPECT_GT(unseen, 1000);
  }
}

// FindAll ignores the lens's distortion, so it puts the corners near the edges
// of the image a little too close to the middle.  Refine doesn't, even if the
// lens is only roughly known, and its corners are more accurate.
TEST(CornerMatchingTest, RefineTakesOutTheLensesPull) {
  const calibration::BoardSpecT board = DefaultBoard();
  const std::vector<cv::Point3f> all = ChessboardCorners(board);
  const CornerMatcher matcher(board);
  const UndistortedPixels pixels(WideLens(1), kWideSize);
  cv::setRNGSeed(3);
  // outward / count is how much farther the corners are from the middle of the
  // image than they should be, on average.  rms() is how far off they are.
  // Both are in pixels.
  struct Score {
    double outward = 0, squares = 0;
    int count = 0;
    double rms() const { return std::sqrt(squares / count); }
  } before, after;
  for (const auto &[rvec, middle] :
       {std::pair(cv::Vec3d(0.4, -0.4, 0.1), cv::Vec3d(-0.95, -0.45, 1.0)),
        std::pair(cv::Vec3d(-0.4, 0.3, -0.2), cv::Vec3d(0.9, 0.45, 1.05)),
        std::pair(cv::Vec3d(0.2, 0.5, 0.3), cv::Vec3d(0.85, -0.4, 0.95)),
        std::pair(cv::Vec3d(-0.3, -0.5, 0.0), cv::Vec3d(-0.9, 0.4, 1.1))}) {
    cv::Matx33d R;
    cv::Rodrigues(rvec, R);
    const cv::Vec3d tvec = middle - R * cv::Vec3d(0.28, 0.18, 0);
    const cv::Mat image = ShowThroughWideLens(board, rvec, tvec);
    const std::vector<cv::Point2f> truth = WideLens().Project(all, rvec, tvec);
    CharucoCapture start{.ids = std::vector<int>(all.size()), .corners = truth};
    std::iota(start.ids.begin(), start.ids.end(), 0);
    const CharucoCapture found = matcher.FindAll(image, start);
    ASSERT_GT(found.ids.size(), 70u);
    const CharucoCapture refined = matcher.Refine(image, found, pixels);
    ASSERT_EQ(refined.ids, found.ids);
    for (size_t i = 0; i < found.ids.size(); ++i) {
      const cv::Point2d there = truth[found.ids[i]];
      cv::Point2d out = there - cv::Point2d(966, 570);
      out *= 1 / cv::norm(out);
      for (const auto &[at, score] : {std::pair(found.corners[i], &before),
                                      std::pair(refined.corners[i], &after)}) {
        const cv::Point2d off = cv::Point2d(at) - there;
        score->outward += off.dot(out);
        score->squares += off.dot(off);
        ++score->count;
      }
    }
  }
  EXPECT_LT(before.outward / before.count, -0.012);
  EXPECT_LT(std::abs(after.outward / after.count), 0.003);
  EXPECT_LT(after.rms(), 0.007);
  EXPECT_LT(after.rms(), 0.25 * before.rms());
}

// Corners that are covered up are dropped, and the rest are kept.
TEST(CornerMatchingTest, RefineDropsCoveredCorners) {
  const calibration::BoardSpecT board = DefaultBoard();
  const cv::Vec3d rvec(0.2, -0.1, 0.1), tvec(-0.3, -0.2, 1.0);
  cv::Mat image = ShowThroughWideLens(board, rvec, tvec);
  const std::vector<cv::Point2f> truth =
      WideLens().Project(ChessboardCorners(board), rvec, tvec);
  CharucoCapture capture{.ids = std::vector<int>(truth.size()),
                         .corners = truth};
  std::iota(capture.ids.begin(), capture.ids.end(), 0);
  // Cover everything within 100 pixels of this corner.
  const cv::Point2f middle = truth[45];
  cv::circle(image, middle, 100, cv::Scalar(128), cv::FILLED);
  const CharucoCapture refined = CornerMatcher(board).Refine(
      image, capture, UndistortedPixels(WideLens(), kWideSize));
  ASSERT_EQ(refined.ids.size(), refined.corners.size());
  // Corners near the edge of the circle are partly covered, and may be either.
  std::vector<int> kept;
  for (size_t i = 0; i < refined.ids.size(); ++i) {
    const int id = refined.ids[i];
    EXPECT_GT(cv::norm(truth[id] - middle), 90) << id;
    if (cv::norm(truth[id] - middle) < 160) continue;
    EXPECT_LT(cv::norm(refined.corners[i] - truth[id]), 0.05) << id;
    kept.push_back(id);
  }
  std::vector<int> uncovered;
  for (const int id : capture.ids) {
    if (cv::norm(truth[id] - middle) >= 160) uncovered.push_back(id);
  }
  EXPECT_GT(uncovered.size(), 20u);
  EXPECT_EQ(kept, uncovered);
}

// Every corner is dropped if there isn't a board there.
TEST(CornerMatchingTest, RefineDropsEverythingWithoutABoard) {
  CharucoCapture capture;
  for (const int id : {40, 41, 42, 53, 54, 55, 66, 67, 68}) {
    capture.ids.push_back(id);
    capture.corners.emplace_back(900 + 30 * (id % 13), 600 + 30 * (id / 13));
  }
  // The second lens folds close to the middle of the image, and has no ray for
  // these corners.
  for (const CameraLens &lens :
       {WideLens(), MakeLens(calibration::DistortionModel::KANNALA_BRANDT, 1110,
                             400, 300, {-2, 0, 0, 0})}) {
    const CharucoCapture refined =
        CornerMatcher(DefaultBoard())
            .Refine(cv::Mat(kWideSize, CV_8U, cv::Scalar(128)), capture,
                    UndistortedPixels(lens, kWideSize));
    EXPECT_TRUE(refined.ids.empty());
    EXPECT_TRUE(refined.corners.empty());
  }
}

}  // namespace
}  // namespace frc::vision::testing
