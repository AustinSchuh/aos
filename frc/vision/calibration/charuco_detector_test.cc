#include "frc/vision/calibration/charuco_detector.h"

#include <cmath>

#include "absl/log/absl_log.h"
#include "gtest/gtest.h"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"

#include "frc/vision/calibration/charuco_rendering.h"
#include "frc/vision/util/charuco_board.h"

namespace frc::vision::testing {
namespace {

constexpr int kWidth = 1600, kHeight = 1304;

const cv::Mat &CameraMatrix() {
  static const cv::Mat kMatrix =
      (cv::Mat_<double>(3, 3) << 1000, 0, 805, 0, 1000, 650, 0, 0, 1);
  return kMatrix;
}

Rendered Render(const calibration::BoardSpecT &board, const cv::Vec3d &rvec,
                const cv::Vec3d &tvec, int supersample) {
  return RenderBoard(board, CameraMatrix(), cv::Size(kWidth, kHeight), rvec,
                     tvec, supersample);
}

// Detects the board in `rendered`.  Returns the mean offset of the corners from
// where they really are, and their RMS distance from there, in pixels.
std::pair<cv::Point2f, double> DetectionError(
    const calibration::BoardSpecT &board, const Rendered &rendered) {
  const CharucoDetection detection = DetectCharuco(
      board, rendered.image,
      CameraLens{.camera_matrix = CameraMatrix(),
                 .dist_coeffs = cv::Mat::zeros(5, 1, CV_64F),
                 .distortion_model = calibration::DistortionModel::OPENCV});
  EXPECT_GT(detection.capture.ids.size(), 30u);
  double sum = 0;
  cv::Point2f mean(0, 0);
  for (size_t i = 0; i < detection.capture.ids.size(); ++i) {
    const cv::Point2f d =
        detection.capture.corners[i] - rendered.truth[detection.capture.ids[i]];
    sum += d.dot(d);
    mean += d;
  }
  const float count = std::max<size_t>(1, detection.capture.ids.size());
  return {mean / count, std::sqrt(sum / count)};
}

// Corners are found to about a hundredth of a pixel, without any bias.
// cornerSubPix alone only finds them to 0.05-0.15 px.  The board is rendered at
// 4 times the size and averaged down, like a sensor averages the light over
// each pixel.
TEST(CharucoDetectorTest, FindsCornersToAFewHundredthsOfAPixel) {
  const calibration::BoardSpecT board = DefaultBoard();
  const cv::Vec3d rvec(0.3, -0.25, 0.1);
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  cv::setRNGSeed(971);
  struct Case {
    double distance, blur, noise, max_rms;
  };
  for (const Case &c : {Case{1.1, 0.0, 0.0, 0.015}, Case{1.1, 0.8, 2.0, 0.01},
                        Case{1.1, 1.2, 4.0, 0.02}, Case{1.8, 0.0, 0.0, 0.02},
                        Case{1.8, 0.8, 2.0, 0.01}}) {
    const cv::Mat t = cv::Mat(cv::Vec3d(0.05, -0.03, c.distance)) -
                      R * cv::Mat(cv::Vec3d(0.28, 0.18, 0.0));
    const auto [mean, rms] = DetectionError(
        board, Degrade(Render(board, rvec, cv::Vec3d(t), 4), c.blur, c.noise));
    ABSL_LOG(INFO) << c.distance << " m away, blur " << c.blur << ", noise "
                   << c.noise << ": corners off by " << mean << " on average, "
                   << rms << " px RMS";
    EXPECT_LT(cv::norm(mean), 0.003);
    EXPECT_LT(rms, c.max_rms);
  }
  // Without the averaging, the edges alias.  That adds error, but no bias.
  const cv::Mat t = cv::Mat(cv::Vec3d(0.05, -0.03, 1.1)) -
                    R * cv::Mat(cv::Vec3d(0.28, 0.18, 0.0));
  const auto [mean, rms] =
      DetectionError(board, Render(board, rvec, cv::Vec3d(t), 1));
  EXPECT_LT(cv::norm(mean), 0.05);
  EXPECT_LT(rms, 0.2);
}

// Uses a small, dim, tilted board, like one held in the corner of an image.
// The markers only give rough guesses for some of its corners.  Each corner has
// to end up on a real corner or be left out, and not stay at its guess.
TEST(CharucoDetectorTest, NoCornerIsLeftWhereItWasGuessed) {
  const calibration::BoardSpecT board = DefaultBoard();
  cv::setRNGSeed(3);
  size_t found = 0, poses = 0;
  double worst = 0;
  for (const cv::Vec3d &rvec :
       {cv::Vec3d(0.7, 0.3, 0.1), cv::Vec3d(-0.7, 0.4, -0.1),
        cv::Vec3d(0.3, 0.8, 0.2), cv::Vec3d(0.4, -0.8, 0.0)}) {
    for (const double distance : {1.0, 1.3}) {
      cv::Mat R;
      cv::Rodrigues(rvec, R);
      const cv::Mat t = cv::Mat(cv::Vec3d(0.3, 0.2, distance)) -
                        R * cv::Mat(cv::Vec3d(0.28, 0.18, 0.0));
      Rendered rendered =
          Degrade(Render(board, rvec, cv::Vec3d(t), 4), 1.0, 0.0);
      // Reduce the contrast to a quarter, and then add noise.
      rendered.image.convertTo(rendered.image, CV_8U, 0.25, 35);
      cv::Mat noise(rendered.image.size(), CV_16S), sum;
      cv::randn(noise, 0, 3);
      rendered.image.convertTo(sum, CV_16S);
      sum += noise;
      sum.convertTo(rendered.image, CV_8U);
      const CharucoDetection detection = DetectCharuco(
          board, rendered.image,
          CameraLens{.camera_matrix = CameraMatrix(),
                     .dist_coeffs = cv::Mat::zeros(5, 1, CV_64F),
                     .distortion_model = calibration::DistortionModel::OPENCV});
      ++poses;
      found += detection.capture.ids.size();
      for (size_t k = 0; k < detection.capture.ids.size(); ++k) {
        worst = std::max<double>(
            worst, cv::norm(detection.capture.corners[k] -
                            rendered.truth[detection.capture.ids[k]]));
      }
    }
  }
  ABSL_LOG(INFO) << found << " corners in " << poses << " poses, " << worst
                 << " px off at worst";
  EXPECT_GT(found, 70 * poses);
  // DropOutOfLine allows corners to be a pixel from where their neighbors say
  // they should be.
  EXPECT_LT(worst, 1.25);
}

// No corner is dim when the board is lit evenly.  With a shadow over half of
// the board, all of the corners are still found and none are dim.  When that
// half is nearly black, its corners are dim.
TEST(CharucoDetectorTest, SaysWhichCornersAreDim) {
  const calibration::BoardSpecT board = DefaultBoard();
  const cv::Vec3d rvec(0.2, 0.15, 0.0);
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  const cv::Mat t =
      cv::Mat(cv::Vec3d(0, 0, 0.9)) - R * cv::Mat(cv::Vec3d(0.28, 0.18, 0.0));
  cv::setRNGSeed(2);
  const Rendered rendered =
      Degrade(Render(board, rvec, cv::Vec3d(t), 4), 0.8, 1.0);
  const auto detect = [&](const cv::Mat &image) {
    return DetectCharuco(
        board, image,
        CameraLens{.camera_matrix = CameraMatrix(),
                   .dist_coeffs = cv::Mat::zeros(5, 1, CV_64F),
                   .distortion_model = calibration::DistortionModel::OPENCV});
  };
  // Returns the image with everything to the right of `x` scaled to `right`
  // times as bright.
  const auto shade = [&](int x, double right) {
    cv::Mat image = rendered.image.clone();
    cv::Mat shaded = image(cv::Rect(x, 0, image.cols - x, image.rows));
    shaded.convertTo(shaded, CV_8U, right);
    return image;
  };
  EXPECT_EQ(detect(rendered.image).dim.size(), 0u);
  EXPECT_EQ(detect(rendered.image).capture.ids.size(), 104u);

  // Put the edge of the shadow through the middle column of corners.
  const int x = std::lround(rendered.truth[4 * 13 + 6].x);
  const CharucoDetection shadow = detect(shade(x, 0.6));
  EXPECT_EQ(shadow.dim.size(), 0u);
  EXPECT_EQ(shadow.capture.ids.size(), 104u);
  for (size_t k = 0; k < shadow.capture.ids.size(); ++k) {
    // This includes the corners on the edge of the shadow.
    EXPECT_LT(cv::norm(shadow.capture.corners[k] -
                       rendered.truth[shadow.capture.ids[k]]),
              0.25);
  }

  const CharucoDetection dark = detect(shade(x, 0.08));
  EXPECT_GT(dark.dim.size(), 10u);
  for (const cv::Point2f &p : dark.dim) EXPECT_GT(p.x, x - 30);
}

// A frame that OpenCV throws on is treated like one without a board, instead of
// ending the program.  Here, it throws because the image is the wrong type.
TEST(CharucoDetectorTest, SkipsAFrameOpenCvThrowsOn) {
  const CharucoDetection detection = DetectCharuco(
      DefaultBoard(), cv::Mat::zeros(kHeight, kWidth, CV_32FC1),
      CameraLens{.camera_matrix = CameraMatrix(),
                 .dist_coeffs = cv::Mat::zeros(5, 1, CV_64F),
                 .distortion_model = calibration::DistortionModel::OPENCV});
  EXPECT_TRUE(detection.capture.ids.empty());
  EXPECT_FALSE(detection.pose.has_value());
}

// Following the board finds the same corners in the same places as
// DetectCharuco does.  If the board jumps, the corners still have the right
// ids.  If it disappears or is swapped for another one, the follower isn't
// following it any more.
TEST(CharucoDetectorTest, FollowsTheBoard) {
  const calibration::BoardSpecT board = DefaultBoard();
  const CameraLens lens{
      .camera_matrix = CameraMatrix(),
      .dist_coeffs = cv::Mat::zeros(5, 1, CV_64F),
      .distortion_model = calibration::DistortionModel::OPENCV};
  cv::setRNGSeed(4);
  const auto at = [&](double x, double turn) {
    return Degrade(Render(board, cv::Vec3d(0.4, -0.3, 0.1 + turn),
                          cv::Vec3d(-0.25 + x, -0.15, 1.1), 3),
                   0.8, 2.0);
  };
  CharucoFollower follower(board);
  follower.Look(at(0, 0).image, lens);
  EXPECT_FALSE(follower.followed());
  for (int i = 1; i < 8; ++i) {
    SCOPED_TRACE(i);
    // The board moves about 20 pixels each frame, and turns.
    const Rendered frame = at(0.02 * i, 0.03 * i);
    const CharucoDetection followed = follower.Look(frame.image, lens);
    EXPECT_TRUE(follower.followed());
    const CharucoDetection fresh = DetectCharuco(board, frame.image, lens);
    ASSERT_EQ(followed.capture.ids, fresh.capture.ids);
    ASSERT_TRUE(followed.pose.has_value());
    ASSERT_TRUE(fresh.pose.has_value());
    EXPECT_LT(cv::norm(followed.pose->tvec - fresh.pose->tvec), 1e-3);
    for (size_t k = 0; k < fresh.capture.ids.size(); ++k) {
      EXPECT_LT(cv::norm(followed.capture.corners[k] -
                         frame.truth[fresh.capture.ids[k]]),
                0.1);
    }
  }
  // The board jumps across the image in one frame.  The corners still have the
  // right ids.
  const Rendered far = at(-0.25, -0.2);
  const CharucoDetection jumped = follower.Look(far.image, lens);
  EXPECT_GT(jumped.capture.ids.size(), 90u);
  for (size_t k = 0; k < jumped.capture.ids.size(); ++k) {
    EXPECT_LT(
        cv::norm(jumped.capture.corners[k] - far.truth[jumped.capture.ids[k]]),
        0.1);
  }
  // The board disappears.
  const cv::Mat blank(far.image.size(), CV_8U, cv::Scalar(128));
  EXPECT_LT(follower.Look(blank, lens).capture.ids.size(), 1u);
  EXPECT_FALSE(follower.followed());
  // Another board in the same place, with different markers, isn't followed.
  follower.Look(far.image, lens);
  calibration::BoardSpecT other = DefaultBoard();
  other.dictionary = calibration::ArucoDictionary::DICT_4X4_250;
  follower.Look(
      Render(other, cv::Vec3d(0.4, -0.3, -0.1), cv::Vec3d(-0.5, -0.15, 1.1), 2)
          .image,
      lens);
  EXPECT_FALSE(follower.followed());
}

}  // namespace
}  // namespace frc::vision::testing
