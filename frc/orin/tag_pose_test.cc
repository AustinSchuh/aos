#include "frc/orin/tag_pose.h"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <optional>
#include <random>
#include <vector>

#include "Eigen/Geometry"
#include "absl/log/absl_log.h"
#include "gtest/gtest.h"

#include "aos/realtime.h"
#include "aos/testing/path.h"

namespace frc::apriltag::testing {
namespace {

using Corners = Eigen::Matrix<double, 2, 4>;

constexpr double kTagSize = 6.5 * 0.0254;

// The camera which recorded the corners in tag_corners.txt.  It's a KAYETON
// AR0234 with a 3.3 mm lens.
const vision::CameraLens kLens{
    .camera_matrix = (cv::Mat_<double>(3, 3) << 1110.3252, 0, 966.356, 0,
                      1110.4774, 559.8653, 0, 0, 1),
    .dist_coeffs = (cv::Mat_<double>(4, 1) << -0.12264718, 0.03697849,
                    -0.019338187, 0.003671621),
    .distortion_model = vision::calibration::DistortionModel::KANNALA_BRANDT};

// Returns where the corners of a tag at (R, t) are in the image, in pixels.
Corners Project(const Eigen::Matrix3d &R, const Eigen::Vector3d &t) {
  const double h = kTagSize / 2;
  Corners corners;
  const double at[4][2] = {{-h, h}, {h, h}, {h, -h}, {-h, -h}};
  for (int i = 0; i < 4; ++i) {
    const Eigen::Vector3d p = R * Eigen::Vector3d(at[i][0], at[i][1], 0) + t;
    const Eigen::Vector3d pixel =
        Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
            kLens.camera_matrix.ptr<double>()) *
        p / p.z();
    corners.col(i) = kLens.DistortPixel(pixel.head<2>());
  }
  return corners;
}

std::optional<TagPoseEstimate> Estimate(Corners corners) {
  for (int i = 0; i < 4; ++i) {
    const std::optional<Eigen::Vector2d> undistorted =
        kLens.UndistortPixel(corners.col(i));
    EXPECT_TRUE(undistorted.has_value());
    if (undistorted.has_value()) corners.col(i) = *undistorted;
  }
  return EstimateTagPose(corners, kTagSize, kLens);
}

double Degrees(const Eigen::Matrix3d &a, const Eigen::Matrix3d &b) {
  return Eigen::AngleAxisd(a.transpose() * b).angle() * 180 / M_PI;
}

// Returns a random pose of a tag which is `distance` meters away, somewhere in
// the image.  The tag is tilted by `tilt` degrees from square to the line of
// sight.
std::pair<Eigen::Matrix3d, Eigen::Vector3d> RandomPose(double distance,
                                                       double tilt,
                                                       std::mt19937 *random) {
  std::uniform_real_distribution<double> unit(-1, 1);
  const Eigen::Vector3d sight =
      Eigen::Vector3d(0.7 * unit(*random), 0.4 * unit(*random), 1).normalized();
  const double way = M_PI * unit(*random);
  const Eigen::Matrix3d R =
      (Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), sight) *
       Eigen::AngleAxisd(tilt * M_PI / 180,
                         Eigen::Vector3d(std::cos(way), std::sin(way), 0)) *
       Eigen::AngleAxisd(0.3 * unit(*random), Eigen::Vector3d::UnitZ()))
          .toRotationMatrix();
  return {R, distance * sight};
}

// With perfect corners, this finds the tag's exact pose, even when the other
// pose fits almost as well.
TEST(TagPoseTest, FindsThePose) {
  std::mt19937 random(1);
  for (const double distance : {0.5, 1.0, 3.0, 6.0, 10.0}) {
    for (const double tilt : {3.0, 10.0, 25.0, 45.0, 65.0}) {
      for (int i = 0; i < 20; ++i) {
        const auto [R, t] = RandomPose(distance, tilt, &random);
        const std::optional<TagPoseEstimate> estimate = Estimate(Project(R, t));
        ASSERT_TRUE(estimate.has_value());
        EXPECT_LT(Degrees(estimate->best.R, R), 0.05)
            << distance << " m, " << tilt << " degrees";
        EXPECT_LT((estimate->best.t - t).norm(), 1e-4 * distance);
        EXPECT_LT(estimate->best.error_px, 1e-3);
        EXPECT_NEAR(estimate->best.R.determinant(), 1, 1e-9);
        EXPECT_LT(estimate->error_ratio(), 0.1);
      }
    }
  }
}

// With corners as noisy as the detector's, the error stays small.  These tags
// are close and tilted enough to tell the two poses apart, so it picks the
// right one.
TEST(TagPoseTest, PicksTheRightOne) {
  std::mt19937 random(1);
  std::normal_distribution<double> noise(0, 0.07);
  int wrong = 0, count = 0;
  for (const double distance : {1.0, 2.0, 3.5}) {
    for (const double tilt : {25.0, 40.0}) {
      for (int i = 0; i < 200; ++i) {
        const auto [R, t] = RandomPose(distance, tilt, &random);
        Corners corners = Project(R, t);
        for (int k = 0; k < 8; ++k) corners(k % 2, k / 2) += noise(random);
        const std::optional<TagPoseEstimate> estimate = Estimate(corners);
        ASSERT_TRUE(estimate.has_value());
        EXPECT_LT(estimate->best.error_px, 0.3);
        wrong += Degrees(estimate->best.R, R) > 0.6 * tilt;
        ++count;
      }
    }
  }
  EXPECT_LE(wrong, count / 200);
}

// Checks the poses of two tags on a wall, from real corners.  The robot was
// sitting still 3.5 m away, and its detector found both tags in 130 frames.
// With 50 steps of orthogonal iteration, the pose was wrong in 4 frames for tag
// 3, and in 16 for tag 4.  The wrong poses were tilted into the wall.
TEST(TagPoseTest, DoesntFlipOnRecordedCorners) {
  std::ifstream file(
      aos::testing::ArtifactPath("frc/orin/testdata/tag_corners.txt"));
  std::map<int, std::vector<Corners>> tags;
  int id;
  while (file >> id) {
    Corners corners;
    for (int k = 0; k < 8; ++k) file >> corners(k % 2, k / 2);
    tags[id].push_back(corners);
  }
  ASSERT_EQ(tags.size(), 2u);
  std::map<int, Eigen::Matrix3d> walls;
  for (const auto &[tag, frames] : tags) {
    ASSERT_EQ(frames.size(), 130u);
    Corners mean = Corners::Zero();
    for (const Corners &corners : frames) mean += corners / frames.size();
    const std::optional<TagPoseEstimate> steady = Estimate(mean);
    ASSERT_TRUE(steady.has_value());
    walls[tag] = steady->best.R;
    // Averaging the corners removes their noise.  The error which is left is
    // from the lens calibration and the tag's size, and is tiny.
    EXPECT_LT(steady->best.error_px, 0.1);
    int sure = 0;
    for (const Corners &corners : frames) {
      const std::optional<TagPoseEstimate> estimate = Estimate(corners);
      ASSERT_TRUE(estimate.has_value());
      EXPECT_LT(Degrees(estimate->best.R, steady->best.R), 8) << tag;
      EXPECT_TRUE(estimate->other.has_value());
      // The localizer only uses poses within these limits.
      sure +=
          estimate->error_ratio() < 0.4 && estimate->best.object_error < 1e-5;
    }
    ABSL_LOG(INFO) << "Tag " << tag << ": sure of " << sure << " of "
                   << frames.size() << ", " << steady->best.error_px
                   << " px off on average";
    EXPECT_GE(sure, 120);
  }
  // Both tags are on the same wall, so they face the same way.
  const double apart =
      std::acos(walls[3].col(2).dot(walls[4].col(2))) * 180 / M_PI;
  EXPECT_LT(apart, 5);
}

// A tag which is square to the camera still gives a valid pose and error ratio.
// There may be only one pose which fits.
TEST(TagPoseTest, NoOtherSquareOn) {
  const std::optional<TagPoseEstimate> estimate = Estimate(
      Project(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0, 0, 0.5)));
  ASSERT_TRUE(estimate.has_value());
  EXPECT_LT(Degrees(estimate->best.R, Eigen::Matrix3d::Identity()), 0.5);
  EXPECT_LE(estimate->error_ratio(), 1.0);
}

TEST(TagPoseTest, NotATag) {
  // These corners are all in one place, all in a line, and all NaN.
  EXPECT_FALSE(
      EstimateTagPose(Corners::Constant(500), kTagSize, kLens).has_value());
  Corners line;
  line << 500, 510, 520, 530, 500, 510, 520, 530;
  EXPECT_FALSE(EstimateTagPose(line, kTagSize, kLens).has_value());
  EXPECT_FALSE(EstimateTagPose(Corners::Constant(std::nan("")), kTagSize, kLens)
                   .has_value());
}

// EstimateTagPose doesn't allocate, so a realtime thread can call it.
TEST(TagPoseDeathTest, AllocatesNothing) {
  aos::RegisterMallocHook();
  const Corners corners = [] {
    std::mt19937 random(1);
    const auto [R, t] = RandomPose(3.0, 25.0, &random);
    return Project(R, t);
  }();
  bool found = false;
  {
    aos::ScopedRealtime realtime;
    found = EstimateTagPose(corners, kTagSize, kLens).has_value();
  }
  EXPECT_TRUE(found);
  // Check that allocating would have been caught.
  EXPECT_DEATH(
      {
        aos::ScopedRealtime realtime;
        void *volatile p = malloc(100);
        free(p);
      },
      "RAW: Malloced");
}

}  // namespace
}  // namespace frc::apriltag::testing
