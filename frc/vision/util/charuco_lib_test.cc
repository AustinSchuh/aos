#include "frc/vision/util/charuco_lib.h"

#include <map>
#include <vector>

#include "gtest/gtest.h"
#include "opencv2/imgproc.hpp"

#include "aos/json_to_flatbuffer.h"
#include "frc/vision/util/charuco_board.h"

namespace frc::vision::testing {
namespace {

constexpr double kPrintPxPerMeter = 1500;

const CameraLens kLenses[] = {
    {.camera_matrix =
         (cv::Mat_<double>(3, 3) << 900, 0, 610, 0, 905, 440, 0, 0, 1),
     .dist_coeffs = (cv::Mat_<double>(1, 5) << -0.2, 0.05, 0.001, 0.002, 0),
     .distortion_model = calibration::DistortionModel::OPENCV},
    {.camera_matrix =
         (cv::Mat_<double>(3, 3) << 600, 0, 610, 0, 605, 440, 0, 0, 1),
     .dist_coeffs = (cv::Mat_<double>(4, 1) << 0.025, 0.001, 0.004, -0.002),
     .distortion_model = calibration::DistortionModel::KANNALA_BRANDT},
};

// Returns a picture of `print` taken through `lens`.  `print` has
// kPrintPxPerMeter pixels per meter.  (rvec, tvec) is the pose of its upper
// left corner, with x to the right across it, and y down.
cv::Mat Photograph(const cv::Mat &print, const CameraLens &lens,
                   const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  const cv::Size size(1200, 900);
  // For each pixel, find the ray it sees, and where that ray hits the print.
  std::vector<cv::Point2f> pixels;
  for (int y = 0; y < size.height; ++y) {
    for (int x = 0; x < size.width; ++x) {
      pixels.emplace_back(x + 0.5f, y + 0.5f);
    }
  }
  pixels = lens.Undistort(pixels);
  const cv::Mat &k = lens.camera_matrix;
  cv::Matx33d r;
  cv::Rodrigues(rvec, r);
  const cv::Vec3d normal(r(0, 2), r(1, 2), r(2, 2));
  cv::Mat map(size, CV_32FC2);
  for (size_t i = 0; i < pixels.size(); ++i) {
    const cv::Vec3d ray((pixels[i].x - k.at<double>(0, 2)) / k.at<double>(0, 0),
                        (pixels[i].y - k.at<double>(1, 2)) / k.at<double>(1, 1),
                        1);
    const cv::Vec3d on =
        r.t() * (ray * (normal.dot(tvec) / normal.dot(ray)) - tvec);
    map.at<cv::Vec2f>(i / size.width, i % size.width) = cv::Vec2f(
        on[0] * kPrintPxPerMeter - 0.5, on[1] * kPrintPxPerMeter - 0.5);
  }
  cv::Mat gray, image;
  cv::remap(print, gray, map, cv::noArray(), cv::INTER_LINEAR,
            cv::BORDER_CONSTANT, cv::Scalar(255));
  cv::cvtColor(gray, image, cv::COLOR_GRAY2BGR);
  return image;
}

aos::FlatbufferDetachedBuffer<calibration::CameraCalibration> Calibration(
    const CameraLens &lens) {
  flatbuffers::FlatBufferBuilder fbb;
  const std::vector<float> k(lens.camera_matrix.begin<double>(),
                             lens.camera_matrix.end<double>());
  const std::vector<float> d(lens.dist_coeffs.begin<double>(),
                             lens.dist_coeffs.end<double>());
  fbb.Finish(calibration::CreateCameraCalibrationDirect(
      fbb, nullptr, 0, &k, 0, 0, &d, 0, nullptr, 0, 0, 0,
      lens.distortion_model));
  return fbb.Release();
}

struct Found {
  std::vector<cv::Vec4i> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  bool valid = false;
  std::vector<Eigen::Vector3d> rvecs, tvecs;
};

Found Process(CharucoExtractor *extractor, const cv::Mat &image) {
  Found found;
  extractor->ProcessImage(image, aos::monotonic_clock::epoch(),
                          aos::monotonic_clock::epoch(), found.ids,
                          found.corners, found.valid, found.rvecs, found.tvecs);
  return found;
}

}  // namespace

// Tests that the corners of single markers are measured from the upper left
// corner of the first pixel, like a calibration is.  OpenCV measures them from
// the middle of that pixel.  See calibration.fbs.
TEST(CharucoLibTest, MarkersAreFromThePixelsCorner) {
  const aos::FlatbufferDetachedBuffer<calibration::CameraCalibration>
      calibration = aos::JsonToFlatbuffer<calibration::CameraCalibration>(
          R"({"intrinsics": [1000, 0, 400, 0, 1000, 300, 0, 0, 1],
              "dist_coeffs": [0, 0, 0, 0, 0],
              "distortion_model": "OPENCV"})");
  CharucoExtractor extractor(&calibration.message(), TargetType::kAruco);
  const calibration::BoardSpecT board = BoardSpecFromFlags();
  constexpr int kSquare = 48;
  const cv::Point kAt(30, 20);
  const cv::Mat print = DrawBoard(board, kSquare);
  cv::Mat image(print.rows + 40, print.cols + 60, CV_8UC3,
                cv::Scalar(255, 255, 255));
  cv::Mat color;
  cv::cvtColor(print, color, cv::COLOR_GRAY2BGR);
  color.copyTo(image(cv::Rect(kAt, print.size())));

  std::vector<cv::Vec4i> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  bool valid = false;
  std::vector<Eigen::Vector3d> rvecs, tvecs;
  extractor.ProcessImage(image, aos::monotonic_clock::epoch(),
                         aos::monotonic_clock::epoch(), ids, corners, valid,
                         rvecs, tvecs);
  EXPECT_TRUE(valid);

  std::map<int, BoardMarker> markers;
  for (const BoardMarker &marker : BoardMarkers(board)) {
    markers[marker.id] = marker;
  }
  ASSERT_GT(ids.size(), 10u);
  cv::Point2d off(0, 0);
  for (size_t i = 0; i < ids.size(); ++i) {
    for (int c = 0; c < 4; ++c) {
      const cv::Point3f &p = markers.at(ids[i][0]).corners[c];
      const double scale = kSquare / board.square_length;
      off += cv::Point2d(corners[i][c]) -
             cv::Point2d(kAt.x + p.x * scale, kAt.y + p.y * scale);
    }
  }
  EXPECT_LT(cv::norm(off / (4.0 * ids.size())), 0.15);
}

// Tests that the poses of a board and of single markers are right, with both
// kinds of lens.
TEST(CharucoLibTest, PosesThroughEitherLens) {
  const calibration::BoardSpecT spec = BoardSpecFromFlags();
  const cv::Mat print =
      DrawBoard(spec, std::lround(spec.square_length * kPrintPxPerMeter));
  const cv::Vec3d rvec(0.2, -0.3, 0.1), tvec(-0.3, -0.15, 0.8);
  cv::Matx33d r;
  cv::Rodrigues(rvec, r);
  for (const CameraLens &lens : kLenses) {
    SCOPED_TRACE(calibration::EnumNameDistortionModel(lens.distortion_model));
    const aos::FlatbufferDetachedBuffer<calibration::CameraCalibration>
        calibration = Calibration(lens);
    const cv::Mat image = Photograph(print, lens, rvec, tvec);

    CharucoExtractor boards(&calibration.message(), TargetType::kCharuco);
    const Found whole = Process(&boards, image.clone());
    ASSERT_TRUE(whole.valid);
    ASSERT_EQ(whole.rvecs.size(), 1u);
    EXPECT_LT(
        (whole.rvecs[0] - Eigen::Vector3d(rvec[0], rvec[1], rvec[2])).norm(),
        2e-3);
    EXPECT_LT(
        (whole.tvecs[0] - Eigen::Vector3d(tvec[0], tvec[1], tvec[2])).norm(),
        2e-3);

    std::map<int, BoardMarker> markers;
    for (const BoardMarker &marker : BoardMarkers(spec)) {
      markers[marker.id] = marker;
    }
    CharucoExtractor singles(&calibration.message(), TargetType::kAruco);
    const Found each = Process(&singles, image.clone());
    ASSERT_GT(each.ids.size(), 50u);
    ASSERT_EQ(each.tvecs.size(), each.ids.size());
    // The extractor assumes that every marker is 0.2 m across.
    const double scale = spec.marker_length / 0.2;
    for (size_t i = 0; i < each.ids.size(); ++i) {
      SCOPED_TRACE(each.ids[i][0]);
      const BoardMarker &marker = markers.at(each.ids[i][0]);
      const cv::Point3f middle = (marker.corners[0] + marker.corners[2]) / 2;
      const cv::Vec3d at = r * cv::Vec3d(middle.x, middle.y, middle.z) + tvec;
      const Eigen::Vector3d expected(at[0], at[1], at[2]);
      EXPECT_LT((each.tvecs[i].normalized() - expected.normalized()).norm(),
                2e-3);
      // These markers are only about 20 pixels wide.  OpenCV finds ones that
      // small up to a pixel or two too small, which makes them look farther
      // away.
      EXPECT_NEAR(each.tvecs[i].norm() * scale / expected.norm(), 1, 0.12);
    }
  }
}

}  // namespace frc::vision::testing
