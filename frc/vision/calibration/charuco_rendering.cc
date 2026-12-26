#include "frc/vision/calibration/charuco_rendering.h"

#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"

#include "frc/vision/util/charuco_board.h"

namespace frc::vision::testing {
Rendered RenderBoard(const calibration::BoardSpecT &board,
                     const cv::Mat &camera_matrix, cv::Size size,
                     const cv::Vec3d &rvec, const cv::Vec3d &tvec,
                     int supersample) {
  // The board is flat, so a homography maps a drawing of it to the image:
  //
  //   H = scale * camera_matrix * plane_to_camera * flat_to_plane
  //
  // From right to left, these go from pixels in the drawing to meters on the
  // board, to the camera, to pixels in the image, and to pixels in the bigger
  // image.
  //
  // kSquare is the size of a square in the drawing, in pixels.  This makes each
  // bit of a 30 mm marker on 40 mm squares a whole number of pixels.  Otherwise
  // the bits get rounded, and all of their edges are drawn a little to one
  // side.
  constexpr double kSquare = 224;
  const cv::Mat flat = DrawBoard(board, kSquare);
  // The drawing's first pixel starts at the edge of the board.  warpPerspective
  // puts the middle of that pixel at (0, 0), so the board's edge is at -0.5.
  const double meters = board.square_length / kSquare;
  const cv::Mat flat_to_plane =
      (cv::Mat_<double>(3, 3) << meters, 0, 0.5 * meters, 0, meters,
       0.5 * meters, 0, 0, 1);
  // A point on the board is (x, y, 0), so only the first two columns of the
  // rotation matter.  plane_to_camera is [R.col(0), R.col(1), tvec].
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  cv::Mat plane_to_camera(3, 3, CV_64F);
  R.col(0).copyTo(plane_to_camera.col(0));
  R.col(1).copyTo(plane_to_camera.col(1));
  cv::Mat(tvec).copyTo(plane_to_camera.col(2));
  // This puts the middle of the bigger image's first pixel at (0, 0) too, for
  // warpPerspective.
  const double s = supersample;
  const cv::Mat scale =
      (cv::Mat_<double>(3, 3) << s, 0, -0.5, 0, s, -0.5, 0, 0, 1);
  const cv::Mat H = scale * camera_matrix * plane_to_camera * flat_to_plane;
  cv::Mat big;
  cv::warpPerspective(flat, big, H, cv::Size(size.width * s, size.height * s),
                      cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(255));
  Rendered rendered;
  cv::resize(big, rendered.image, size, 0, 0, cv::INTER_AREA);
  std::vector<cv::Point2f> projected;
  cv::projectPoints(ChessboardCorners(board), rvec, tvec, camera_matrix,
                    cv::Mat::zeros(5, 1, CV_64F), projected);
  rendered.truth = projected;
  return rendered;
}

Rendered Degrade(Rendered rendered, double blur, double noise) {
  cv::Mat image;
  rendered.image.convertTo(image, CV_32F);
  if (blur > 0) {
    cv::GaussianBlur(image, image, cv::Size(0, 0), blur);
  }
  if (noise > 0) {
    cv::Mat n(image.size(), CV_32F);
    cv::randn(n, 0, noise);
    image += n;
  }
  image.convertTo(rendered.image, CV_8U);
  return rendered;
}

}  // namespace frc::vision::testing
