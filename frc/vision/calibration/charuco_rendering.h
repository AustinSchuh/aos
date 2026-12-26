#ifndef FRC_VISION_CALIBRATION_CHARUCO_RENDERING_H_
#define FRC_VISION_CALIBRATION_CHARUCO_RENDERING_H_

#include <vector>

#include "opencv2/core.hpp"

#include "frc/vision/calibration_generated.h"

namespace frc::vision::testing {

// A rendered image of a ChArUco board, for tests.
struct Rendered {
  cv::Mat image;
  // Where each inner corner really is in the image, in pixels, by id.  This is
  // from the upper left corner of the first pixel, like CameraLens.
  std::vector<cv::Point2f> truth;
};

// Renders `board` as a camera without any lens distortion sees it.  (rvec,
// tvec) is the board's pose, board to camera, and `size` is the size of the
// image.
//
// The image is rendered `supersample` times bigger each way, and then averaged
// down.  That's like a sensor, which averages the light over each pixel.
Rendered RenderBoard(const calibration::BoardSpecT &board,
                     const cv::Mat &camera_matrix, cv::Size size,
                     const cv::Vec3d &rvec, const cv::Vec3d &tvec,
                     int supersample = 4);

// Returns `rendered` with blur from a lens and noise from a sensor added.
// `blur` is a standard deviation in pixels, and `noise` is one in gray levels.
Rendered Degrade(Rendered rendered, double blur, double noise);

}  // namespace frc::vision::testing

#endif  // FRC_VISION_CALIBRATION_CHARUCO_RENDERING_H_
