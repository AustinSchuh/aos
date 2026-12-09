#include "frc/vision/calibration/charuco_detector.h"

#include "frc/vision/util/corner_refinement.h"

namespace frc::vision {

CharucoDetection DetectCharuco(const cv::Ptr<cv::aruco::CharucoBoard> &board,
                               const cv::Mat &image, const CameraLens &lens,
                               int min_corners) {
  CharucoDetection detection;
  std::vector<int> marker_ids;
  std::vector<std::vector<cv::Point2f>> marker_corners;
  cv::Ptr<cv::aruco::DetectorParameters> parameters =
      cv::makePtr<cv::aruco::DetectorParameters>();
  parameters->cornerRefinementMethod = cv::aruco::CORNER_REFINE_CONTOUR;
  // For small, dim markers, as in a wide lens's corners: smaller than OpenCV
  // looks for by default (3% of the image's larger side, around the marker),
  // a little bent by the lens, and thresholded at more window sizes.
  parameters->minMarkerPerimeterRate = 0.01;
  parameters->polygonalApproxAccuracyRate = 0.05;
  parameters->adaptiveThreshWinSizeStep = 4;
#if CV_VERSION_MINOR >= 9
  const cv::Ptr<cv::aruco::Dictionary> dictionary =
      cv::makePtr<cv::aruco::Dictionary>(board->getDictionary());
#else
  const cv::Ptr<cv::aruco::Dictionary> dictionary = board->dictionary;
#endif
  std::vector<std::vector<cv::Point2f>> rejected;
  cv::aruco::detectMarkers(image, dictionary, marker_corners, marker_ids,
                           parameters, rejected);
  // The markers found and the board's layout say where the rest are: look
  // again among the candidates rejected there.  In a wide lens's corners this
  // finds most of a board that alone gives a few markers.
  if (!marker_ids.empty()) {
    cv::aruco::refineDetectedMarkers(image, board, marker_corners, marker_ids,
                                     rejected);
  }
  detection.markers = marker_ids.size();
  if (marker_ids.empty()) {
    return detection;
  }

  cv::aruco::interpolateCornersCharuco(marker_corners, marker_ids, image, board,
                                       detection.corners, detection.ids);
  if (static_cast<int>(detection.ids.size()) < min_corners) {
    return detection;
  }
  RefineCharucoCorners(board, image, detection.corners);

  std::vector<cv::Point2f> calibrated_corners;
  std::vector<int> calibrated_ids;
  if (lens.kannala_brandt) {
    // OpenCV's ChArUco functions take only its pinhole models: fit the pose to
    // the refined corners, undistorted.
    calibrated_corners = lens.Undistort(detection.corners);
    calibrated_ids = detection.ids;
  } else {
    cv::aruco::interpolateCornersCharuco(
        marker_corners, marker_ids, image, board, calibrated_corners,
        calibrated_ids, lens.camera_matrix, lens.dist_coeffs);
  }
  if (static_cast<int>(calibrated_ids.size()) < min_corners) {
    return detection;
  }
  detection.pose_valid = cv::aruco::estimatePoseCharucoBoard(
      calibrated_corners, calibrated_ids, board, lens.camera_matrix,
      lens.PinholeDistCoeffs(), detection.rvec, detection.tvec);
  return detection;
}

}  // namespace frc::vision
