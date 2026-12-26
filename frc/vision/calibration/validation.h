#ifndef FRC_VISION_CALIBRATION_VALIDATION_H_
#define FRC_VISION_CALIBRATION_VALIDATION_H_

#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "opencv2/core.hpp"

#include "frc/vision/calibration_generated.h"
#include "frc/vision/util/charuco_board.h"
#include "frc/vision/util/vision_util_lib.h"

namespace frc::vision {

// Checks of how well a calibration models the lens.  Use them on frames that
// the calibration wasn't solved from.  Each one gives the error of a frame and
// where in the image it was, because a calibration can be good in one part of
// the image and bad in another.

// A camera's calibration, with either distortion model.
using Lens = CameraLens;

// Fits the board's pose with `lens`, and returns the reprojection error of each
// corner in pixels, as detected - projected.
//
// The board is flat, so any error in the distortion model shows up as curvature
// that no pose can explain.  An error in the focal length doesn't show up here,
// because changing the board's distance hides it.  BoardRigidity() catches
// that.
//
// Returns nullopt with fewer than 6 corners, or if no pose can be found.
std::optional<std::vector<cv::Point2f>> StraightnessResiduals(
    const calibration::BoardSpecT &board, const CharucoCapture &capture,
    const Lens &lens);

// The difference between two poses that should be the same, or between two
// objects that are attached to each other.
struct PoseDisagreement {
  double translation_m;
  double rotation_rad;
  // Where in the image this was measured, in pixels.
  cv::Point2f where;
};

// Splits the board into two halves, and compares the poses found from each
// half's own corners.  The halves are left and right if `across` is true, and
// top and bottom otherwise.
//
// It's one rigid board, so with a good calibration the poses agree.  Each half
// is small, like an AprilTag.  So this shows how the calibration will affect
// tags in different parts of the image.  It catches errors in the focal length
// and the distortion that StraightnessResiduals() misses.
//
// Returns nullopt unless each half has 8 corners.
std::optional<PoseDisagreement> BoardRigidity(
    const calibration::BoardSpecT &board, const CharucoCapture &capture,
    const Lens &lens, bool across);

// An AprilTag that was detected in an image.  The corners are in pixels, in the
// order that OpenCV's ArUco detector returns them.
struct Tag {
  int id;
  std::vector<cv::Point2f> corners;
};

// Detects the 36h11 AprilTags in `image`.
std::vector<Tag> DetectAprilTags(const cv::Mat &image);

// Measures the distance and the angle between two tags that are attached to
// each other, by finding each one's pose separately with `lens`.  This is what
// the localizer would see.  `tag_size` is the width of a tag in meters.
//
// The true distance doesn't have to be known.  It only has to stay the same as
// the tags move.
//
// Returns nullopt if either pose doesn't fit its corners.
std::optional<PoseDisagreement> TagPair(const Tag &a, const Tag &b,
                                        double tag_size, const Lens &lens);

// Collects the errors from one check over many frames.  It gives their median
// and maximum, and the mean in each cell of a grid over the image.
class ValidationGrid {
 public:
  // The number of rows is picked to make the cells about square.
  ValidationGrid(cv::Size image_size, int columns);

  // Adds an error at the pixel `where`.  Values which aren't finite are
  // ignored.
  void Add(double value, cv::Point2f where);

  int count() const { return values_.size(); }
  double Median() const;
  double Worst() const;
  int columns() const { return columns_; }
  int rows() const { return rows_; }
  // Returns the mean of each cell, row by row.  Cells without any errors are
  // negative.
  std::vector<float> Means() const;

 private:
  cv::Size image_size_;
  int columns_;
  int rows_;
  std::vector<double> values_;
  std::vector<double> sums_;
  std::vector<int> counts_;
};

// Collects TagPair() measurements over many frames.  The tags are attached to
// each other, so any change in the distance or angle between them is an error.
// Each measurement is compared to the median.
class TagPairTracker {
 public:
  TagPairTracker(cv::Size image_size, int columns);

  // Adds a measurement of the two tags in `ids`.
  void Add(const std::pair<int, int> &ids, const PoseDisagreement &pair);

  // Returns the pair of tags that was measured the most.  The functions below
  // are about this pair.
  std::optional<std::pair<int, int>> pair() const;
  // Returns the median distance between the tags, in meters.
  double MedianDistance() const;
  // Returns a grid of how far each measurement is from the median.  Distances
  // are in meters, and angles are in radians.
  ValidationGrid DistanceGrid() const;
  ValidationGrid AngleGrid() const;

 private:
  cv::Size image_size_;
  int columns_;
  std::map<std::pair<int, int>, std::vector<PoseDisagreement>> pairs_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_VALIDATION_H_
