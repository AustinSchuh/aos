#ifndef FRC_VISION_CALIBRATION_LENS_ESTIMATE_H_
#define FRC_VISION_CALIBRATION_LENS_ESTIMATE_H_

#include <array>
#include <limits>
#include <optional>
#include <random>
#include <utility>
#include <vector>

#include "Eigen/Dense"
#include "opencv2/core.hpp"

#include "frc/vision/util/charuco_board.h"
#include "frc/vision/util/vision_util_lib.h"

namespace frc::vision {

// What is known about a lens while calibrating it, and how well: the most
// likely Kannala-Brandt intrinsics given the captures so far and a loosely
// held guess, and their covariance.  Carried through the projection, the
// covariance says how far off a ray through each part of the image may be, in
// pixels: the uncertainty a solve now would have.  A view of the board is
// worth capturing when it would shrink that.
//
// After Rojtberg and Kuijper, "Efficient Pose Selection for Interactive Camera
// Calibration" (2019), and Peng and Sturm, "Calibration Wizard" (2019): each
// view's information about the intrinsics is its Jacobian's, with the board's
// pose eliminated (a Schur complement).  The guess is a prior, so the
// covariance exists from the first view, with no calibration to start from.
// See guidance_prototype.cc for it simulated.
class LensEstimate {
 public:
  // fx, fy, cx, cy, k1..k4, as OpenCV's fisheye module has them.
  using Parameters = Eigen::Matrix<double, 8, 1>;
  using Matrix = Eigen::Matrix<double, 8, 8>;

  struct Options {
    // How far off a corner is found, each way, in pixels.
    double corner_sigma = 0.25;
    // How loosely the guess is held, as standard deviations: the focal
    // length's as a fraction of it, the centre's as a fraction of the image's
    // width, and each distortion term's.
    double focal_sigma = 0.3;
    double centre_sigma = 0.05;
    double distortion_sigma = 0.1;
    // Where the uncertainty is evaluated: the centres of a grid this size
    // over the image.
    int grid_x = 24;
    int grid_y = 18;
  };

  LensEstimate(const CameraLens &guess, cv::Size image_size,
               const Options &options);
  LensEstimate(const CameraLens &guess, cv::Size image_size)
      : LensEstimate(guess, image_size, Options{}) {}

  // The lens as estimated, Kannala-Brandt.
  CameraLens lens() const;
  const Parameters &parameters() const { return parameters_; }
  const Matrix &covariance() const { return covariance_; }
  cv::Size image_size() const { return image_size_; }
  const Options &options() const { return options_; }
  int views() const { return views_.size(); }

  // The pose of a board whose `object` points are seen at `image`, by the
  // estimate: board to camera.
  std::optional<std::pair<cv::Vec3d, cv::Vec3d>> Pose(
      const std::vector<cv::Point3f> &object,
      const std::vector<cv::Point2f> &image) const;

  // What a view is worth: shrinking the uncertainty across the image, or
  // where it's worst (the worst tenth of the grid's cells, so one cell in a
  // corner no board reaches can't hold everything up).
  enum class Objective { kMean, kWorst };

  // How much a view of `object` at (rvec, tvec) would shrink the mean
  // uncertainty, or the worst, 0 to 1.
  double Gain(const std::vector<cv::Point3f> &object, const cv::Vec3d &rvec,
              const cv::Vec3d &tvec,
              Objective objective = Objective::kMean) const;

  // Adds a view of `object` seen at `image`, and solves again.  False, and
  // nothing added, if it has no pose.
  bool Add(const std::vector<cv::Point3f> &object,
           const std::vector<cv::Point2f> &image);
  // Replaces every view with `views`, each a board's points and where they
  // are seen, solving once, from `seed`'s intrinsics.  Those without a pose
  // are left out.
  void Reset(const std::vector<std::pair<std::vector<cv::Point3f>,
                                         std::vector<cv::Point2f>>> &views,
             const CameraLens &seed);
  // Takes back the last view added, if any.
  void RemoveLast();
  // Takes back every view.
  void Clear();

  // How far off a ray through each grid cell's centre may be, in pixels: the
  // square root of its 2x2 covariance's trace.  Row by row.
  std::vector<double> UncertaintyMap() const;
  // Its mean.
  double MeanUncertainty() const;
  // The mean of its worst tenth.
  double WorstUncertainty() const;

  // The angle the image spans, distortion and all, in degrees: across its
  // middle, down it, and corner to corner.
  struct FieldOfView {
    double horizontal_deg;
    double vertical_deg;
    double diagonal_deg;
  };
  FieldOfView FieldOfViewDeg() const;

 private:
  struct View {
    std::vector<cv::Point3d> object;
    std::vector<cv::Point2d> image;
    cv::Vec3d rvec, tvec;
  };

  // What a view at (rvec, tvec) tells about the intrinsics at `parameters`,
  // its pose eliminated.
  Matrix Information(const Parameters &parameters,
                     const std::vector<cv::Point3d> &object,
                     const cv::Vec3d &rvec, const cv::Vec3d &tvec) const;
  double Cost(const Parameters &parameters,
              const std::vector<View> &views) const;
  // The most likely intrinsics, and poses, from the current ones.
  void Solve();
  // The covariance and the grid's Jacobian, at the current intrinsics.
  void Update();
  // The uncertainty with `covariance`, by `objective`.
  double Measure(const Matrix &covariance, Objective objective) const;

  const cv::Size image_size_;
  const Options options_;
  Parameters guess_;
  Matrix prior_;
  Parameters parameters_;
  Matrix information_;
  Matrix covariance_;
  // The projection's Jacobian at the grid's rays, 2 rows per cell.
  Eigen::MatrixXd grid_jacobian_;
  std::vector<View> views_;
};

// The Kannala-Brandt intrinsics nearest `lens` over the angles an image of
// `image_size` sees: `lens`'s own if it is Kannala-Brandt.  A pinhole lens
// with no distortion isn't k = 0, an equidistant fisheye, but tan's series.
LensEstimate::Parameters KannalaBrandtFit(const CameraLens &lens,
                                          cv::Size image_size);

// A pose to ask for next: where a board would shrink the uncertainty most.
struct BoardTarget {
  // Board to camera.
  cv::Vec3d rvec, tvec;
  double gain;
  // The board's outline in the image, from its origin's corner around.
  std::array<cv::Point2f, 4> outline;
};

// The best of `candidates` random poses of `board`, anywhere in the image with
// all of it in view, tilted up to 45 degrees, at a distance it fills 30% to
// 70% of the image's width, or else no nearer than `min_distance` and no
// farther than `max_distance`: none of it, along the camera's axis, in
// meters.  That's the range in focus (InFocus).  None centred within 15% of
// the image's width of one of `avoid`, poses skipped.  nullopt if none fits.
// Its gain is by `objective`.
std::optional<BoardTarget> NextTarget(
    const LensEstimate &estimate, const BoardSpec &board,
    const std::vector<cv::Point2f> &avoid, int candidates, std::mt19937 *random,
    double min_distance = 0.0,
    double max_distance = std::numeric_limits<double>::infinity(),
    LensEstimate::Objective objective = LensEstimate::Objective::kMean);

// The nearest distance in focus with a lens of `focal_length_mm` at
// `f_number` focused at infinity, in meters, for a circle of confusion of
// `blur_px` pixels of `pixel_pitch_um`: the hyperfocal distance,
// f^2 / (N c) + f.  nullopt unless all are positive.
std::optional<double> HyperfocalDistance(double focal_length_mm,
                                         double f_number, double pixel_pitch_um,
                                         double blur_px);

// The distances in focus, in meters, with the lens focused at `focus_m` (0
// or less for infinity): from H s / (H + s) to H s / (H - s), or infinity
// once s reaches the hyperfocal distance H.  Focused at infinity, that's from
// H; focused at H, from H / 2, everything farther carrying the blur allowed.
struct FocusRange {
  double near_m;
  double far_m;
  double hyperfocal_m;
};
std::optional<FocusRange> InFocus(double focal_length_mm, double f_number,
                                  double pixel_pitch_um, double blur_px,
                                  double focus_m);

// How near the board's nearest corner, and how far its farthest, are at
// (rvec, tvec), along the camera's axis, in meters.
double NearestDistance(const BoardSpec &board, const cv::Vec3d &rvec,
                       const cv::Vec3d &tvec);
double FarthestDistance(const BoardSpec &board, const cv::Vec3d &rvec,
                        const cv::Vec3d &tvec);
// The same for some of its points, on the board: those seen, say, when the
// rest of the board is out of the image.
double NearestDistance(const std::vector<cv::Point3f> &points,
                       const cv::Vec3d &rvec, const cv::Vec3d &tvec);
double FarthestDistance(const std::vector<cv::Point3f> &points,
                        const cv::Vec3d &rvec, const cv::Vec3d &tvec);

// The board's inner corners, as its ids number them, and its outline, in
// meters on the board.
std::vector<cv::Point3f> BoardCorners(const BoardSpec &board);
std::array<cv::Point3f, 4> BoardOutline(const BoardSpec &board);

// The area two convex quadrilaterals share over the area they cover: 1 for
// the same, 0 for apart.
double IntersectionOverUnion(const std::array<cv::Point2f, 4> &a,
                             const std::array<cv::Point2f, 4> &b);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_LENS_ESTIMATE_H_
