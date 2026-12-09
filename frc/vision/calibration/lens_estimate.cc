#include "frc/vision/calibration/lens_estimate.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <numeric>

#include "Eigen/Geometry"
#include "absl/log/absl_check.h"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"

namespace frc::vision {
namespace {

using Parameters = LensEstimate::Parameters;
using Matrix = LensEstimate::Matrix;

cv::Mat K(const Parameters &p) {
  return (cv::Mat_<double>(3, 3) << p[0], 0, p[2], 0, p[1], p[3], 0, 0, 1);
}

cv::Mat D(const Parameters &p) {
  return (cv::Mat_<double>(4, 1) << p[4], p[5], p[6], p[7]);
}

// Where `object` lands at (rvec, tvec), and how that moves with the
// intrinsics (A, 2n x 8) and the pose (B, 2n x 6: rvec, then tvec), a row
// each for x and y of each point.
struct Projection {
  std::vector<cv::Point2d> points;
  Eigen::MatrixXd A;
  Eigen::MatrixXd B;
};

Projection Project(const Parameters &p, const std::vector<cv::Point3d> &object,
                   const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  Projection out;
  cv::Mat jacobian;
  // Its columns: fx, fy, cx, cy, k1..k4, rvec, tvec, alpha.
  cv::fisheye::projectPoints(object, out.points, rvec, tvec, K(p), D(p), 0.0,
                             jacobian);
  const int rows = 2 * object.size();
  out.A.resize(rows, 8);
  out.B.resize(rows, 6);
  for (int r = 0; r < rows; ++r) {
    const double *row = jacobian.ptr<double>(r);
    for (int c = 0; c < 8; ++c) out.A(r, c) = row[c];
    for (int c = 0; c < 6; ++c) out.B(r, c) = row[8 + c];
  }
  return out;
}

std::vector<cv::Point3d> ToDouble(const std::vector<cv::Point3f> &points) {
  return std::vector<cv::Point3d>(points.begin(), points.end());
}

}  // namespace

Parameters KannalaBrandtFit(const CameraLens &lens, cv::Size image_size) {
  cv::Mat k;
  lens.camera_matrix.convertTo(k, CV_64F);
  Parameters p;
  p << k.at<double>(0, 0), k.at<double>(1, 1), k.at<double>(0, 2),
      k.at<double>(1, 2), 0, 0, 0, 0;
  if (lens.kannala_brandt) {
    cv::Mat d;
    lens.dist_coeffs.convertTo(d, CV_64F);
    for (int i = 0; i < 4; ++i) p[4 + i] = d.at<double>(i);
    return p;
  }
  // Along the way from the centre to the farthest corner, the distorted angle
  // against the true one: theta_d = theta (1 + k1 theta^2 + ... + k4
  // theta^8).
  const cv::Point2d centre(p[2], p[3]);
  cv::Point2d far(0, 0);
  for (const cv::Point2d corner :
       {cv::Point2d(0, 0), cv::Point2d(image_size.width, 0),
        cv::Point2d(0, image_size.height),
        cv::Point2d(image_size.width, image_size.height)}) {
    if (cv::norm(corner - centre) > cv::norm(far - centre)) far = corner;
  }
  constexpr int kSamples = 100;
  std::vector<cv::Point2d> pixels;
  for (int i = 1; i <= kSamples; ++i) {
    pixels.push_back(centre +
                     (far - centre) * (i / static_cast<double>(kSamples)));
  }
  std::vector<cv::Point2d> undistorted;
  cv::undistortPoints(pixels, undistorted, k, lens.dist_coeffs);
  Eigen::MatrixXd M(kSamples, 4);
  Eigen::VectorXd y(kSamples);
  for (int i = 0; i < kSamples; ++i) {
    const double theta = std::atan(cv::norm(undistorted[i]));
    const double theta_d =
        std::hypot((pixels[i].x - p[2]) / p[0], (pixels[i].y - p[3]) / p[1]);
    for (int j = 0; j < 4; ++j) M(i, j) = std::pow(theta, 2 * j + 3);
    y[i] = theta_d - theta;
  }
  p.tail<4>() = M.colPivHouseholderQr().solve(y);
  return p;
}

LensEstimate::LensEstimate(const CameraLens &guess, cv::Size image_size,
                           const Options &options)
    : image_size_(image_size),
      options_(options),
      guess_(KannalaBrandtFit(guess, image_size)) {
  Parameters sigma;
  sigma << options_.focal_sigma * guess_[0], options_.focal_sigma * guess_[1],
      options_.centre_sigma * image_size_.width,
      options_.centre_sigma * image_size_.width, options_.distortion_sigma,
      options_.distortion_sigma, options_.distortion_sigma,
      options_.distortion_sigma;
  prior_ = sigma.cwiseInverse().cwiseAbs2().asDiagonal();
  parameters_ = guess_;
  Update();
}

CameraLens LensEstimate::lens() const {
  return CameraLens{.camera_matrix = K(parameters_),
                    .dist_coeffs = D(parameters_),
                    .kannala_brandt = true};
}

std::optional<std::pair<cv::Vec3d, cv::Vec3d>> LensEstimate::Pose(
    const std::vector<cv::Point3f> &object,
    const std::vector<cv::Point2f> &image) const {
  cv::Vec3d rvec, tvec;
  if (object.size() < 4 || !lens().SolvePnP(object, image, rvec, tvec) ||
      tvec[2] <= 0) {
    return std::nullopt;
  }
  return std::make_pair(rvec, tvec);
}

Matrix LensEstimate::Information(const Parameters &parameters,
                                 const std::vector<cv::Point3d> &object,
                                 const cv::Vec3d &rvec,
                                 const cv::Vec3d &tvec) const {
  const Projection projection = Project(parameters, object, rvec, tvec);
  const double w = 1.0 / (options_.corner_sigma * options_.corner_sigma);
  const Matrix U = w * projection.A.transpose() * projection.A;
  const Eigen::Matrix<double, 8, 6> W =
      w * projection.A.transpose() * projection.B;
  const Eigen::Matrix<double, 6, 6> V =
      w * projection.B.transpose() * projection.B;
  return U - W * V.ldlt().solve(W.transpose());
}

double LensEstimate::Gain(const std::vector<cv::Point3f> &object,
                          const cv::Vec3d &rvec, const cv::Vec3d &tvec,
                          Objective objective) const {
  const Matrix information =
      information_ + Information(parameters_, ToDouble(object), rvec, tvec);
  return 1.0 - Measure(information.inverse(), objective) /
                   Measure(covariance_, objective);
}

bool LensEstimate::Add(const std::vector<cv::Point3f> &object,
                       const std::vector<cv::Point2f> &image) {
  const std::optional<std::pair<cv::Vec3d, cv::Vec3d>> pose =
      Pose(object, image);
  if (!pose.has_value()) {
    return false;
  }
  views_.push_back(
      View{.object = ToDouble(object),
           .image = std::vector<cv::Point2d>(image.begin(), image.end()),
           .rvec = pose->first,
           .tvec = pose->second});
  Solve();
  return true;
}

void LensEstimate::Reset(
    const std::vector<
        std::pair<std::vector<cv::Point3f>, std::vector<cv::Point2f>>> &views,
    const CameraLens &seed) {
  views_.clear();
  parameters_ = KannalaBrandtFit(seed, image_size_);
  for (const auto &[object, image] : views) {
    const std::optional<std::pair<cv::Vec3d, cv::Vec3d>> pose =
        Pose(object, image);
    if (!pose.has_value()) continue;
    views_.push_back(
        View{.object = ToDouble(object),
             .image = std::vector<cv::Point2d>(image.begin(), image.end()),
             .rvec = pose->first,
             .tvec = pose->second});
  }
  Solve();
}

void LensEstimate::RemoveLast() {
  if (views_.empty()) return;
  views_.pop_back();
  // From the guess, so a bad view's pull on the solve goes with it.
  parameters_ = guess_;
  for (View &view : views_) {
    lens().SolvePnP(
        std::vector<cv::Point3f>(view.object.begin(), view.object.end()),
        std::vector<cv::Point2f>(view.image.begin(), view.image.end()),
        view.rvec, view.tvec);
  }
  Solve();
}

void LensEstimate::Clear() {
  views_.clear();
  parameters_ = guess_;
  Update();
}

double LensEstimate::Cost(const Parameters &parameters,
                          const std::vector<View> &views) const {
  const Parameters d = parameters - guess_;
  double cost = d.transpose() * prior_ * d;
  const double w = 1.0 / (options_.corner_sigma * options_.corner_sigma);
  for (const View &view : views) {
    std::vector<cv::Point2d> projected;
    cv::fisheye::projectPoints(view.object, projected, view.rvec, view.tvec,
                               K(parameters), D(parameters));
    for (size_t i = 0; i < projected.size(); ++i) {
      const cv::Point2d e = projected[i] - view.image[i];
      cost += w * e.dot(e);
    }
  }
  return cost;
}

void LensEstimate::Solve() {
  // Levenberg-Marquardt over the intrinsics and every pose, the poses
  // eliminated from each step's normal equations.
  const double w = 1.0 / (options_.corner_sigma * options_.corner_sigma);
  double lambda = 1e-3;
  double cost = Cost(parameters_, views_);
  struct Step {
    Eigen::Matrix<double, 8, 6> W;
    Eigen::Matrix<double, 6, 6> V_inverse;
    Eigen::Matrix<double, 6, 1> e_pose;
  };
  for (int iteration = 0; iteration < 50; ++iteration) {
    Matrix H = prior_;
    Matrix U_total = prior_;
    Parameters g = prior_ * (parameters_ - guess_);
    std::vector<Step> steps;
    steps.reserve(views_.size());
    for (const View &view : views_) {
      const Projection projection =
          Project(parameters_, view.object, view.rvec, view.tvec);
      Eigen::VectorXd r(2 * view.image.size());
      for (size_t i = 0; i < view.image.size(); ++i) {
        r[2 * i] = projection.points[i].x - view.image[i].x;
        r[2 * i + 1] = projection.points[i].y - view.image[i].y;
      }
      const Matrix U = w * projection.A.transpose() * projection.A;
      Step step;
      step.W = w * projection.A.transpose() * projection.B;
      Eigen::Matrix<double, 6, 6> V =
          w * projection.B.transpose() * projection.B;
      V.diagonal() *= 1 + lambda;
      step.V_inverse = V.inverse();
      step.e_pose = w * projection.B.transpose() * r;
      H += U - step.W * step.V_inverse * step.W.transpose();
      U_total += U;
      g += w * projection.A.transpose() * r -
           step.W * step.V_inverse * step.e_pose;
      steps.push_back(step);
    }
    H.diagonal() += lambda * U_total.diagonal();
    const Parameters dp = -H.ldlt().solve(g);
    std::vector<View> moved = views_;
    for (size_t i = 0; i < moved.size(); ++i) {
      const Eigen::Matrix<double, 6, 1> dx =
          -steps[i].V_inverse * (steps[i].e_pose + steps[i].W.transpose() * dp);
      for (int k = 0; k < 3; ++k) {
        moved[i].rvec[k] += dx[k];
        moved[i].tvec[k] += dx[3 + k];
      }
    }
    const double new_cost = Cost(parameters_ + dp, moved);
    if (std::isfinite(new_cost) && new_cost < cost) {
      const bool converged = cost - new_cost < 1e-9 * cost;
      parameters_ += dp;
      views_ = std::move(moved);
      cost = new_cost;
      lambda = std::max(lambda / 3, 1e-9);
      if (converged) break;
    } else {
      lambda *= 4;
      if (lambda > 1e8) break;
    }
  }
  Update();
}

void LensEstimate::Update() {
  information_ = prior_;
  for (const View &view : views_) {
    information_ += Information(parameters_, view.object, view.rvec, view.tvec);
  }
  covariance_ = information_.inverse();

  std::vector<cv::Point2d> pixels;
  for (int y = 0; y < options_.grid_y; ++y) {
    for (int x = 0; x < options_.grid_x; ++x) {
      pixels.emplace_back((x + 0.5) * image_size_.width / options_.grid_x,
                          (y + 0.5) * image_size_.height / options_.grid_y);
    }
  }
  std::vector<cv::Point2d> normalized;
  cv::fisheye::undistortPoints(pixels, normalized, K(parameters_),
                               D(parameters_));
  std::vector<cv::Point3d> rays;
  for (const cv::Point2d &n : normalized) rays.emplace_back(n.x, n.y, 1.0);
  grid_jacobian_ = Project(parameters_, rays, cv::Vec3d(), cv::Vec3d()).A;
}

double LensEstimate::Measure(const Matrix &covariance,
                             Objective objective) const {
  const int cells = grid_jacobian_.rows() / 2;
  std::vector<double> map(cells);
  for (int c = 0; c < cells; ++c) {
    const Eigen::Matrix<double, 2, 8> J = grid_jacobian_.middleRows<2>(2 * c);
    map[c] = std::sqrt((J * covariance * J.transpose()).trace());
  }
  // The mean of all of them, or of the worst tenth.
  const int count =
      objective == Objective::kMean ? cells : std::max(1, cells / 10);
  std::nth_element(map.begin(), map.begin() + (count - 1), map.end(),
                   std::greater<double>());
  return std::accumulate(map.begin(), map.begin() + count, 0.0) / count;
}

std::vector<double> LensEstimate::UncertaintyMap() const {
  std::vector<double> map;
  for (int c = 0; c < grid_jacobian_.rows() / 2; ++c) {
    const Eigen::Matrix<double, 2, 8> J = grid_jacobian_.middleRows<2>(2 * c);
    map.push_back(std::sqrt((J * covariance_ * J.transpose()).trace()));
  }
  return map;
}

double LensEstimate::MeanUncertainty() const {
  return Measure(covariance_, Objective::kMean);
}

double LensEstimate::WorstUncertainty() const {
  return Measure(covariance_, Objective::kWorst);
}

LensEstimate::FieldOfView LensEstimate::FieldOfViewDeg() const {
  const double w = image_size_.width, h = image_size_.height;
  const double cx = parameters_[2], cy = parameters_[3];
  // Each pair's rays, undistorted, and the angle between them.
  const std::vector<cv::Point2d> pixels = {{0, cy}, {w, cy}, {cx, 0},
                                           {cx, h}, {0, 0},  {w, h}};
  std::vector<cv::Point2d> normalized;
  cv::fisheye::undistortPoints(pixels, normalized, K(parameters_),
                               D(parameters_));
  const auto angle = [&](int a, int b) {
    const cv::Vec3d u(normalized[a].x, normalized[a].y, 1.0);
    const cv::Vec3d v(normalized[b].x, normalized[b].y, 1.0);
    return std::acos(
               std::clamp(u.dot(v) / (cv::norm(u) * cv::norm(v)), -1.0, 1.0)) *
           180.0 / std::numbers::pi;
  };
  return {angle(0, 1), angle(2, 3), angle(4, 5)};
}

std::vector<cv::Point3f> BoardCorners(const BoardSpec &board) {
  std::vector<cv::Point3f> corners;
  for (int y = 1; y < board.squares_y; ++y) {
    for (int x = 1; x < board.squares_x; ++x) {
      corners.emplace_back(x * board.square_length, y * board.square_length, 0);
    }
  }
  return corners;
}

std::optional<double> HyperfocalDistance(double focal_length_mm,
                                         double f_number, double pixel_pitch_um,
                                         double blur_px) {
  if (!(focal_length_mm > 0) || !(f_number > 0) || !(pixel_pitch_um > 0) ||
      !(blur_px > 0)) {
    return std::nullopt;
  }
  const double c_mm = blur_px * pixel_pitch_um / 1000.0;
  return (focal_length_mm * focal_length_mm / (f_number * c_mm) +
          focal_length_mm) /
         1000.0;
}

std::optional<FocusRange> InFocus(double focal_length_mm, double f_number,
                                  double pixel_pitch_um, double blur_px,
                                  double focus_m) {
  const std::optional<double> hyperfocal =
      HyperfocalDistance(focal_length_mm, f_number, pixel_pitch_um, blur_px);
  if (!hyperfocal.has_value()) {
    return std::nullopt;
  }
  const double H = *hyperfocal;
  const double infinity = std::numeric_limits<double>::infinity();
  if (!(focus_m > 0)) {
    return FocusRange{.near_m = H, .far_m = infinity, .hyperfocal_m = H};
  }
  const double s = focus_m;
  return FocusRange{.near_m = H * s / (H + s),
                    .far_m = s < H ? H * s / (H - s) : infinity,
                    .hyperfocal_m = H};
}

namespace {
// Each of `points`' depth at (rvec, tvec).
std::vector<double> Depths(const std::vector<cv::Point3f> &points,
                           const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  cv::Matx33d R;
  cv::Rodrigues(rvec, R);
  std::vector<double> depths;
  depths.reserve(points.size());
  for (const cv::Point3f &p : points) {
    depths.push_back((R * cv::Vec3d(p.x, p.y, p.z) + tvec)[2]);
  }
  return depths;
}
}  // namespace

double NearestDistance(const std::vector<cv::Point3f> &points,
                       const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  const std::vector<double> depths = Depths(points, rvec, tvec);
  return depths.empty() ? std::numeric_limits<double>::infinity()
                        : *std::min_element(depths.begin(), depths.end());
}

double FarthestDistance(const std::vector<cv::Point3f> &points,
                        const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
  const std::vector<double> depths = Depths(points, rvec, tvec);
  return depths.empty() ? -std::numeric_limits<double>::infinity()
                        : *std::max_element(depths.begin(), depths.end());
}

double FarthestDistance(const BoardSpec &board, const cv::Vec3d &rvec,
                        const cv::Vec3d &tvec) {
  const std::array<cv::Point3f, 4> outline = BoardOutline(board);
  return FarthestDistance(
      std::vector<cv::Point3f>(outline.begin(), outline.end()), rvec, tvec);
}

double NearestDistance(const BoardSpec &board, const cv::Vec3d &rvec,
                       const cv::Vec3d &tvec) {
  const std::array<cv::Point3f, 4> outline = BoardOutline(board);
  return NearestDistance(
      std::vector<cv::Point3f>(outline.begin(), outline.end()), rvec, tvec);
}

std::array<cv::Point3f, 4> BoardOutline(const BoardSpec &board) {
  const float w = board.squares_x * board.square_length;
  const float h = board.squares_y * board.square_length;
  return {cv::Point3f(0, 0, 0), cv::Point3f(w, 0, 0), cv::Point3f(w, h, 0),
          cv::Point3f(0, h, 0)};
}

double IntersectionOverUnion(const std::array<cv::Point2f, 4> &a,
                             const std::array<cv::Point2f, 4> &b) {
  const std::vector<cv::Point2f> pa(a.begin(), a.end()), pb(b.begin(), b.end());
  std::vector<cv::Point2f> hull_a, hull_b, shared;
  cv::convexHull(pa, hull_a);
  cv::convexHull(pb, hull_b);
  const double intersection =
      cv::intersectConvexConvex(hull_a, hull_b, shared, true);
  const double total =
      cv::contourArea(hull_a) + cv::contourArea(hull_b) - intersection;
  return total > 0 ? std::max(0.0, intersection) / total : 0.0;
}

std::optional<BoardTarget> NextTarget(const LensEstimate &estimate,
                                      const BoardSpec &board,
                                      const std::vector<cv::Point2f> &avoid,
                                      int candidates, std::mt19937 *random,
                                      double min_distance,
                                      double max_distance,
                                      LensEstimate::Objective objective) {
  const cv::Size size = estimate.image_size();
  const CameraLens lens = estimate.lens();
  const LensEstimate::Parameters &p = estimate.parameters();
  const std::vector<cv::Point3f> corners = BoardCorners(board);
  const std::array<cv::Point3f, 4> outline = BoardOutline(board);
  const double board_width = board.squares_x * board.square_length;
  const Eigen::Vector3d centre(board_width / 2,
                               board.squares_y * board.square_length / 2, 0);
  const double margin = 0.02 * size.width;
  std::uniform_real_distribution<double> unit(0, 1);
  const auto in = [&](double lo, double hi) {
    return lo + (hi - lo) * unit(*random);
  };
  const auto inside = [&](const cv::Point2f &q) {
    return q.x > margin && q.y > margin && q.x < size.width - margin &&
           q.y < size.height - margin;
  };

  std::optional<BoardTarget> best;
  for (int i = 0; i < candidates; ++i) {
    const cv::Point2d pixel(in(0.1, 0.9) * size.width,
                            in(0.1, 0.9) * size.height);
    if (std::any_of(avoid.begin(), avoid.end(), [&](const cv::Point2f &a) {
          return cv::norm(cv::Point2d(a) - pixel) < 0.15 * size.width;
        })) {
      continue;
    }
    std::vector<cv::Point2d> normalized;
    cv::fisheye::undistortPoints(std::vector<cv::Point2d>{pixel}, normalized,
                                 lens.camera_matrix, lens.dist_coeffs);
    const Eigen::Vector3d ray =
        Eigen::Vector3d(normalized[0].x, normalized[0].y, 1).normalized();
    // Turned some of the way toward the camera, then tilted: square to the
    // axis, a board far off it is seen nearly edge on, and small.
    const Eigen::Quaterniond toward =
        Eigen::Quaterniond::Identity().slerp(
            in(0, 1), Eigen::Quaterniond::FromTwoVectors(
                          Eigen::Vector3d::UnitZ(), ray));
    const Eigen::Matrix3d R =
        (toward *
         Eigen::AngleAxisd(in(-45, 45) * std::numbers::pi / 180,
                           Eigen::Vector3d::UnitX()) *
         Eigen::AngleAxisd(in(-45, 45) * std::numbers::pi / 180,
                           Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(in(-20, 20) * std::numbers::pi / 180,
                           Eigen::Vector3d::UnitZ()))
            .toRotationMatrix();
    // Facing the camera, not edge on.
    if ((R * Eigen::Vector3d::UnitZ()).dot(ray) <
        std::cos(60.0 * std::numbers::pi / 180)) {
      continue;
    }
    // Where the board's centre is, by its depth (along the camera's axis,
    // which is what focus goes by), along the ray: off axis, a distance
    // along the ray is shallower than it is far.
    const auto at_depth = [&](double depth) -> Eigen::Vector3d {
      return (depth / ray.z()) * ray - R * centre;
    };
    const auto pose = [&](const Eigen::Vector3d &t) {
      const Eigen::AngleAxisd aa(R);
      return std::pair<cv::Vec3d, cv::Vec3d>(
          cv::Vec3d(aa.angle() * aa.axis().x(), aa.angle() * aa.axis().y(),
                    aa.angle() * aa.axis().z()),
          cv::Vec3d(t.x(), t.y(), t.z()));
    };
    // The depths of the board's own corners, from its centre's: the nearest
    // has to be in focus, and the farthest.
    double nearer = 0, farther = 0;
    for (const cv::Point3f &o : outline) {
      const double dz = (R * (Eigen::Vector3d(o.x, o.y, o.z) - centre)).z();
      nearer = std::min(nearer, dz);
      farther = std::max(farther, dz);
    }
    const double nearest_depth = 1.02 * min_distance - nearer;
    const double farthest_depth = 0.98 * max_distance - farther;
    if (nearest_depth > farthest_depth) {
      continue;
    }
    // Deep enough for the board to fill this much of the width, measured
    // where it is (the lens shrinks things away from the middle, and the
    // tilt does), but not so near it's out of focus.
    const double fill = in(0.3, 0.7) * size.width;
    double depth = p[0] * board_width / fill;
    for (int pass = 0; pass < 2; ++pass) {
      const auto [r, t] = pose(at_depth(depth));
      const std::vector<cv::Point2f> drawn = lens.Project(
          std::vector<cv::Point3f>(outline.begin(), outline.end()), r, t);
      // Its width, as if its outline were a rectangle of its shape.
      const double width = std::sqrt(
          cv::contourArea(drawn) * board_width / (centre.y() * 2));
      if (!(width > 0)) break;
      // How big it looks goes as one over how far it is.
      depth *= width / fill;
    }
    if (depth < nearest_depth) {
      depth = nearest_depth * in(1.0, 1.25);
    }
    if (depth > farthest_depth) {
      depth = std::max(nearest_depth, farthest_depth * in(0.6, 0.95));
    }
    const auto [rvec, tvec] = pose(at_depth(depth));
    if (NearestDistance(board, rvec, tvec) < min_distance ||
        FarthestDistance(board, rvec, tvec) > max_distance) {
      continue;
    }
    const std::vector<cv::Point2f> drawn = lens.Project(
        std::vector<cv::Point3f>(outline.begin(), outline.end()), rvec, tvec);
    if (!std::all_of(drawn.begin(), drawn.end(), inside)) {
      continue;
    }
    const double gain = estimate.Gain(corners, rvec, tvec, objective);
    if (!best.has_value() || gain > best->gain) {
      best = BoardTarget{.rvec = rvec,
                         .tvec = tvec,
                         .gain = gain,
                         .outline = {drawn[0], drawn[1], drawn[2], drawn[3]}};
    }
  }
  return best;
}

}  // namespace frc::vision
