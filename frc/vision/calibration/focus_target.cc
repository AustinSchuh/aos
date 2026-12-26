#include "frc/vision/calibration/focus_target.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <complex>
#include <map>
#include <numbers>

#include "absl/log/absl_check.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"
#include "opencv2/aruco.hpp"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"

#include "frc/vision/calibration/board_pose.h"
#include "frc/vision/calibration/letter_pdf.h"
#include "frc/vision/util/charuco_board.h"

namespace frc::vision {
namespace {

using namespace focus_target;

constexpr int kDictionary = cv::aruco::DICT_4X4_50;

// Returns the marker's cells, 6 x 6 including its black border.  255 is white
// and 0 is black.
cv::Mat MarkerCells(int id) {
  const cv::Ptr<cv::aruco::Dictionary> dictionary =
      PredefinedDictionary(kDictionary);
  const cv::Mat bits = cv::aruco::Dictionary::getBitsFromByteList(
      dictionary->bytesList.rowRange(id, id + 1), dictionary->markerSize);
  cv::Mat cells(bits.rows + 2, bits.cols + 2, CV_8UC1, cv::Scalar(0));
  for (int y = 0; y < bits.rows; ++y) {
    for (int x = 0; x < bits.cols; ++x) {
      cells.at<uchar>(y + 1, x + 1) = bits.at<uchar>(y, x) ? 255 : 0;
    }
  }
  return cells;
}

// Returns whether the wedge at `angle` is black.  Every other one is, starting
// from angle 0.
bool InBlackSpoke(double angle) {
  const double wedge = 2 * std::numbers::pi / kSpokes;
  double a = std::fmod(angle, 2 * std::numbers::pi);
  if (a < 0) a += 2 * std::numbers::pi;
  return static_cast<int>(std::floor(a / wedge)) % 2 == 0;
}

// Maps `p` through the homography `H`.
cv::Point2d Apply(const cv::Matx33d &H, cv::Point2d p) {
  const cv::Vec3d q = H * cv::Vec3d(p.x, p.y, 1.0);
  return cv::Point2d(q[0] / q[2], q[1] / q[2]);
}

// Interpolates `gray` at `p`.  The middle of the first pixel is at (0.5, 0.5).
double Bilinear(const cv::Mat &gray, cv::Point2d p) {
  p -= cv::Point2d(0.5, 0.5);
  const int x = static_cast<int>(std::floor(p.x));
  const int y = static_cast<int>(std::floor(p.y));
  const double fx = p.x - x, fy = p.y - y;
  const auto at = [&](int xx, int yy) {
    return static_cast<double>(gray.at<uchar>(yy, xx));
  };
  return (1 - fy) * ((1 - fx) * at(x, y) + fx * at(x + 1, y)) +
         fy * ((1 - fx) * at(x, y + 1) + fx * at(x + 1, y + 1));
}

// Returns whether Bilinear() can interpolate at `p`.
bool Inside(const cv::Mat &gray, cv::Point2d p) {
  return p.x >= 0.5 && p.y >= 0.5 && p.x < gray.cols - 0.5 &&
         p.y < gray.rows - 0.5;
}

// Maps points on the printed sheet to pixels.
//
// A homography maps the flat sheet to a pinhole camera's image.  Then the lens
// model adds the distortion.  The homography is fit to the markers, which are
// next to the star, and it absorbs most of the lens model's error there.
// That's why a guess at the lens works nearly as well as a calibration.
class SheetToImage {
 public:
  // Fits the mapping to points on the sheet, in millimeters, and their pixels
  // in the image.  `lens` must outlive the result.
  static std::optional<SheetToImage> Fit(
      const CameraLens &lens, const std::vector<cv::Point2f> &sheet,
      const std::vector<cv::Point2f> &image) {
    const cv::Mat H = cv::findHomography(sheet, lens.Undistort(image));
    if (H.empty()) return std::nullopt;
    cv::Mat H64, K64;
    H.convertTo(H64, CV_64F);
    lens.camera_matrix.convertTo(K64, CV_64F);
    return SheetToImage(lens, cv::Matx33d(K64.ptr<double>()).inv() *
                                  cv::Matx33d(H64.ptr<double>()));
  }

  std::vector<cv::Point2f> operator()(
      const std::vector<cv::Point2d> &sheet) const {
    std::vector<cv::Point3f> rays;
    rays.reserve(sheet.size());
    for (const cv::Point2d &p : sheet) {
      const cv::Point2d q = Apply(to_ray_, p);
      rays.emplace_back(q.x, q.y, 1.0);
    }
    return lens_->Project(rays, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0));
  }

 private:
  SheetToImage(const CameraLens &lens, const cv::Matx33d &to_ray)
      : lens_(&lens), to_ray_(to_ray) {}

  // The homography from the sheet to rays from the camera, at a depth of 1.
  const CameraLens *lens_;
  cv::Matx33d to_ray_;
};

// Locates the center of the star from the edges of its wedges.
//
// Every edge is on a line through the center.  The image gradient at a pixel on
// the edge is perpendicular to that line.  So with the unit gradient n at the
// pixel p, the center c satisfies
//
//   n . (c - p) = 0
//
// This solves for c by least squares over the pixels, weighted by the square of
// the gradient's magnitude.  The normal equations are
//
//   sum(w n n^T) c = sum(w n n^T p)
//
// `gray` has to be an image where the edges are straight, from FlatStar().
// `seed` is where to start and `radius` is the star's, in pixels.  Returns
// nullopt if the gradients don't determine the center, or if it's too far from
// `seed`.
std::optional<cv::Point2d> RefineCenter(const cv::Mat &gray, cv::Point2d seed,
                                        double radius) {
  cv::Point2d center = seed;
  // The pixels used depend on where the center is, so repeat until it stops
  // moving.
  for (int iteration = 0; iteration < 4; ++iteration) {
    const int half = static_cast<int>(std::ceil(0.9 * radius));
    const cv::Rect roi = cv::Rect(static_cast<int>(center.x) - half,
                                  static_cast<int>(center.y) - half,
                                  2 * half + 1, 2 * half + 1) &
                         cv::Rect(0, 0, gray.cols, gray.rows);
    if (roi.width < 8 || roi.height < 8) return std::nullopt;
    cv::Mat gx, gy;
    cv::Sobel(gray(roi), gx, CV_32F, 1, 0, 3);
    cv::Sobel(gray(roi), gy, CV_32F, 0, 1, 3);
    double max_magnitude = 0;
    for (int y = 0; y < roi.height; ++y) {
      for (int x = 0; x < roi.width; ++x) {
        max_magnitude = std::max(
            max_magnitude, static_cast<double>(std::hypot(gx.at<float>(y, x),
                                                          gy.at<float>(y, x))));
      }
    }
    if (max_magnitude <= 0) return std::nullopt;
    cv::Matx22d A = cv::Matx22d::zeros();
    cv::Vec2d b(0, 0);
    for (int y = 0; y < roi.height; ++y) {
      for (int x = 0; x < roi.width; ++x) {
        const cv::Point2d p(roi.x + x, roi.y + y);
        const double r = cv::norm(p - center);
        // Only use a ring around the center.  The wedges blur together in the
        // middle, and the outer edge of the star is a circle and not a line
        // through the center.
        if (r < 0.3 * radius || r > 0.85 * radius) continue;
        const double g0 = gx.at<float>(y, x), g1 = gy.at<float>(y, x);
        const double magnitude = std::hypot(g0, g1);
        // Skip pixels that aren't on an edge.
        if (magnitude < 0.25 * max_magnitude) continue;
        const cv::Vec2d n(g0 / magnitude, g1 / magnitude);
        const double w = magnitude * magnitude;
        const cv::Matx22d nn =
            cv::Matx22d(n[0] * n[0], n[0] * n[1], n[0] * n[1], n[1] * n[1]) * w;
        A += nn;
        b += nn * cv::Vec2d(p.x, p.y);
      }
    }
    if (cv::determinant(A) <= 1e-9) return std::nullopt;
    const cv::Vec2d c = A.inv() * b;
    const cv::Point2d next(c[0], c[1]);
    const double moved = cv::norm(next - center);
    center = next;
    if (moved < 0.01) break;
  }
  if (cv::norm(center - seed) > 0.3 * radius) return std::nullopt;
  return center;
}

// Returns an image of the star as if the camera faced it squarely, without lens
// distortion.  It's 2 * half + 1 pixels wide, with `star_mm` in the middle.
// `mm_per_px` is the size of a pixel on the sheet.
//
// Resampling blurs the image a little, so only use this to locate the center,
// and not to measure the blur.
cv::Mat FlatStar(const cv::Mat &gray, const SheetToImage &to_image,
                 cv::Point2d star_mm, cv::Point2d mm_per_px, int half) {
  std::vector<cv::Point2d> sheet;
  sheet.reserve((2 * half + 1) * (2 * half + 1));
  for (int y = -half; y <= half; ++y) {
    for (int x = -half; x <= half; ++x) {
      sheet.emplace_back(star_mm.x + x * mm_per_px.x,
                         star_mm.y + y * mm_per_px.y);
    }
  }
  std::vector<cv::Point2f> image = to_image(sheet);
  // cv::remap has the middle of the first pixel at (0, 0).
  for (cv::Point2f &p : image) p -= cv::Point2f(0.5f, 0.5f);
  cv::Mat flat;
  cv::remap(gray, flat,
            cv::Mat(image, /*copyData=*/true).reshape(2, 2 * half + 1),
            cv::noArray(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
  return flat;
}

// Returns the absolute value of ContrastAfterDefocus(), from a table.  The fit
// in MeasureBlur() needs it hundreds of thousands of times.
double AbsContrastAfterDefocus(double cycles_per_disk) {
  constexpr double kStep = 0.002;
  static const std::vector<double> table = [] {
    // The largest blur that's tried is 25 pixels, and the highest frequency in
    // the image is 0.5 cycles per pixel.  That's at most 12.5 cycles per disk,
    // so 20 leaves room.
    std::vector<double> values(static_cast<size_t>(20.0 / kStep));
    for (size_t i = 0; i < values.size(); ++i) {
      values[i] = std::abs(ContrastAfterDefocus(i * kStep));
    }
    return values;
  }();
  const double at = cycles_per_disk / kStep;
  const size_t i = static_cast<size_t>(at);
  if (i + 1 >= table.size()) return table.back();
  return table[i] + (at - i) * (table[i + 1] - table[i]);
}

// Measures the blur, as the diameter of the defocus disk in pixels.
//
// `star_mm` is the center of the star on the sheet.  `printed` is the size the
// sheet printed at, across and down, as a fraction of its design.  `radius_px`
// is the star's radius in the image.
//
// Returns nullopt if the star is too small, too much of it is outside of the
// image, or it has no contrast.
std::optional<double> MeasureBlur(const cv::Mat &gray,
                                  const SheetToImage &to_image,
                                  cv::Point2d star_mm, cv::Point2d printed,
                                  double radius_px) {
  // The wedges get narrower toward the center of the star, so blur removes
  // their contrast there first.  How quickly the contrast falls toward the
  // center gives the size of the blur.
  //
  // Sample the star along rings around its center.  Walking along a ring
  // crosses black and white wedges in turn, which makes a wave with 12 cycles
  // per turn.  The contrast of that wave is modeled as
  //
  //   contrast(ring) = a * |D(b f)| * P(f)
  //
  //   f: the frequency of the wedges on the ring, in cycles per pixel
  //   a: the contrast of the star without any blur
  //   b: the diameter of the defocus disk, in pixels
  //   D: what a disk leaves of the contrast, ContrastAfterDefocus()
  //   P: what the size of the pixels, and interpolating between them, leaves
  //
  // Then find the a and b that match all of the rings best.
  //
  // The rings are circles on the sheet, mapped to the image.  So the samples
  // stay evenly spaced on the wedges, even if the star is tilted or the lens
  // bends it.  But a star like that has narrower wedges in some directions than
  // in others, and the disk is round in the image.  So f is measured separately
  // in 24 sectors of each ring, and D is averaged over them.
  constexpr int kSamples = 480;
  constexpr int kSectors = 24;
  struct Ring {
    // The frequency of the wedges in each sector, in cycles per pixel.
    std::array<double, kSectors> f;
    // The contrast that was measured, as the amplitude of the wave.
    double modulation;
    // The fraction of the contrast left by the pixels, P above.
    double pixels;
  };
  std::vector<Ring> rings;
  // The smallest ring is where the wedges repeat every 2.2 pixels.  Any
  // smaller, and they would be too close to the Nyquist limit of 2 pixels.  The
  // largest is 90% of the star.
  const double inner_px = kSpokes / 2 / 0.45 / (2 * std::numbers::pi);
  const double inner_mm = kStarRadiusMm * inner_px / radius_px;
  const double outer_mm = 0.9 * kStarRadiusMm;
  if (inner_mm >= outer_mm) return std::nullopt;
  constexpr int kRings = 60;
  // Map all of the samples at once, because the lens model is slow one point at
  // a time.
  std::vector<cv::Point2d> sheet;
  sheet.reserve(kRings * kSamples);
  for (int k = 0; k < kRings; ++k) {
    const double rho =
        inner_mm * std::pow(outer_mm / inner_mm, k / (kRings - 1.0));
    for (int j = 0; j < kSamples; ++j) {
      const double theta = 2 * std::numbers::pi * j / kSamples;
      sheet.emplace_back(star_mm.x + rho * std::cos(theta) * printed.x,
                         star_mm.y + rho * std::sin(theta) * printed.y);
    }
  }
  const std::vector<cv::Point2f> samples = to_image(sheet);
  for (int k = 0; k < kRings; ++k) {
    // Measure the wave's amplitude, from its Fourier coefficient at 12 cycles
    // per turn.
    std::complex<double> sum(0, 0);
    bool ok = true;
    for (int j = 0; j < kSamples; ++j) {
      const cv::Point2d p = samples[k * kSamples + j];
      if (!Inside(gray, p)) {
        ok = false;
        break;
      }
      sum +=
          Bilinear(gray, p) *
          std::polar(1.0, -(kSpokes / 2) * 2 * std::numbers::pi * j / kSamples);
    }
    if (!ok) continue;
    Ring ring;
    ring.modulation = 2.0 * std::abs(sum) / kSamples;
    // Measure the wedges' frequency in each sector.  A sector is one wedge
    // wide, which is half of a cycle.  Its width in pixels is measured
    // perpendicular to the edges of the wedge.  They aren't always
    // perpendicular to the ring in the image, so remove the part of the step
    // along the ring that is parallel to the edges.
    const int other = k + 1 < kRings ? k + 1 : k - 1;
    for (int sector = 0; sector < kSectors; ++sector) {
      constexpr int kStep = kSamples / kSectors;
      const int j = sector * kStep;
      const cv::Point2d here = samples[k * kSamples + j];
      const cv::Point2d along =
          cv::Point2d(samples[k * kSamples + (j + kStep / 2) % kSamples]) -
          cv::Point2d(
              samples[k * kSamples + (j + kSamples - kStep / 2) % kSamples]);
      cv::Point2d spoke = cv::Point2d(samples[other * kSamples + j]) - here;
      spoke /= cv::norm(spoke);
      const double across = std::abs(along.cross(spoke));
      ring.f[sector] = (kSpokes / 2.0) / kSectors / across;
    }
    ring.pixels = 0;
    rings.push_back(ring);
  }
  if (rings.size() < 10) return std::nullopt;

  // Returns P(f), what is left of a wave at f cycles per pixel.
  //
  // A pixel averages the light over a square, which leaves sinc(fx) sinc(fy).
  // Interpolating linearly between pixels leaves the square of that.  Together,
  // that is the cube.  The wedges on a ring point every way, so average over
  // the directions.
  const auto sinc = [](double f) {
    const auto one = [](double v) {
      return std::abs(v) < 1e-9
                 ? 1.0
                 : std::sin(std::numbers::pi * v) / (std::numbers::pi * v);
    };
    constexpr int kDirections = 16;
    double total = 0;
    for (int i = 0; i < kDirections; ++i) {
      const double phi = std::numbers::pi / 2 * (i + 0.5) / kDirections;
      total += std::pow(one(f * std::cos(phi)) * one(f * std::sin(phi)), 3);
    }
    return total / kDirections;
  };
  for (Ring &ring : rings) {
    for (const double f : ring.f) ring.pixels += sinc(f) / kSectors;
  }
  // The model above, for a = 1.
  const auto expected = [](const Ring &ring, double b) {
    double total = 0;
    for (const double f : ring.f) total += AbsContrastAfterDefocus(b * f);
    return total / kSectors * ring.pixels;
  };
  // Returns the squared error of the best fit with the diameter `b`.  The model
  // is linear in a, so the best a is sum(g m) / sum(g^2), where g is the model
  // for a = 1 and m is the measured contrast.
  const auto error = [&](double b, double *amplitude) {
    double gm = 0, gg = 0;
    for (const Ring &ring : rings) {
      const double g = expected(ring, b);
      gm += g * ring.modulation;
      gg += g * g;
    }
    const double a = gg > 0 ? gm / gg : 0;
    double e = 0;
    for (const Ring &ring : rings) {
      const double d = ring.modulation - a * expected(ring, b);
      e += d * d;
    }
    if (amplitude) *amplitude = a;
    return e;
  };
  // Try the whole range of diameters, in steps of 0.05 pixels.
  double best_b = 0.0, best_error = error(0.0, nullptr);
  for (double b = 0.05; b <= 25.0; b += 0.05) {
    const double e = error(b, nullptr);
    if (e < best_error) {
      best_error = e;
      best_b = b;
    }
  }
  // Refine the best one with a golden section search.
  double lo = std::max(0.0, best_b - 0.05), hi = best_b + 0.05;
  const double phi = (std::sqrt(5.0) - 1) / 2;
  for (int i = 0; i < 30; ++i) {
    const double m1 = hi - phi * (hi - lo), m2 = lo + phi * (hi - lo);
    if (error(m1, nullptr) < error(m2, nullptr)) {
      hi = m2;
    } else {
      lo = m1;
    }
  }
  double amplitude = 0;
  error((lo + hi) / 2, &amplitude);
  if (amplitude <= 0) return std::nullopt;
  return (lo + hi) / 2;
}

}  // namespace

std::optional<uint8_t> FocusTargetShade(int sheet, double x_mm, double y_mm) {
  if (x_mm < 0 || y_mm < 0 || x_mm >= kSheetWidthMm || y_mm >= kSheetHeightMm) {
    return std::nullopt;
  }
  // The markers' cells don't change, so only make them once.
  static const std::array<cv::Mat, 2 * kSheets> cells = [] {
    std::array<cv::Mat, 2 * kSheets> all;
    for (int id = 0; id < 2 * kSheets; ++id) all[id] = MarkerCells(id);
    return all;
  }();
  for (int k = 0; k < 2; ++k) {
    const double u = (x_mm - kMarkerXMm[k]) / kMarkerMm;
    const double v = (y_mm - kMarkerYMm) / kMarkerMm;
    if (u >= 0 && u < 1 && v >= 0 && v < 1) {
      const cv::Mat &c = cells[2 * sheet + k];
      return c.at<uchar>(static_cast<int>(v * c.rows),
                         static_cast<int>(u * c.cols));
    }
  }
  const double dx = x_mm - kStarXMm, dy = y_mm - kStarYMm;
  if (std::hypot(dx, dy) <= kStarRadiusMm && InBlackSpoke(std::atan2(dy, dx))) {
    return 0;
  }
  return 255;
}

double ContrastAfterDefocus(double cycles_per_disk) {
  const double x = std::numbers::pi * cycles_per_disk;
  if (std::abs(x) < 1e-9) return 1.0;
  return 2.0 * std::cyl_bessel_j(1.0, std::abs(x)) / std::abs(x);
}

namespace {

// Draws one sheet.
LetterPdf FocusTargetPage(int sheet) {
  ABSL_CHECK(sheet >= 0 && sheet < kSheets) << sheet;
  LetterPdf page;
  for (int k = 0; k < 2; ++k) {
    const cv::Mat cells = MarkerCells(2 * sheet + k);
    const double cell = kMarkerMm / cells.cols;
    page.Gray(0);
    page.Rect(kMarkerXMm[k], kMarkerYMm, kMarkerMm, kMarkerMm);
    page.Gray(1);
    for (int y = 0; y < cells.rows; ++y) {
      for (int x = 0; x < cells.cols; ++x) {
        if (cells.at<uchar>(y, x) == 0) continue;
        page.Rect(kMarkerXMm[k] + x * cell, kMarkerYMm + y * cell, cell + 0.01,
                  cell + 0.01);
      }
    }
  }
  // Draw the star's black wedges.  Each arc is approximated by a cubic Bezier
  // curve.
  page.Gray(0);
  const double span = 2 * std::numbers::pi / kSpokes;
  const double handle = 4.0 / 3.0 * std::tan(span / 4) * kStarRadiusMm;
  for (int i = 0; i < kSpokes; i += 2) {
    const double a0 = span * i, a1 = span * (i + 1);
    const double x0 = kStarXMm + kStarRadiusMm * std::cos(a0);
    const double y0 = kStarYMm + kStarRadiusMm * std::sin(a0);
    const double x1 = kStarXMm + kStarRadiusMm * std::cos(a1);
    const double y1 = kStarYMm + kStarRadiusMm * std::sin(a1);
    page.Append(
        absl::StrFormat("%.4f %.4f m %.4f %.4f l %.4f %.4f %.4f %.4f %.4f "
                        "%.4f c h f\n",
                        kStarXMm, kStarYMm, x0, y0, x0 - handle * std::sin(a0),
                        y0 + handle * std::cos(a0), x1 + handle * std::sin(a1),
                        y1 - handle * std::cos(a1), x1, y1));
  }
  // Draw the measuring marks, with a thin tick at each end.
  const double ax0 = kStarXMm - kMarkMm / 2, ax1 = kStarXMm + kMarkMm / 2;
  const double by0 = kStarYMm - kMarkMm / 2, by1 = kStarYMm + kMarkMm / 2;
  page.Append(absl::StrFormat(
      "0 G 0.2 w\n%.2f 91 m %.2f 91 l S\n%.2f 88.5 m %.2f "
      "93.5 l S\n%.2f 88.5 m %.2f 93.5 l S\n16 %.2f m 16 %.2f "
      "l S\n13.5 %.2f m 18.5 %.2f l S\n13.5 %.2f m 18.5 %.2f "
      "l S\n",
      ax0, ax1, ax0, ax0, ax1, ax1, by0, by1, by0, by0, by1, by1));
  const std::string a = "A: 150.0 mm, tick center to tick center";
  page.Text("F1", 2.6, kStarXMm - HelveticaEms(a) * 2.6 / 2, 95, a);
  const std::string b = "B: 150.0 mm, tick center to tick center";
  page.Text("F1", 2.6, 12, kStarYMm + HelveticaEms(b) * 2.6 / 2, b,
            /*up=*/true);
  page.Text(
      "F2", 3.4, 14, 253,
      absl::StrFormat("Focus target %d of %d: vision page, Focus tab. Markers "
                      "4x4_50 ids %d, %d. %d spokes.",
                      sheet + 1, kSheets, 2 * sheet, 2 * sheet + 1, kSpokes));
  page.Text(
      "F1", 3, 14, 258.5,
      "1. Print on US Letter at Actual size (100%). Fit to page shrinks it.");
  page.Text(
      "F1", 3, 14, 263,
      "2. Measure A and B from the center of one tick to the center of the "
      "other, and enter both on the page.");
  page.Text(
      "F1", 3, 14, 267.5,
      "3. Mount it flat on foam board or stiff card. Don't fold or bend it.");
  page.Text("F1", 3, 14, 272,
            "4. Light it evenly, with no glare on the black.");
  return page;
}

}  // namespace

std::string FocusTargetsPdf() {
  std::vector<LetterPdf> pages;
  for (int sheet = 0; sheet < kSheets; ++sheet) {
    pages.push_back(FocusTargetPage(sheet));
  }
  return LetterPdf::Pdf(pages);
}

cv::Mat RenderFocusTarget(int sheet, double pixels_per_mm) {
  ABSL_CHECK(sheet >= 0 && sheet < kSheets) << sheet;
  const int width = static_cast<int>(std::round(kSheetWidthMm * pixels_per_mm));
  const int height =
      static_cast<int>(std::round(kSheetHeightMm * pixels_per_mm));
  cv::Mat image(height, width, CV_8UC1, cv::Scalar(255));
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      // Use the color at the middle of the pixel.
      image.at<uchar>(y, x) = FocusTargetShade(sheet, (x + 0.5) / pixels_per_mm,
                                               (y + 0.5) / pixels_per_mm)
                                  .value_or(255);
    }
  }
  return image;
}

std::vector<FocusTargetMeasurement> MeasureFocusTargets(const cv::Mat &gray,
                                                        const CameraLens &lens,
                                                        PrintScale scale) {
  const cv::Ptr<cv::aruco::Dictionary> dictionary =
      PredefinedDictionary(kDictionary);
  cv::Ptr<cv::aruco::DetectorParameters> parameters =
      cv::makePtr<cv::aruco::DetectorParameters>();
  // AprilTag's edge fitting finds the most accurate corners.  With it, a sheet
  // that faces the camera squarely measures within about 2 degrees of square,
  // and 4 at worst.  With sub-pixel refinement, it can be off by up to 10.
  //
  // In OpenCV 4.6, these corners are also measured from the upper left corner
  // of the first pixel, like the rest of our coordinates.  The other refinement
  // methods measure from the middle of it.
  parameters->cornerRefinementMethod = cv::aruco::CORNER_REFINE_APRILTAG;
  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  cv::aruco::detectMarkers(gray, dictionary, corners, ids, parameters);

  // Collect the marker corners for each sheet.  sheet_mm is where they are on
  // the sheet as printed, and image is where they are in the image.
  struct Found {
    std::vector<cv::Point2f> sheet_mm;
    std::vector<cv::Point2f> image;
    int markers = 0;
  };
  std::map<int, Found> sheets;
  for (size_t i = 0; i < ids.size(); ++i) {
    if (ids[i] < 0 || ids[i] >= 2 * kSheets) continue;
    Found &found = sheets[ids[i] / 2];
    const int k = ids[i] % 2;
    const double x = kMarkerXMm[k], y = kMarkerYMm;
    // ArUco orders the corners clockwise from the top left.
    const std::array<cv::Point2d, 4> on_sheet = {
        cv::Point2d(x, y), cv::Point2d(x + kMarkerMm, y),
        cv::Point2d(x + kMarkerMm, y + kMarkerMm),
        cv::Point2d(x, y + kMarkerMm)};
    for (int c = 0; c < 4; ++c) {
      found.sheet_mm.emplace_back(on_sheet[c].x * scale.across,
                                  on_sheet[c].y * scale.down);
      found.image.push_back(corners[i][c]);
    }
    ++found.markers;
  }

  std::vector<FocusTargetMeasurement> measurements;
  for (const auto &[sheet, found] : sheets) {
    FocusTargetMeasurement m;
    m.sheet = sheet;
    m.markers = found.markers;
    const std::optional<SheetToImage> to_image =
        SheetToImage::Fit(lens, found.sheet_mm, found.image);
    if (!to_image.has_value()) continue;
    const cv::Point2d printed(scale.across, scale.down);
    const cv::Point2d star_mm(kStarXMm * scale.across, kStarYMm * scale.down);
    // Find the star's mean radius in the image, from 8 points around its rim.
    std::vector<cv::Point2d> rim = {star_mm};
    for (int i = 0; i < 8; ++i) {
      const double a = i * std::numbers::pi / 4;
      rim.emplace_back(star_mm.x + kStarRadiusMm * std::cos(a) * printed.x,
                       star_mm.y + kStarRadiusMm * std::sin(a) * printed.y);
    }
    const std::vector<cv::Point2f> rim_px = (*to_image)(rim);
    double radius = 0;
    for (int i = 1; i <= 8; ++i) {
      radius += cv::norm(rim_px[i] - rim_px[0]) / 8;
    }
    if (radius < 10) continue;
    // The markers are next to the star, so they only give a rough position for
    // its center.  Refine it with the star itself, in an image without tilt or
    // distortion.
    const int half = static_cast<int>(std::ceil(1.2 * radius));
    const cv::Point2d mm_per_px = printed * (kStarRadiusMm / radius);
    const std::optional<cv::Point2d> flat_center =
        RefineCenter(FlatStar(gray, *to_image, star_mm, mm_per_px, half),
                     cv::Point2d(half, half), radius);
    if (!flat_center.has_value()) continue;
    const cv::Point2d center_mm(
        star_mm.x + (flat_center->x - half) * mm_per_px.x,
        star_mm.y + (flat_center->y - half) * mm_per_px.y);
    m.center = (*to_image)({center_mm})[0];
    m.radius_px = radius;
    m.blur_px = MeasureBlur(gray, *to_image, center_mm, printed, radius);
    std::vector<cv::Point2d> outline;
    for (int c = 0; c < 4; ++c) {
      outline.emplace_back((c == 1 || c == 2 ? kSheetWidthMm : 0) * printed.x,
                           (c >= 2 ? kSheetHeightMm : 0) * printed.y);
    }
    // Map the corners of the sheet to the image.
    const std::vector<cv::Point2f> outline_px = (*to_image)(outline);
    std::copy(outline_px.begin(), outline_px.end(), m.outline.begin());

    // Find the pose of the sheet from its markers.
    std::vector<cv::Point3f> object;
    for (const cv::Point2f &p : found.sheet_mm) {
      object.emplace_back(p.x / 1000.0, p.y / 1000.0, 0.0);
    }
    cv::Vec3d rvec, tvec;
    if (lens.SolvePnP(
            object, found.image, rvec, tvec,
            found.markers == 1 ? cv::SOLVEPNP_IPPE : cv::SOLVEPNP_ITERATIVE)) {
      const Eigen::Matrix3d R = RotationMatrix(rvec);
      const Eigen::Vector3d star =
          R * Eigen::Vector3d(star_mm.x / 1000.0, star_mm.y / 1000.0, 0.0) +
          ToEigen(tvec);
      m.distance_m = star.z();
      // Find the tilt from the sheet's normal, in the camera's frame.  It
      // points into the sheet, away from the camera.  This compares it to the
      // camera's axis, and not to the direction to the sheet, so sheets on a
      // flat wall read the same everywhere in the image.
      //
      // The normal is Ry(yaw) * Rx(pitch) * z, because the roll doesn't move
      // it.  That's (sin(yaw) cos(pitch), -sin(pitch), cos(yaw) cos(pitch)).
      const Eigen::Vector3d normal = R.col(2);
      m.tilt_deg = std::acos(std::clamp(std::abs(normal[2]), 0.0, 1.0)) *
                   180.0 / std::numbers::pi;
      m.yaw_deg = std::atan2(normal[0], normal[2]) * 180.0 / std::numbers::pi;
      m.pitch_deg = std::atan2(-normal[1], std::hypot(normal[0], normal[2])) *
                    180.0 / std::numbers::pi;
    }
    measurements.push_back(m);
  }
  return measurements;
}

}  // namespace frc::vision
