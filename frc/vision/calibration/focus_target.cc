#include "frc/vision/calibration/focus_target.h"

#include <algorithm>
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

namespace frc::vision {
namespace {

using namespace focus_target;

constexpr int kDictionary = cv::aruco::DICT_4X4_50;

// The marker's bits, 6 x 6 with its black border: 255 white, 0 black.
cv::Mat MarkerCells(int id) {
#if CV_VERSION_MINOR >= 9
  const cv::aruco::Dictionary dictionary =
      cv::aruco::getPredefinedDictionary(kDictionary);
  const cv::Mat bits = cv::aruco::Dictionary::getBitsFromByteList(
      dictionary.bytesList.rowRange(id, id + 1), dictionary.markerSize);
#else
  const cv::Ptr<cv::aruco::Dictionary> dictionary =
      cv::aruco::getPredefinedDictionary(kDictionary);
  const cv::Mat bits = cv::aruco::Dictionary::getBitsFromByteList(
      dictionary->bytesList.rowRange(id, id + 1), dictionary->markerSize);
#endif
  cv::Mat cells(bits.rows + 2, bits.cols + 2, CV_8UC1, cv::Scalar(0));
  for (int y = 0; y < bits.rows; ++y) {
    for (int x = 0; x < bits.cols; ++x) {
      cells.at<uchar>(y + 1, x + 1) = bits.at<uchar>(y, x) ? 255 : 0;
    }
  }
  return cells;
}

// The black spokes: every other wedge, starting at angle 0.
bool InBlackSpoke(double angle) {
  const double wedge = 2 * std::numbers::pi / kSpokes;
  double a = std::fmod(angle, 2 * std::numbers::pi);
  if (a < 0) a += 2 * std::numbers::pi;
  return static_cast<int>(std::floor(a / wedge)) % 2 == 0;
}

cv::Point2d Apply(const cv::Matx33d &H, cv::Point2d p) {
  const cv::Vec3d q = H * cv::Vec3d(p.x, p.y, 1.0);
  return cv::Point2d(q[0] / q[2], q[1] / q[2]);
}

double Bilinear(const cv::Mat &gray, cv::Point2d p) {
  const int x = static_cast<int>(std::floor(p.x));
  const int y = static_cast<int>(std::floor(p.y));
  const double fx = p.x - x, fy = p.y - y;
  const auto at = [&](int xx, int yy) {
    return static_cast<double>(gray.at<uchar>(yy, xx));
  };
  return (1 - fy) * ((1 - fx) * at(x, y) + fx * at(x + 1, y)) +
         fy * ((1 - fx) * at(x, y + 1) + fx * at(x + 1, y + 1));
}

bool Inside(const cv::Mat &gray, cv::Point2d p) {
  return p.x >= 0 && p.y >= 0 && p.x < gray.cols - 1 && p.y < gray.rows - 1;
}

// The star's centre, from its spokes: every spoke edge lies on a line through
// the centre, perpendicular to its gradient, so the centre is where those
// lines meet, by least squares, weighted by the gradients' strength.  Only an
// annulus is used: the middle is blurred together, and the rim's edge is a
// circle, not a spoke.  Perspective keeps lines straight and meeting at one
// point, so it holds for a tilted sheet.
std::optional<cv::Point2d> RefineCentre(const cv::Mat &gray, cv::Point2d seed,
                                        double radius) {
  cv::Point2d centre = seed;
  for (int iteration = 0; iteration < 4; ++iteration) {
    const int half = static_cast<int>(std::ceil(0.9 * radius));
    const cv::Rect roi = cv::Rect(static_cast<int>(centre.x) - half,
                                  static_cast<int>(centre.y) - half,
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
        const double r = cv::norm(p - centre);
        if (r < 0.3 * radius || r > 0.85 * radius) continue;
        const double g0 = gx.at<float>(y, x), g1 = gy.at<float>(y, x);
        const double magnitude = std::hypot(g0, g1);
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
    const double moved = cv::norm(next - centre);
    centre = next;
    if (moved < 0.01) break;
  }
  if (cv::norm(centre - seed) > 0.3 * radius) return std::nullopt;
  return centre;
}

// The blur, from rings of the star: each ring's contrast at the spokes'
// frequency, against that frequency in cycles per pixel, fitted with a
// defocus disk of diameter b, times the pixels' own averaging (a sinc), and
// an amplitude.  Rings are sampled evenly in angle on the sheet, through
// `H` (sheet millimeters to image pixels), so a tilted star's unevenly spaced
// spokes are followed.
std::optional<double> MeasureBlur(const cv::Mat &gray, const cv::Matx33d &H,
                                  cv::Point2d star_mm, double radius_px) {
  constexpr int kSamples = 480;
  struct Ring {
    double f;
    double modulation;
  };
  std::vector<Ring> rings;
  // From where the spokes repeat every 2.2 pixels (under Nyquist), out to
  // 90% of the star.
  const double inner_px = kSpokes / 2 / 0.45 / (2 * std::numbers::pi);
  const double inner_mm = kStarRadiusMm * inner_px / radius_px;
  const double outer_mm = 0.9 * kStarRadiusMm;
  if (inner_mm >= outer_mm) return std::nullopt;
  constexpr int kRings = 60;
  for (int k = 0; k < kRings; ++k) {
    const double rho =
        inner_mm * std::pow(outer_mm / inner_mm, k / (kRings - 1.0));
    std::complex<double> sum(0, 0);
    double perimeter = 0;
    cv::Point2d first, last;
    bool ok = true;
    for (int j = 0; j < kSamples; ++j) {
      const double theta = 2 * std::numbers::pi * j / kSamples;
      const cv::Point2d p = Apply(
          H, star_mm + rho * cv::Point2d(std::cos(theta), std::sin(theta)));
      if (!Inside(gray, p)) {
        ok = false;
        break;
      }
      sum += Bilinear(gray, p) * std::polar(1.0, -(kSpokes / 2) * theta);
      if (j > 0)
        perimeter += cv::norm(p - last);
      else
        first = p;
      last = p;
    }
    if (!ok) continue;
    perimeter += cv::norm(first - last);
    rings.push_back({.f = (kSpokes / 2) / perimeter,
                     .modulation = 2.0 * std::abs(sum) / kSamples});
  }
  if (rings.size() < 10) return std::nullopt;

  // What the pixels' averaging and the bilinear sampling of the rings leave of
  // a frequency, f cycles per pixel, whatever the lens: sinc(fx) sinc(fy) for
  // the pixels, squared again for the sampling, averaged over the ring's
  // directions.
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
  // For each b, the best amplitude in closed form, and its squared error.
  const auto error = [&](double b, double *amplitude) {
    double gm = 0, gg = 0;
    for (const Ring &ring : rings) {
      const double g = std::abs(DiskTransfer(b * ring.f)) * sinc(ring.f);
      gm += g * ring.modulation;
      gg += g * g;
    }
    const double a = gg > 0 ? gm / gg : 0;
    double e = 0;
    for (const Ring &ring : rings) {
      const double d = ring.modulation -
                       a * std::abs(DiskTransfer(b * ring.f)) * sinc(ring.f);
      e += d * d;
    }
    if (amplitude) *amplitude = a;
    return e;
  };
  double best_b = 0.0, best_error = error(0.0, nullptr);
  for (double b = 0.05; b <= 25.0; b += 0.05) {
    const double e = error(b, nullptr);
    if (e < best_error) {
      best_error = e;
      best_b = b;
    }
  }
  // Polished by golden section.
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

double DiskTransfer(double f) {
  const double x = std::numbers::pi * f;
  if (std::abs(x) < 1e-9) return 1.0;
  return 2.0 * std::cyl_bessel_j(1.0, std::abs(x)) / std::abs(x);
}

std::string FocusTargetSvg(int sheet) {
  ABSL_CHECK(sheet >= 0 && sheet < kSheets) << sheet;
  std::string svg = absl::StrFormat(
      "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%.1fmm\" "
      "height=\"%.1fmm\" viewBox=\"0 0 %.1f %.1f\">\n"
      "<rect width=\"%.1f\" height=\"%.1f\" fill=\"#fff\"/>\n",
      kSheetWidthMm, kSheetHeightMm, kSheetWidthMm, kSheetHeightMm,
      kSheetWidthMm, kSheetHeightMm);
  for (int k = 0; k < 2; ++k) {
    const cv::Mat cells = MarkerCells(2 * sheet + k);
    const double cell = kMarkerMm / cells.cols;
    absl::StrAppend(
        &svg, absl::StrFormat("<rect x=\"%.3f\" y=\"%.3f\" width=\"%.3f\" "
                              "height=\"%.3f\" fill=\"#000\"/>\n",
                              kMarkerXMm[k], kMarkerYMm, kMarkerMm, kMarkerMm));
    for (int y = 0; y < cells.rows; ++y) {
      for (int x = 0; x < cells.cols; ++x) {
        if (cells.at<uchar>(y, x) == 0) continue;
        // A hair over a cell, so neighbouring white cells don't print a seam.
        absl::StrAppend(
            &svg,
            absl::StrFormat("<rect x=\"%.3f\" y=\"%.3f\" width=\"%.3f\" "
                            "height=\"%.3f\" fill=\"#fff\"/>\n",
                            kMarkerXMm[k] + x * cell, kMarkerYMm + y * cell,
                            cell + 0.01, cell + 0.01));
      }
    }
  }
  for (int i = 0; i < kSpokes; i += 2) {
    const double a0 = 2 * std::numbers::pi * i / kSpokes;
    const double a1 = 2 * std::numbers::pi * (i + 1) / kSpokes;
    absl::StrAppend(
        &svg, absl::StrFormat(
                  "<path d=\"M%.3f %.3f L%.3f %.3f A%.1f %.1f 0 0 1 "
                  "%.3f %.3f Z\" fill=\"#000\"/>\n",
                  kStarXMm, kStarYMm, kStarXMm + kStarRadiusMm * std::cos(a0),
                  kStarYMm + kStarRadiusMm * std::sin(a0), kStarRadiusMm,
                  kStarRadiusMm, kStarXMm + kStarRadiusMm * std::cos(a1),
                  kStarYMm + kStarRadiusMm * std::sin(a1)));
  }
  // The measuring marks, between fine ticks.
  const double ax0 = kStarXMm - kMarkMm / 2, ax1 = kStarXMm + kMarkMm / 2;
  const double by0 = kStarYMm - kMarkMm / 2, by1 = kStarYMm + kMarkMm / 2;
  absl::StrAppend(
      &svg, absl::StrFormat(
                "<g stroke=\"#000\" stroke-width=\"0.2\">"
                "<line x1=\"%.2f\" y1=\"91\" x2=\"%.2f\" y2=\"91\"/>"
                "<line x1=\"%.2f\" y1=\"88.5\" x2=\"%.2f\" y2=\"93.5\"/>"
                "<line x1=\"%.2f\" y1=\"88.5\" x2=\"%.2f\" y2=\"93.5\"/>"
                "<line x1=\"16\" y1=\"%.2f\" x2=\"16\" y2=\"%.2f\"/>"
                "<line x1=\"13.5\" y1=\"%.2f\" x2=\"18.5\" y2=\"%.2f\"/>"
                "<line x1=\"13.5\" y1=\"%.2f\" x2=\"18.5\" y2=\"%.2f\"/></g>\n",
                ax0, ax1, ax0, ax0, ax1, ax1, by0, by1, by0, by0, by1, by1));
  absl::StrAppend(
      &svg, "<g font-family=\"Helvetica, Arial, sans-serif\" fill=\"#000\">\n",
      absl::StrFormat("<text x=\"%.2f\" y=\"95\" font-size=\"2.6\" "
                      "text-anchor=\"middle\">A: 150.0 mm between the "
                      "ticks</text>\n",
                      kStarXMm),
      absl::StrFormat(
          "<text x=\"12\" y=\"%.2f\" font-size=\"2.6\" "
          "text-anchor=\"middle\" transform=\"rotate(-90 12 "
          "%.2f)\">B: 150.0 mm, tick centre to tick centre</text>\n",
          kStarYMm, kStarYMm),
      absl::StrFormat("<text x=\"14\" y=\"253\" font-size=\"3.4\" "
                      "font-weight=\"bold\">Focus target %d of %d: vision "
                      "page, Focus tab. Markers 4x4_50 ids %d, %d. %d "
                      "spokes.</text>\n",
                      sheet + 1, kSheets, 2 * sheet, 2 * sheet + 1, kSpokes),
      "<text x=\"14\" y=\"258.5\" font-size=\"3\">1. Print on US Letter at "
      "Actual size (100%). Fit to page shrinks it.</text>\n"
      "<text x=\"14\" y=\"263\" font-size=\"3\">2. Measure A and B from the "
      "centre of one tick to the centre of the other, and enter both on the "
      "page.</text>\n"
      "<text x=\"14\" y=\"267.5\" font-size=\"3\">3. Mount it flat on foam "
      "board or stiff card. Don't fold or bend it.</text>\n"
      "<text x=\"14\" y=\"272\" font-size=\"3\">4. Light it evenly, with no "
      "glare on the black.</text>\n</g>\n</svg>\n");
  return svg;
}

namespace {

// Escapes a string for a PDF literal string.
std::string PdfString(std::string_view text) {
  std::string out;
  for (char c : text) {
    if (c == '(' || c == ')' || c == '\\') out.push_back('\\');
    out.push_back(c);
  }
  return out;
}

// Roughly how wide `text` is in Helvetica, in ems: for centering.
double HelveticaEms(std::string_view text) {
  double ems = 0;
  for (char c : text) {
    ems += c == ' '                                      ? 0.278
           : (c == '.' || c == ',' || c == ':')          ? 0.278
           : std::isdigit(static_cast<unsigned char>(c)) ? 0.556
           : std::isupper(static_cast<unsigned char>(c)) ? 0.667
                                                         : 0.5;
  }
  return ems;
}

}  // namespace

std::string FocusTargetPdf(int sheet) {
  ABSL_CHECK(sheet >= 0 && sheet < kSheets) << sheet;
  // Drawn in millimeters from the top left, as the SVG is: the page is
  // 612 x 792 points, 72 to the inch.
  constexpr double kPointsPerMm = 72.0 / 25.4;
  std::string content =
      absl::StrFormat("%.6f 0 0 %.6f 0 %.4f cm\n", kPointsPerMm, -kPointsPerMm,
                      kSheetHeightMm * kPointsPerMm);
  const auto rect = [&](double x, double y, double w, double h) {
    absl::StrAppend(&content,
                    absl::StrFormat("%.3f %.3f %.3f %.3f re f\n", x, y, w, h));
  };
  for (int k = 0; k < 2; ++k) {
    const cv::Mat cells = MarkerCells(2 * sheet + k);
    const double cell = kMarkerMm / cells.cols;
    absl::StrAppend(&content, "0 g\n");
    rect(kMarkerXMm[k], kMarkerYMm, kMarkerMm, kMarkerMm);
    absl::StrAppend(&content, "1 g\n");
    for (int y = 0; y < cells.rows; ++y) {
      for (int x = 0; x < cells.cols; ++x) {
        if (cells.at<uchar>(y, x) == 0) continue;
        rect(kMarkerXMm[k] + x * cell, kMarkerYMm + y * cell, cell + 0.01,
             cell + 0.01);
      }
    }
  }
  // The star's black wedges, each arc a cubic Bezier.
  absl::StrAppend(&content, "0 g\n");
  const double span = 2 * std::numbers::pi / kSpokes;
  const double handle = 4.0 / 3.0 * std::tan(span / 4) * kStarRadiusMm;
  for (int i = 0; i < kSpokes; i += 2) {
    const double a0 = span * i, a1 = span * (i + 1);
    const double x0 = kStarXMm + kStarRadiusMm * std::cos(a0);
    const double y0 = kStarYMm + kStarRadiusMm * std::sin(a0);
    const double x1 = kStarXMm + kStarRadiusMm * std::cos(a1);
    const double y1 = kStarYMm + kStarRadiusMm * std::sin(a1);
    absl::StrAppend(
        &content,
        absl::StrFormat("%.4f %.4f m %.4f %.4f l %.4f %.4f %.4f %.4f %.4f "
                        "%.4f c h f\n",
                        kStarXMm, kStarYMm, x0, y0, x0 - handle * std::sin(a0),
                        y0 + handle * std::cos(a0), x1 + handle * std::sin(a1),
                        y1 - handle * std::cos(a1), x1, y1));
  }
  // The measuring marks, between fine ticks.
  const double ax0 = kStarXMm - kMarkMm / 2, ax1 = kStarXMm + kMarkMm / 2;
  const double by0 = kStarYMm - kMarkMm / 2, by1 = kStarYMm + kMarkMm / 2;
  absl::StrAppend(
      &content,
      absl::StrFormat("0 G 0.2 w\n%.2f 91 m %.2f 91 l S\n%.2f 88.5 m %.2f "
                      "93.5 l S\n%.2f 88.5 m %.2f 93.5 l S\n16 %.2f m 16 %.2f "
                      "l S\n13.5 %.2f m 18.5 %.2f l S\n13.5 %.2f m 18.5 %.2f "
                      "l S\n",
                      ax0, ax1, ax0, ax0, ax1, ax1, by0, by1, by0, by0, by1,
                      by1));
  // Text, unflipped: the text matrix undoes the page's y flip.
  const auto text = [&](std::string_view font, double size, double x, double y,
                        std::string_view words, bool up = false) {
    absl::StrAppend(
        &content, absl::StrFormat("BT /%s %.2f Tf %s %.3f %.3f Tm (%s) Tj ET\n",
                                  font, size, up ? "0 -1 -1 0" : "1 0 0 -1", x,
                                  y, PdfString(words)));
  };
  const std::string a = "A: 150.0 mm, tick centre to tick centre";
  text("F1", 2.6, kStarXMm - HelveticaEms(a) * 2.6 / 2, 95, a);
  const std::string b = "B: 150.0 mm, tick centre to tick centre";
  text("F1", 2.6, 12, kStarYMm + HelveticaEms(b) * 2.6 / 2, b,
       /*up=*/true);
  text("F2", 3.4, 14, 253,
       absl::StrFormat("Focus target %d of %d: vision page, Focus tab. Markers "
                       "4x4_50 ids %d, %d. %d spokes.",
                       sheet + 1, kSheets, 2 * sheet, 2 * sheet + 1, kSpokes));
  text("F1", 3, 14, 258.5,
       "1. Print on US Letter at Actual size (100%). Fit to page shrinks it.");
  text("F1", 3, 14, 263,
       "2. Measure A and B from the centre of one tick to the centre of the "
       "other, and enter both on the page.");
  text("F1", 3, 14, 267.5,
       "3. Mount it flat on foam board or stiff card. Don't fold or bend it.");
  text("F1", 3, 14, 272, "4. Light it evenly, with no glare on the black.");

  // The file: its objects, then where each starts.
  std::vector<std::string> objects = {
      "<< /Type /Catalog /Pages 2 0 R >>",
      "<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
      "<< /Type /Page /Parent 2 0 R /MediaBox [0 0 612 792] /Contents 4 0 R "
      "/Resources << /Font << /F1 5 0 R /F2 6 0 R >> >> >>",
      absl::StrCat("<< /Length ", content.size(), " >>\nstream\n", content,
                   "endstream"),
      "<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>",
      "<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold >>",
  };
  std::string pdf = "%PDF-1.4\n";
  std::vector<size_t> offsets;
  for (size_t i = 0; i < objects.size(); ++i) {
    offsets.push_back(pdf.size());
    absl::StrAppend(&pdf, i + 1, " 0 obj\n", objects[i], "\nendobj\n");
  }
  const size_t xref = pdf.size();
  absl::StrAppend(&pdf, "xref\n0 ", objects.size() + 1,
                  "\n0000000000 65535 f \n");
  for (size_t offset : offsets) {
    absl::StrAppend(&pdf, absl::StrFormat("%010d 00000 n \n", offset));
  }
  absl::StrAppend(&pdf, "trailer\n<< /Size ", objects.size() + 1,
                  " /Root 1 0 R >>\nstartxref\n", xref, "\n%%EOF\n");
  return pdf;
}

cv::Mat RenderFocusTarget(int sheet, double pixels_per_mm) {
  ABSL_CHECK(sheet >= 0 && sheet < kSheets) << sheet;
  const int width = static_cast<int>(std::round(kSheetWidthMm * pixels_per_mm));
  const int height =
      static_cast<int>(std::round(kSheetHeightMm * pixels_per_mm));
  cv::Mat image(height, width, CV_8UC1, cv::Scalar(255));
  for (int k = 0; k < 2; ++k) {
    const cv::Mat cells = MarkerCells(2 * sheet + k);
    const double cell = kMarkerMm / cells.cols * pixels_per_mm;
    for (int y = 0; y < cells.rows; ++y) {
      for (int x = 0; x < cells.cols; ++x) {
        const cv::Point2d corner(kMarkerXMm[k] * pixels_per_mm + x * cell,
                                 kMarkerYMm * pixels_per_mm + y * cell);
        cv::rectangle(
            image,
            cv::Rect(cv::Point(std::lround(corner.x), std::lround(corner.y)),
                     cv::Point(std::lround(corner.x + cell),
                               std::lround(corner.y + cell))),
            cv::Scalar(cells.at<uchar>(y, x)), cv::FILLED);
      }
    }
  }
  const cv::Point2d centre(kStarXMm * pixels_per_mm, kStarYMm * pixels_per_mm);
  const double radius = kStarRadiusMm * pixels_per_mm;
  for (int y = std::max(0, static_cast<int>(centre.y - radius) - 1);
       y <= std::min(height - 1, static_cast<int>(centre.y + radius) + 1);
       ++y) {
    for (int x = std::max(0, static_cast<int>(centre.x - radius) - 1);
         x <= std::min(width - 1, static_cast<int>(centre.x + radius) + 1);
         ++x) {
      const double dx = x - centre.x, dy = y - centre.y;
      if (std::hypot(dx, dy) <= radius && InBlackSpoke(std::atan2(dy, dx))) {
        image.at<uchar>(y, x) = 0;
      }
    }
  }
  return image;
}

std::vector<FocusTargetMeasurement> MeasureFocusTargets(const cv::Mat &gray,
                                                        const CameraLens &lens,
                                                        PrintScale scale) {
#if CV_VERSION_MINOR >= 9
  const cv::Ptr<cv::aruco::Dictionary> dictionary =
      cv::makePtr<cv::aruco::Dictionary>(
          cv::aruco::getPredefinedDictionary(kDictionary));
#else
  const cv::Ptr<cv::aruco::Dictionary> dictionary =
      cv::aruco::getPredefinedDictionary(kDictionary);
#endif
  cv::Ptr<cv::aruco::DetectorParameters> parameters =
      cv::makePtr<cv::aruco::DetectorParameters>();
  // AprilTag's edge fitting: its corners put a squarely facing sheet within
  // a degree or two of square, where sub-pixel refinement's are off by up to
  // ten.
  parameters->cornerRefinementMethod = cv::aruco::CORNER_REFINE_APRILTAG;
  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  cv::aruco::detectMarkers(gray, dictionary, corners, ids, parameters);

  // Each sheet's markers' corners, on the sheet (mm, as printed) and in the
  // image.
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
    // ArUco's corner order: top left, clockwise.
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
    const cv::Mat H_mat = cv::findHomography(found.sheet_mm, found.image);
    if (H_mat.empty()) continue;
    cv::Mat H64;
    H_mat.convertTo(H64, CV_64F);
    const cv::Matx33d H(H64.ptr<double>());
    const cv::Point2d star_mm(kStarXMm * scale.across, kStarYMm * scale.down);
    const cv::Point2d seed = Apply(H, star_mm);
    double radius = 0;
    for (int i = 0; i < 8; ++i) {
      const double a = i * std::numbers::pi / 4;
      radius += cv::norm(
          Apply(H, star_mm +
                       kStarRadiusMm * cv::Point2d(std::cos(a) * scale.across,
                                                   std::sin(a) * scale.down)) -
          seed);
    }
    radius /= 8;
    if (radius < 10) continue;
    const std::optional<cv::Point2d> centre = RefineCentre(gray, seed, radius);
    if (!centre.has_value()) continue;
    m.centre = *centre;
    m.radius_px = radius;
    // The markers' mapping, moved to put the star's centre where it was
    // found.
    const cv::Point2d shift = *centre - seed;
    const cv::Matx33d moved =
        cv::Matx33d(1, 0, shift.x, 0, 1, shift.y, 0, 0, 1) * H;
    // The rings are round on the sheet as designed; as printed, scaled.
    const cv::Matx33d printed =
        moved * cv::Matx33d(scale.across, 0, 0, 0, scale.down, 0, 0, 0, 1);
    m.blur_px =
        MeasureBlur(gray, printed, cv::Point2d(kStarXMm, kStarYMm), radius);
    for (int c = 0; c < 4; ++c) {
      const cv::Point2d corner_mm(
          (c == 1 || c == 2 ? kSheetWidthMm : 0) * scale.across,
          (c >= 2 ? kSheetHeightMm : 0) * scale.down);
      const cv::Point2d p = Apply(H, corner_mm);
      m.outline[c] = cv::Point2f(p.x, p.y);
    }

    // The sheet's pose, from its markers.
    std::vector<cv::Point3f> object;
    for (const cv::Point2f &p : found.sheet_mm) {
      object.emplace_back(p.x / 1000.0, p.y / 1000.0, 0.0);
    }
    cv::Vec3d rvec, tvec;
    if (lens.SolvePnP(
            object, found.image, rvec, tvec,
            found.markers == 1 ? cv::SOLVEPNP_IPPE : cv::SOLVEPNP_ITERATIVE)) {
      cv::Matx33d R;
      cv::Rodrigues(rvec, R);
      const cv::Vec3d star =
          R * cv::Vec3d(star_mm.x / 1000.0, star_mm.y / 1000.0, 0.0) + tvec;
      m.distance_m = star[2];
      // The sheet's normal, into the sheet, against the camera's axis: square
      // means parallel to the sensor, as a flat wall square to the camera
      // holds every sheet, middle and corners alike.  Its right side is
      // farther when the normal leans left, its bottom when it leans up.
      const cv::Vec3d normal = R * cv::Vec3d(0, 0, 1);
      m.tilt_deg = std::acos(std::clamp(std::abs(normal[2]), 0.0, 1.0)) *
                   180.0 / std::numbers::pi;
      m.turn_deg = std::atan2(-normal[0], normal[2]) * 180.0 / std::numbers::pi;
      m.tip_deg = std::atan2(-normal[1], normal[2]) * 180.0 / std::numbers::pi;
    }
    measurements.push_back(m);
  }
  return measurements;
}

}  // namespace frc::vision
