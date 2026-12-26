#include "frc/vision/calibration/tuning.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "absl/log/absl_check.h"
#include "opencv2/aruco.hpp"
#include "opencv2/imgproc.hpp"
#include "opencv2/mcc.hpp"
#include "third_party/apriltag/apriltag.h"
#include "third_party/apriltag/tag36h11.h"

#include "frc/vision/camera/kayeton_camera.h"

namespace frc::vision::tuning {
namespace {

// The measured fine steps within each octave of the AR0234's analog gain.
constexpr const std::array<double, 16> &kFineGains =
    KayetonCamera::kFineAnalogGains;

// The color of a 2x2 block of raw pixels, above black.
struct Block {
  double r, g, b;
};

// Returns the color of the block in column `x` and row `y` of blocks.  Green is
// the mean of the block's two green pixels.
Block BlockAt(const Bayer &bayer, int x, int y, double black) {
  return Block{
      .r = bayer.At(2 * x + 1, 2 * y) - black,
      .g = 0.5 * (bayer.At(2 * x, 2 * y) + bayer.At(2 * x + 1, 2 * y + 1)) -
           black,
      .b = bayer.At(2 * x, 2 * y + 1) - black,
  };
}

// Returns `corners` scaled by `factor` around their center.
std::vector<cv::Point2f> Scaled(const std::array<cv::Point2f, 4> &corners,
                                double factor) {
  cv::Point2f middle(0, 0);
  for (const cv::Point2f &c : corners) middle += c;
  middle *= 0.25f;
  std::vector<cv::Point2f> out;
  for (const cv::Point2f &c : corners) {
    out.push_back(middle + (c - middle) * static_cast<float>(factor));
  }
  return out;
}

bool Inside(const std::vector<cv::Point2f> &polygon, cv::Point2f p) {
  return cv::pointPolygonTest(polygon, p, false) >= 0;
}

// Fills in the other statistics from the histogram and the count.
void Finish(ChannelStats *stats) {
  if (stats->count == 0) return;
  uint64_t sum = 0, saturated = 0, seen = 0;
  for (int v = 0; v < kLevels; ++v) {
    sum += static_cast<uint64_t>(v) * stats->histogram[v];
    if (v >= kSaturated) saturated += stats->histogram[v];
  }
  stats->mean = static_cast<double>(sum) / stats->count;
  stats->saturated = static_cast<double>(saturated) / stats->count;
  const uint64_t target = static_cast<uint64_t>(
      std::ceil(0.999 * static_cast<double>(stats->count)));
  for (int v = 0; v < kLevels; ++v) {
    seen += stats->histogram[v];
    if (seen >= target) {
      stats->p999 = v;
      break;
    }
  }
}

// Returns the mean red, green and blue above black.  Green is the mean of the
// two green channels.
std::array<double, 3> Rgb(const std::array<ChannelStats, 4> &stats,
                          double black) {
  return {stats[kR].mean - black,
          0.5 * (stats[kGr].mean + stats[kGb].mean) - black,
          stats[kB].mean - black};
}

}  // namespace

cv::Mat HalfGray(const Bayer &bayer, double black, double white) {
  cv::Mat gray(bayer.rows / 2, bayer.cols / 2, CV_8UC1);
  for (int y = 0; y < gray.rows; ++y) {
    for (int x = 0; x < gray.cols; ++x) {
      const Block block = BlockAt(bayer, x, y, black);
      const double v =
          std::clamp((block.r + 2 * block.g + block.b) / 4 / white, 0.0, 1.0);
      gray.at<uint8_t>(y, x) =
          static_cast<uint8_t>(std::lround(255 * std::sqrt(v)));
    }
  }
  return gray;
}

cv::Mat HalfColor(const Bayer &bayer, double black, double white,
                  const std::array<int, 3> &white_balance) {
  cv::Mat bgr(bayer.rows / 2, bayer.cols / 2, CV_8UC3);
  for (int y = 0; y < bgr.rows; ++y) {
    for (int x = 0; x < bgr.cols; ++x) {
      const Block block = BlockAt(bayer, x, y, black);
      const auto encode = [&](double v, int gain) {
        return static_cast<uint8_t>(std::lround(
            255 * SrgbEncode(std::clamp(v * gain / 64.0 / white, 0.0, 1.0))));
      };
      bgr.at<cv::Vec3b>(y, x) = cv::Vec3b(encode(block.b, white_balance[2]),
                                          encode(block.g, white_balance[1]),
                                          encode(block.r, white_balance[0]));
    }
  }
  return bgr;
}

std::vector<Tag> FindTags(const cv::Mat &gray, double scale) {
  ABSL_CHECK_EQ(gray.type(), CV_8UC1);
  // Use the AprilTag library's own detector, and only make it once.  OpenCV's
  // aruco module, with its AprilTag corner refinement, runs a complete AprilTag
  // quad search in addition to its own.  That was most of the Exposure tab's
  // CPU usage.
  static apriltag_family_t *const family = tag36h11_create();
  static apriltag_detector_t *const detector = []() {
    apriltag_detector_t *detector = apriltag_detector_create();
    apriltag_detector_add_family_bits(detector, family, 1);
    detector->nthreads = 2;
    detector->quad_decimate = 1.0;
    detector->refine_edges = true;
    return detector;
  }();
  image_u8_t image{.width = gray.cols,
                   .height = gray.rows,
                   .stride = static_cast<int32_t>(gray.step[0]),
                   .buf = const_cast<uint8_t *>(gray.ptr<uint8_t>())};
  zarray_t *detections = apriltag_detector_detect(detector, &image);
  std::vector<Tag> tags;
  for (int i = 0; i < zarray_size(detections); ++i) {
    apriltag_detection_t *detection;
    zarray_get(detections, i, &detection);
    Tag tag;
    tag.id = detection->id;
    for (int k = 0; k < 4; ++k) {
      // The middle of the first pixel is (0.5, 0.5) for the AprilTag library,
      // and (0, 0) here.  Pixel x of a half size image covers pixels 2x and
      // 2x + 1, so its middle is at 2x + 0.5.
      const cv::Point2f at(detection->p[k][0] - 0.5, detection->p[k][1] - 0.5);
      tag.corners[k] = at * static_cast<float>(scale) +
                       cv::Point2f(0.5f * (scale - 1), 0.5f * (scale - 1));
    }
    // Sort the corners clockwise, starting from the top left one in the image.
    cv::Point2f middle(0, 0);
    for (const cv::Point2f &corner : tag.corners) middle += corner * 0.25f;
    std::sort(tag.corners.begin(), tag.corners.end(),
              [&](const cv::Point2f &a, const cv::Point2f &b) {
                return std::atan2(a.y - middle.y, a.x - middle.x) <
                       std::atan2(b.y - middle.y, b.x - middle.x);
              });
    const auto top_left =
        std::min_element(tag.corners.begin(), tag.corners.end(),
                         [](const cv::Point2f &a, const cv::Point2f &b) {
                           return a.x + a.y < b.x + b.y;
                         });
    std::rotate(tag.corners.begin(), top_left, tag.corners.end());
    tags.push_back(tag);
  }
  apriltag_detections_destroy(detections);
  return tags;
}

TagMeasurement MeasureTag(const Bayer &bayer, const Tag &tag) {
  TagMeasurement m;
  m.tag = tag;
  for (int k = 0; k < 4; ++k) {
    m.side_px += cv::norm(tag.corners[k] - tag.corners[(k + 1) % 4]) / 4;
  }
  // The white ring is between 1.06 and 1.18 times the tag's outline.
  const std::vector<cv::Point2f> ring_in = Scaled(tag.corners, 1.06);
  const std::vector<cv::Point2f> ring_out = Scaled(tag.corners, 1.18);
  // The black border is an eighth of the tag's width on each side, so it goes
  // from 0.75 to 1 times the outline.  Stay away from the edges, where it blurs
  // into the white.
  const std::vector<cv::Point2f> black_out = Scaled(tag.corners, 0.94);
  const std::vector<cv::Point2f> black_in = Scaled(tag.corners, 0.78);
  const cv::Rect box =
      cv::boundingRect(ring_out) & cv::Rect(0, 0, bayer.cols, bayer.rows);
  for (int y = box.y; y < box.y + box.height; ++y) {
    for (int x = box.x; x < box.x + box.width; ++x) {
      const cv::Point2f p(x, y);
      const int channel = (y & 1) * 2 + (x & 1);
      ChannelStats *stats = nullptr;
      if (Inside(ring_out, p) && !Inside(ring_in, p)) {
        stats = &m.white[channel];
      } else if (Inside(black_out, p) && !Inside(black_in, p)) {
        stats = &m.black[channel];
      }
      if (stats == nullptr) continue;
      ++stats->histogram[bayer.At(x, y)];
      ++stats->count;
    }
  }
  for (ChannelStats &stats : m.white) Finish(&stats);
  for (ChannelStats &stats : m.black) Finish(&stats);
  return m;
}

double AnalogGainOfCode(int code) {
  ABSL_CHECK(code >= 0 && code < 64) << code;
  return (1 << (code >> 4)) * kFineGains[code & 15];
}

int AnalogGainCodeOf(double gain) {
  int best = 0;
  for (int code = 0; code < 64; ++code) {
    if (std::abs(AnalogGainOfCode(code) - gain) <
        std::abs(AnalogGainOfCode(best) - gain)) {
      best = code;
    }
  }
  return best;
}

double TagWhiteFraction(const std::vector<TagMeasurement> &tags, double black,
                        double measured_gain, double gain) {
  double most = 0;
  for (const TagMeasurement &tag : tags) {
    for (int c = 0; c < 4; ++c) {
      // The value above black is proportional to the gain.
      const double above = (tag.white[c].p999 - black) * gain / measured_gain;
      most = std::max(most, above / (kSaturated - black));
    }
  }
  return std::min(most, 1.0);
}

std::optional<int> MostGainCode(const std::vector<TagMeasurement> &tags,
                                double black, double measured_gain,
                                double target) {
  if (tags.empty()) return std::nullopt;
  int best = 0;
  for (int code = 0; code < 64; ++code) {
    // Keep the highest gain that is under the target.
    if (TagWhiteFraction(tags, black, measured_gain, AnalogGainOfCode(code)) <=
            target &&
        AnalogGainOfCode(code) >= AnalogGainOfCode(best)) {
      best = code;
    }
  }
  return best;
}

std::optional<std::array<int, 3>> SolveWhiteBalance(
    const std::vector<TagMeasurement> &tags, double black) {
  // Red needs the gain k that makes k * red match green on every tag.  Minimize
  //
  //   sum(w (green - k red)^2)
  //
  // where w is the number of pixels.  The solution is
  //
  //   k = sum(w green red) / sum(w red^2)
  //
  // Blue is the same.
  double num_r = 0, den_r = 0, num_b = 0, den_b = 0;
  for (const TagMeasurement &tag : tags) {
    // A channel that is clipped reads too low, so skip tags where more than 5%
    // of any channel is saturated.
    const bool clipped =
        std::any_of(tag.white.begin(), tag.white.end(),
                    [](const ChannelStats &s) { return s.saturated > 0.05; });
    if (clipped || tag.white[kGr].count == 0) continue;
    const std::array<double, 3> rgb = Rgb(tag.white, black);
    if (rgb[0] <= 0 || rgb[1] <= 0 || rgb[2] <= 0) continue;
    const double w = static_cast<double>(tag.white[kGr].count);
    num_r += w * rgb[1] * rgb[0];
    den_r += w * rgb[0] * rgb[0];
    num_b += w * rgb[1] * rgb[2];
    den_b += w * rgb[2] * rgb[2];
  }
  if (den_r <= 0 || den_b <= 0) return std::nullopt;
  const auto code = [](double gain) {
    return static_cast<int>(std::clamp(std::lround(64 * gain), 1L, 511L));
  };
  return std::array<int, 3>{code(num_r / den_r), 64, code(num_b / den_b)};
}

std::optional<double> SolveWhiteLevel(const std::vector<TagMeasurement> &tags,
                                      double black,
                                      const std::array<int, 3> &white_balance,
                                      double target_out) {
  // Use the brightest channel after white balance.
  double brightest = 0;
  for (const TagMeasurement &tag : tags) {
    const std::array<double, 3> rgb = Rgb(tag.white, black);
    for (int c = 0; c < 3; ++c) {
      brightest = std::max(brightest, rgb[c] * white_balance[c] / 64.0);
    }
  }
  if (brightest <= 0) return std::nullopt;
  // The image is sRGB encoded after dividing by the white level.
  return brightest / SrgbDecode(target_out / 255.0);
}

double SrgbEncode(double linear) {
  linear = std::clamp(linear, 0.0, 1.0);
  return linear <= 0.0031308 ? 12.92 * linear
                             : 1.055 * std::pow(linear, 1 / 2.4) - 0.055;
}

double SrgbDecode(double encoded) {
  encoded = std::clamp(encoded, 0.0, 1.0);
  return encoded <= 0.04045 ? encoded / 12.92
                            : std::pow((encoded + 0.055) / 1.055, 2.4);
}

const std::array<std::array<uint8_t, 3>, 24> kColorChecker = {{
    {115, 82, 68},   {194, 150, 130}, {98, 122, 157},  {87, 108, 67},
    {133, 128, 177}, {103, 189, 170}, {214, 126, 44},  {80, 91, 166},
    {193, 90, 99},   {94, 60, 108},   {157, 188, 64},  {224, 163, 46},
    {56, 61, 150},   {70, 148, 73},   {175, 54, 60},   {231, 199, 31},
    {187, 86, 149},  {8, 133, 161},   {243, 243, 242}, {200, 200, 200},
    {160, 160, 160}, {122, 122, 121}, {85, 85, 85},    {52, 52, 52},
}};

void ProcessRaw(const std::array<int, 3> &white_balance,
                const ColorMatrix &matrix, double white_level, double black,
                cv::Mat *bgr) {
  // Apply the white balance.  The pixels are in blue, green, red order.
  const cv::Matx33f balance(white_balance[2] / 64.0f, 0, 0, 0,
                            white_balance[1] / 64.0f, 0, 0, 0,
                            white_balance[0] / 64.0f);
  cv::transform(*bgr, *bgr, balance);
  // Cap every channel at the value where the one with the lowest gain clips.
  //
  // A light clips the sensor in every channel, so its raw value is gray,
  // whatever its color is.  White balance boosts red and blue more than green,
  // which tints that gray, and the color matrix then makes it worse.  Without
  // the cap, clipped lights came out purple.  With it, they come out white.
  // Raw converters do the same.
  const int least =
      *std::min_element(white_balance.begin(), white_balance.end());
  const float clip = static_cast<float>((kSaturated - black) * least / 64.0);
  cv::min(*bgr, cv::Scalar::all(clip), *bgr);
  // Apply the color matrix, and divide by the white level.  The matrix is for
  // red, green, blue order, so reverse its rows and columns.
  cv::Matx33f bgr_matrix;
  for (int out = 0; out < 3; ++out) {
    for (int in = 0; in < 3; ++in) {
      bgr_matrix(2 - out, 2 - in) =
          static_cast<float>(matrix[out][in] / white_level);
    }
  }
  cv::transform(*bgr, *bgr, bgr_matrix);
}

void RawToI420(const cv::Mat &bgr16, const std::array<int, 3> &white_balance,
               const ColorMatrix &matrix, double white_level, double black,
               uint8_t *i420) {
  // This runs on every raw frame, so do everything in one pass.  Use a table
  // for the sRGB curve, and integers for the conversion to YUV.
  ABSL_CHECK_EQ(bgr16.type(), CV_16UC3);
  const int cols = bgr16.cols, rows = bgr16.rows;
  ABSL_CHECK(cols % 2 == 0 && rows % 2 == 0) << cols << "x" << rows;
  // The sRGB curve for inputs from 0 to 1, in kSteps steps.
  constexpr int kSteps = 4096;
  static const std::array<uint8_t, kSteps + 1> kSrgb = []() {
    std::array<uint8_t, kSteps + 1> table;
    for (int i = 0; i <= kSteps; ++i) {
      table[i] = static_cast<uint8_t>(
          std::lround(255 * SrgbEncode(static_cast<double>(i) / kSteps)));
    }
    return table;
  }();
  const auto srgb = [&](float v) {
    return kSrgb[v <= 0.0f   ? 0
                 : v >= 1.0f ? kSteps
                             : static_cast<int>(v * kSteps)];
  };
  // These steps are the same as in ProcessRaw().
  const float wb_r = white_balance[0] / 64.0f, wb_g = white_balance[1] / 64.0f,
              wb_b = white_balance[2] / 64.0f;
  const int least =
      *std::min_element(white_balance.begin(), white_balance.end());
  const float clip = static_cast<float>((kSaturated - black) * least / 64.0);
  float m[3][3];
  for (int out = 0; out < 3; ++out) {
    for (int in = 0; in < 3; ++in) {
      m[out][in] = static_cast<float>(matrix[out][in] / white_level);
    }
  }
  const float black_f = static_cast<float>(black);
  uint8_t *const y_plane = i420;
  uint8_t *const u_plane = y_plane + rows * cols;
  uint8_t *const v_plane = u_plane + rows * cols / 4;
  // Work on 2x2 blocks, because each block shares one U and one V.
  for (int py = 0; py < rows; py += 2) {
    for (int px = 0; px < cols; px += 2) {
      int r_sum = 0, g_sum = 0, b_sum = 0;
      for (int dy = 0; dy < 2; ++dy) {
        const uint16_t *in = bgr16.ptr<uint16_t>(py + dy) + 3 * px;
        uint8_t *y_out = y_plane + (py + dy) * cols + px;
        for (int dx = 0; dx < 2; ++dx, in += 3) {
          const float b = std::min((in[0] - black_f) * wb_b, clip);
          const float g = std::min((in[1] - black_f) * wb_g, clip);
          const float r = std::min((in[2] - black_f) * wb_r, clip);
          const int red = srgb(m[0][0] * r + m[0][1] * g + m[0][2] * b);
          const int green = srgb(m[1][0] * r + m[1][1] * g + m[1][2] * b);
          const int blue = srgb(m[2][0] * r + m[2][1] * g + m[2][2] * b);
          // The BT.601 weights for luma, 0.299, 0.587 and 0.114, times 2^16.
          // Adding 32768 rounds the result.
          y_out[dx] = static_cast<uint8_t>(
              (19595 * red + 38470 * green + 7471 * blue + 32768) >> 16);
          r_sum += red;
          g_sum += green;
          b_sum += blue;
        }
      }
      // Find U and V from the sums over the block.  The weights are times 2^16,
      // and the sums are of 4 pixels, so divide by 2^18.  Adding 2^17 rounds
      // the result.
      const int at = (py / 2) * (cols / 2) + px / 2;
      const auto chroma = [](int value) {
        return static_cast<uint8_t>(
            std::clamp(((value + (1 << 17)) >> 18) + 128, 0, 255));
      };
      u_plane[at] = chroma(-11058 * r_sum - 21710 * g_sum + 32768 * b_sum);
      v_plane[at] = chroma(32768 * r_sum - 27439 * g_sum - 5329 * b_sum);
    }
  }
}

ColorMatrix FitColorMatrix(const std::vector<std::array<double, 3>> &camera,
                           const std::vector<std::array<double, 3>> &reference,
                           const std::vector<double> &weights) {
  ABSL_CHECK_EQ(camera.size(), reference.size());
  ABSL_CHECK_EQ(camera.size(), weights.size());
  // Each row m of the matrix is separate.  It minimizes
  //
  //   sum(w (m . camera - reference)^2)
  //
  // over the patches, which has the normal equations A m = b, with
  //
  //   A = sum(w camera camera^T)
  //   b = sum(w camera reference)
  //
  // We also need m . 1 = 1, where 1 is the vector (1, 1, 1).  A Lagrange
  // multiplier adds that constraint:
  //
  //   m = A^-1 b - A^-1 1 (1 . A^-1 b - 1) / (1 . A^-1 1)
  //
  // The white balance already makes whites neutral, and the white level sets
  // how bright they are.  So the matrix should only correct the other colors.
  // Without the constraint, errors in fitting the other patches pulled the sum
  // of each row down to about 0.83, which dimmed every white by that much.
  cv::Matx33d a = cv::Matx33d::zeros();
  for (size_t k = 0; k < camera.size(); ++k) {
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        a(i, j) += weights[k] * camera[k][i] * camera[k][j];
      }
    }
  }
  const cv::Matx33d inverse = a.inv(cv::DECOMP_SVD);
  // This is A^-1 1, the direction to move the unconstrained solution in to
  // satisfy the constraint.
  const cv::Vec3d ones(1, 1, 1);
  const cv::Vec3d toward = inverse * ones;
  const double toward_sum = toward.dot(ones);
  ColorMatrix m{};
  for (int row = 0; row < 3; ++row) {
    cv::Vec3d b(0, 0, 0);
    for (size_t k = 0; k < camera.size(); ++k) {
      for (int i = 0; i < 3; ++i) {
        b[i] += weights[k] * camera[k][i] * reference[k][row];
      }
    }
    cv::Vec3d solved = inverse * b;
    if (std::abs(toward_sum) > 1e-12) {
      solved -= toward * ((solved.dot(ones) - 1) / toward_sum);
    }
    for (int i = 0; i < 3; ++i) m[row][i] = solved[i];
  }
  return m;
}

// Round each coefficient on its own, and then put the rounding error of the
// row's sum into the diagonal one.
ColorMatrix RoundForIsp(const ColorMatrix &matrix) {
  const auto step = [](double v) {
    return std::clamp(std::round(v * 64), -256.0, 255.0);
  };
  ColorMatrix rounded{};
  for (int row = 0; row < 3; ++row) {
    double sum = 0, rounded_sum = 0;
    for (int i = 0; i < 3; ++i) {
      sum += matrix[row][i];
      rounded[row][i] = step(matrix[row][i]);
      rounded_sum += rounded[row][i];
    }
    rounded[row][row] =
        std::clamp(rounded[row][row] + step(sum) - rounded_sum, -256.0, 255.0);
    for (double &v : rounded[row]) v /= 64;
  }
  return rounded;
}

std::optional<Chart> FindChart(const cv::Mat &bgr, double scale) {
  cv::Ptr<cv::mcc::CCheckerDetector> detector =
      cv::mcc::CCheckerDetector::create();
  if (!detector->process(bgr, cv::mcc::TYPECHART::MCC24, 1)) {
    return std::nullopt;
  }
  const std::vector<cv::Ptr<cv::mcc::CChecker>> checkers =
      detector->getListColorChecker();
  if (checkers.empty()) return std::nullopt;
  // The detector gives the corners of the whole chart, and the 6 x 4 patches
  // are evenly spaced between them.  But some versions of OpenCV don't say
  // which corner is which.  So try all 4 rotations, both ways around.  Keep the
  // one where the bottom row looks the most like a gray scale, going from white
  // to black.
  const std::vector<cv::Point2f> box = checkers[0]->getBox();
  if (box.size() != 4) return std::nullopt;
  std::optional<Chart> best;
  double best_score = std::numeric_limits<double>::infinity();
  for (int turn = 0; turn < 4; ++turn) {
    for (bool flip : {false, true}) {
      std::vector<cv::Point2f> corners(4);
      for (int k = 0; k < 4; ++k) {
        const int index = flip ? (turn + 4 - k) % 4 : (turn + k) % 4;
        corners[k] = box[index];
      }
      // The homography from the chart, in patches, to the image.
      const cv::Matx33d h = cv::getPerspectiveTransform(
          std::vector<cv::Point2f>{{0, 0}, {6, 0}, {6, 4}, {0, 4}}, corners);
      const auto at = [&](double u, double v) {
        const cv::Vec3d p = h * cv::Vec3d(u, v, 1);
        return cv::Point2f(p[0] / p[2], p[1] / p[2]);
      };
      Chart chart;
      std::array<cv::Vec3d, 24> colors;
      for (int p = 0; p < 24; ++p) {
        const double u = p % 6, v = p / 6;
        // The patch is most of its cell, but not all of it.
        chart.patches[p] = {at(u + 0.15, v + 0.15), at(u + 0.85, v + 0.15),
                            at(u + 0.85, v + 0.85), at(u + 0.15, v + 0.85)};
        // Sample a few pixels in the middle of the patch.
        const cv::Point2f middle = at(u + 0.5, v + 0.5);
        const cv::Rect window =
            cv::Rect(cv::Point(middle) - cv::Point(2, 2), cv::Size(5, 5)) &
            cv::Rect(0, 0, bgr.cols, bgr.rows);
        if (window.empty()) {
          colors[p] = cv::Vec3d(0, 0, 0);
          continue;
        }
        const cv::Scalar mean = cv::mean(bgr(window));
        colors[p] = cv::Vec3d(mean[0], mean[1], mean[2]);
      }
      // Lower scores are better.  A patch in the bottom row adds to the score
      // if it isn't gray, or if it isn't darker than the one before it.
      double score = 0;
      for (int p = 18; p < 24; ++p) {
        const cv::Vec3d c = colors[p];
        const double gray = (c[0] + c[1] + c[2]) / 3;
        score += std::abs(c[0] - gray) + std::abs(c[1] - gray) +
                 std::abs(c[2] - gray);
        if (p > 18) {
          const cv::Vec3d last = colors[p - 1];
          const double last_gray = (last[0] + last[1] + last[2]) / 3;
          score += std::max(0.0, gray - last_gray + 5) * 4;
        }
      }
      if (score < best_score) {
        best_score = score;
        // Convert to full size pixels, like FindTags() does.
        for (auto &patch : chart.patches) {
          for (cv::Point2f &c : patch) {
            c = c * static_cast<float>(scale) +
                cv::Point2f(0.5f * (scale - 1), 0.5f * (scale - 1));
          }
        }
        best = chart;
      }
    }
  }
  return best;
}

std::vector<std::array<double, 3>> MeasurePatches(const Bayer &bayer,
                                                  const Chart &chart,
                                                  double black) {
  std::vector<std::array<double, 3>> out;
  for (const std::array<cv::Point2f, 4> &patch : chart.patches) {
    const std::vector<cv::Point2f> middle = Scaled(patch, 0.4);
    const cv::Rect box =
        cv::boundingRect(middle) & cv::Rect(0, 0, bayer.cols, bayer.rows);
    std::array<double, 4> sum{};
    std::array<int, 4> count{};
    for (int y = box.y; y < box.y + box.height; ++y) {
      for (int x = box.x; x < box.x + box.width; ++x) {
        if (!Inside(middle, cv::Point2f(x, y))) continue;
        const int channel = (y & 1) * 2 + (x & 1);
        sum[channel] += bayer.At(x, y);
        ++count[channel];
      }
    }
    const auto mean = [&](int c) {
      return count[c] == 0 ? 0.0 : sum[c] / count[c] - black;
    };
    out.push_back({mean(kR), 0.5 * (mean(kGr) + mean(kGb)), mean(kB)});
  }
  return out;
}

double DeltaE(const std::array<double, 3> &a, const std::array<double, 3> &b) {
  // Convert linear RGB to XYZ, relative to the D65 white point, and then to CIE
  // L*a*b*.  The difference is the distance between the colors in that space.
  const auto lab = [](const std::array<double, 3> &rgb) {
    const double r = SrgbDecode(rgb[0] / 255), g = SrgbDecode(rgb[1] / 255),
                 bl = SrgbDecode(rgb[2] / 255);
    const double x = (0.4124 * r + 0.3576 * g + 0.1805 * bl) / 0.95047;
    const double y = 0.2126 * r + 0.7152 * g + 0.0722 * bl;
    const double z = (0.0193 * r + 0.1192 * g + 0.9505 * bl) / 1.08883;
    const auto f = [](double t) {
      return t > 0.008856 ? std::cbrt(t) : 7.787 * t + 16.0 / 116;
    };
    return std::array<double, 3>{116 * f(y) - 16, 500 * (f(x) - f(y)),
                                 200 * (f(y) - f(z))};
  };
  const std::array<double, 3> p = lab(a), q = lab(b);
  return std::hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);
}

}  // namespace frc::vision::tuning
