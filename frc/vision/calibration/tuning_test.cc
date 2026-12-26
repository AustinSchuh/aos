#include "frc/vision/calibration/tuning.h"

#include <cmath>
#include <random>

#include "gtest/gtest.h"
#include "opencv2/aruco.hpp"
#include "opencv2/imgproc.hpp"

namespace frc::vision::tuning::testing {
namespace {

constexpr int kCols = 1600;
constexpr int kRows = 1200;
// The scene has warm light.  This is how much red, green and blue light there
// is.
constexpr std::array<double, 3> kLight = {0.85, 1.0, 0.45};
// The raw value above black of a surface that reflects all of the light, for 1
// unit of light.
constexpr double kScale = 600;
constexpr double kTagWhite = 0.8;
constexpr double kTagBlack = 0.04;
// Each of the sensor's channels also sees some of the other colors.  These rows
// are how much linear red, green and blue light each channel sees.
constexpr std::array<std::array<double, 3>, 3> kSensor = {{
    {0.78, 0.18, 0.04},
    {0.12, 0.80, 0.08},
    {0.02, 0.13, 0.85},
}};

// A scene to draw into, as linear reflectance.  Raw() turns it into a raw Bayer
// image.
struct Scene {
  cv::Mat rgb{kRows, kCols, CV_32FC3, cv::Scalar(0.3, 0.3, 0.3)};

  // Draws a 36h11 tag on a white square.  Its black square is `side` pixels
  // wide, with its top left corner at (x, y).
  void Tag(int id, int x, int y, int side) {
    const int margin = side / 3;
    cv::rectangle(
        rgb,
        cv::Rect(x - margin, y - margin, side + 2 * margin, side + 2 * margin),
        cv::Scalar::all(kTagWhite), cv::FILLED);
#if CV_VERSION_MINOR >= 9
    const cv::aruco::Dictionary dictionary =
        cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
    cv::Mat marker;
    cv::aruco::generateImageMarker(dictionary, id, side, marker, 1);
#else
    const cv::Ptr<cv::aruco::Dictionary> dictionary =
        cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
    cv::Mat marker;
    cv::aruco::drawMarker(dictionary, id, side, marker, 1);
#endif
    for (int r = 0; r < side; ++r) {
      for (int c = 0; c < side; ++c) {
        const float v = marker.at<uint8_t>(r, c) > 127 ? kTagWhite : kTagBlack;
        rgb.at<cv::Vec3f>(y + r, x + c) = cv::Vec3f(v, v, v);
      }
    }
  }

  // Draws the color chart with its first patch at (x, y).  The patches are
  // `patch` pixels wide, with dark gaps between them.
  void Chart(int x, int y, int patch) {
    const int gap = patch / 5;
    cv::rectangle(rgb,
                  cv::Rect(x - gap, y - gap, 6 * (patch + gap) + gap,
                           4 * (patch + gap) + gap),
                  cv::Scalar::all(0.02), cv::FILLED);
    for (int p = 0; p < 24; ++p) {
      const auto &srgb = kColorChecker[p];
      // cv::Scalar is in blue, green, red order.
      const cv::Scalar color(SrgbDecode(srgb[2] / 255.0),
                             SrgbDecode(srgb[1] / 255.0),
                             SrgbDecode(srgb[0] / 255.0));
      cv::rectangle(rgb,
                    cv::Rect(x + (p % 6) * (patch + gap),
                             y + (p / 6) * (patch + gap), patch, patch),
                    color, cv::FILLED);
    }
  }

  // Returns the raw image.  This applies the light, the sensor's mixing, the
  // gain, the black level and a little noise, and then clips to 10 bits.
  std::vector<uint8_t> Raw(double gain) const {
    std::mt19937 random(1);
    std::normal_distribution<double> noise(0, 0.8);
    std::vector<uint8_t> data(2 * kCols * kRows);
    for (int y = 0; y < kRows; ++y) {
      for (int x = 0; x < kCols; ++x) {
        const cv::Vec3f bgr = rgb.at<cv::Vec3f>(y, x);
        const std::array<double, 3> light = {
            bgr[2] * kLight[0], bgr[1] * kLight[1], bgr[0] * kLight[2]};
        const int channel = (y & 1) * 2 + (x & 1);
        const int c = channel == kR ? 0 : channel == kB ? 2 : 1;
        const double seen = kSensor[c][0] * light[0] +
                            kSensor[c][1] * light[1] + kSensor[c][2] * light[2];
        const int value = static_cast<int>(std::clamp(
            std::lround(kDefaultBlack + kScale * gain * seen + noise(random)),
            0L, 1023L));
        data[2 * (y * kCols + x)] = value >> 2;
        data[2 * (y * kCols + x) + 1] = value & 3;
      }
    }
    return data;
  }
};

// Returns the red, green and blue, above black, of a gray surface that reflects
// `r` of the light.
std::array<double, 3> Neutral(double r, double gain) {
  std::array<double, 3> out;
  for (int c = 0; c < 3; ++c) {
    out[c] = 0;
    for (int i = 0; i < 3; ++i) out[c] += kSensor[c][i] * kLight[i];
    out[c] *= kScale * gain * r;
  }
  return out;
}

class TuningTest : public ::testing::Test {
 protected:
  TuningTest() {
    scene_.Tag(3, 200, 200, 160);
    scene_.Tag(7, 1200, 300, 120);
    scene_.Chart(500, 650, 90);
    raw_ = scene_.Raw(1.0);
  }

  Bayer bayer() const { return Bayer{raw_.data(), kCols, kRows}; }

  std::vector<TagMeasurement> MeasuredTags() const {
    std::vector<TagMeasurement> out;
    for (const Tag &tag :
         FindTags(HalfGray(bayer(), kDefaultBlack, 600), 2.0)) {
      out.push_back(MeasureTag(bayer(), tag));
    }
    return out;
  }

  Scene scene_;
  std::vector<uint8_t> raw_;
};

TEST_F(TuningTest, FindsTags) {
  std::vector<Tag> tags = FindTags(HalfGray(bayer(), kDefaultBlack, 600), 2.0);
  ASSERT_EQ(tags.size(), 2u);
  std::sort(tags.begin(), tags.end(),
            [](const Tag &a, const Tag &b) { return a.id < b.id; });
  EXPECT_EQ(tags[0].id, 3);
  EXPECT_EQ(tags[1].id, 7);
  // The corners should be within a pixel, even though they were found at half
  // size.
  EXPECT_NEAR(tags[0].corners[0].x, 199.5, 1.0);
  EXPECT_NEAR(tags[0].corners[0].y, 199.5, 1.0);
  EXPECT_NEAR(tags[0].corners[2].x, 359.5, 1.0);
  EXPECT_NEAR(tags[0].corners[2].y, 359.5, 1.0);
}

// The means should match the light and the sensor, in each channel.
TEST_F(TuningTest, MeasuresTags) {
  const std::vector<TagMeasurement> tags = MeasuredTags();
  ASSERT_EQ(tags.size(), 2u);
  const std::array<double, 3> white = Neutral(kTagWhite, 1.0);
  const std::array<double, 3> black = Neutral(kTagBlack, 1.0);
  for (const TagMeasurement &tag : tags) {
    EXPECT_NEAR(tag.white[kR].mean - kDefaultBlack, white[0], 1.0);
    EXPECT_NEAR(tag.white[kGr].mean - kDefaultBlack, white[1], 1.0);
    EXPECT_NEAR(tag.white[kGb].mean - kDefaultBlack, white[1], 1.0);
    EXPECT_NEAR(tag.white[kB].mean - kDefaultBlack, white[2], 1.0);
    EXPECT_NEAR(tag.black[kGr].mean - kDefaultBlack, black[1], 1.0);
    EXPECT_EQ(tag.white[kGr].saturated, 0);
    EXPECT_GT(tag.white[kGr].count, 500u);
  }
}

// Each channel's gain should be 64 * green / channel.
TEST_F(TuningTest, SolvesWhiteBalance) {
  const std::optional<std::array<int, 3>> wb =
      SolveWhiteBalance(MeasuredTags(), kDefaultBlack);
  ASSERT_TRUE(wb.has_value());
  const std::array<double, 3> white = Neutral(kTagWhite, 1.0);
  EXPECT_EQ((*wb)[1], 64);
  EXPECT_NEAR((*wb)[0], 64 * white[1] / white[0], 1.0);
  EXPECT_NEAR((*wb)[2], 64 * white[1] / white[2], 1.0);
}

// The gain should keep the brightest channel of the tags' white under 70%.
TEST_F(TuningTest, MostGain) {
  const std::vector<TagMeasurement> tags = MeasuredTags();
  const std::optional<int> code = MostGainCode(tags, kDefaultBlack, 1.0, 0.7);
  ASSERT_TRUE(code.has_value());
  const double gain = AnalogGainOfCode(*code);
  EXPECT_LE(TagWhiteFraction(tags, kDefaultBlack, 1.0, gain), 0.7);
  // The next higher gain should be over that.
  double next = 100;
  for (int c = 0; c < 64; ++c) {
    if (AnalogGainOfCode(c) > gain) next = std::min(next, AnalogGainOfCode(c));
  }
  EXPECT_GT(TagWhiteFraction(tags, kDefaultBlack, 1.0, next), 0.7);

  // An image taken at that gain should match the prediction.
  const std::vector<uint8_t> raw = scene_.Raw(gain);
  std::vector<TagMeasurement> at_gain;
  for (const TagMeasurement &tag : tags) {
    at_gain.push_back(MeasureTag(Bayer{raw.data(), kCols, kRows}, tag.tag));
  }
  EXPECT_NEAR(TagWhiteFraction(at_gain, kDefaultBlack, gain, gain),
              TagWhiteFraction(tags, kDefaultBlack, 1.0, gain), 0.01);
}

TEST(AnalogGainTest, Codes) {
  EXPECT_EQ(AnalogGainOfCode(0x00), 1.0);
  EXPECT_EQ(AnalogGainOfCode(0x10), 2.0);
  EXPECT_EQ(AnalogGainOfCode(0x20), 4.0);
  EXPECT_NEAR(AnalogGainOfCode(0x3f), 8 * 1.822, 1e-9);
  EXPECT_EQ(AnalogGainCodeOf(4.0), 0x20);
  EXPECT_EQ(AnalogGainCodeOf(2.9), 0x1a);
}

// The white level should put the brightest tag's white at 205 out of 255.
TEST_F(TuningTest, SolvesWhiteLevel) {
  const std::vector<TagMeasurement> tags = MeasuredTags();
  const std::array<int, 3> wb = *SolveWhiteBalance(tags, kDefaultBlack);
  const std::optional<double> level =
      SolveWhiteLevel(tags, kDefaultBlack, wb, 205);
  ASSERT_TRUE(level.has_value());
  const double green = Neutral(kTagWhite, 1.0)[1];
  EXPECT_NEAR(255 * SrgbEncode(green / *level), 205, 1.0);
}

// The color matrix should undo the sensor's mixing, so it should be the
// inverse.
TEST_F(TuningTest, FitsColorMatrix) {
  std::vector<std::array<double, 3>> camera, reference;
  std::vector<double> weights;
  for (int p = 0; p < 24; ++p) {
    std::array<double, 3> linear;
    for (int c = 0; c < 3; ++c)
      linear[c] = SrgbDecode(kColorChecker[p][c] / 255.0);
    // White balance has already corrected for the light, so only the sensor's
    // mixing is left.
    std::array<double, 3> seen{};
    for (int c = 0; c < 3; ++c) {
      for (int i = 0; i < 3; ++i) seen[c] += kSensor[c][i] * linear[i];
    }
    camera.push_back(seen);
    reference.push_back(linear);
    weights.push_back(p >= 18 ? 4 : 1);
  }
  const ColorMatrix m = FitColorMatrix(camera, reference, weights);
  const cv::Matx33d sensor(kSensor[0][0], kSensor[0][1], kSensor[0][2],
                           kSensor[1][0], kSensor[1][1], kSensor[1][2],
                           kSensor[2][0], kSensor[2][1], kSensor[2][2]);
  const cv::Matx33d expected = sensor.inv();
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) EXPECT_NEAR(m[i][j], expected(i, j), 1e-6);
  }
}

// This sensor's rows don't add up to 1, and the patches have noise.  Each row
// of the matrix should still add up to 1, which leaves white alone.  The colors
// should be about right.
TEST_F(TuningTest, FitsColorMatrixLeavingWhitesAlone) {
  constexpr std::array<std::array<double, 3>, 3> kDim = {{
      {0.70, 0.15, 0.02},
      {0.10, 0.72, 0.06},
      {0.01, 0.12, 0.74},
  }};
  std::mt19937 random(7);
  std::normal_distribution<double> noise(0, 0.004);
  std::vector<std::array<double, 3>> camera, reference;
  std::vector<double> weights;
  for (int p = 0; p < 24; ++p) {
    std::array<double, 3> linear;
    for (int c = 0; c < 3; ++c)
      linear[c] = SrgbDecode(kColorChecker[p][c] / 255.0);
    std::array<double, 3> seen{};
    for (int c = 0; c < 3; ++c) {
      for (int i = 0; i < 3; ++i) seen[c] += kDim[c][i] * linear[i];
      seen[c] += noise(random);
    }
    camera.push_back(seen);
    reference.push_back(linear);
    weights.push_back(p >= 18 ? 4 : 1);
  }
  // Scale the patches so that the white one's green matches, like TuningSession
  // does.
  const double k = reference[18][1] / camera[18][1];
  for (auto &c : camera) {
    for (double &v : c) v *= k;
  }
  const ColorMatrix m = FitColorMatrix(camera, reference, weights);
  for (int row = 0; row < 3; ++row) {
    EXPECT_NEAR(m[row][0] + m[row][1] + m[row][2], 1.0, 1e-9) << row;
  }
  // The colors should be close to the reference.
  double worst = 0;
  for (int p = 0; p < 18; ++p) {
    for (int c = 0; c < 3; ++c) {
      double out = 0;
      for (int i = 0; i < 3; ++i) out += m[c][i] * camera[p][i];
      worst = std::max(worst,
                       std::abs(SrgbEncode(out) - SrgbEncode(reference[p][c])));
    }
  }
  EXPECT_LT(worst, 0.12);

  // After rounding for the ISP, each row should still add up to 1.
  const ColorMatrix rounded = RoundForIsp(m);
  for (int row = 0; row < 3; ++row) {
    double sum = 0;
    for (int i = 0; i < 3; ++i) {
      EXPECT_DOUBLE_EQ(rounded[row][i] * 64, std::round(rounded[row][i] * 64));
      sum += rounded[row][i];
    }
    EXPECT_DOUBLE_EQ(sum, 1.0) << row;
  }
}

TEST_F(TuningTest, FindsAndMeasuresTheChart) {
  const std::array<double, 3> white = Neutral(kTagWhite, 1.0);
  const std::array<int, 3> wb = {
      static_cast<int>(std::lround(64 * white[1] / white[0])), 64,
      static_cast<int>(std::lround(64 * white[1] / white[2]))};
  const cv::Mat color = HalfColor(bayer(), kDefaultBlack, 650, wb);
  const std::optional<Chart> chart = FindChart(color, 2.0);
  ASSERT_TRUE(chart.has_value());
  // Returns the middle of a patch.
  const auto middle = [&](int p) {
    cv::Point2f m(0, 0);
    for (const cv::Point2f &c : chart->patches[p]) m += c;
    return m * 0.25f;
  };
  // The positions should be within a seventh of the spacing between patches.
  // The detector's outline includes some of the chart's border, so they're a
  // bit off.  Only the middle 40% of a patch is measured, so that still stays
  // inside of it.
  const int pitch = 90 + 18;
  EXPECT_NEAR(middle(0).x, 500 + 45, pitch / 7.0);
  EXPECT_NEAR(middle(0).y, 650 + 45, pitch / 7.0);
  EXPECT_NEAR(middle(18).x, 500 + 45, pitch / 7.0);
  EXPECT_NEAR(middle(18).y, 650 + 3 * pitch + 45, pitch / 7.0);
  // The white patch should read what the sensor sees of that color.
  const std::vector<std::array<double, 3>> patches =
      MeasurePatches(bayer(), *chart, kDefaultBlack);
  ASSERT_EQ(patches.size(), 24u);
  const std::array<double, 3> chart_white =
      Neutral(SrgbDecode(243 / 255.0), 1.0);
  EXPECT_NEAR(patches[18][1], chart_white[1], 2.0);
  EXPECT_NEAR(patches[18][2], chart_white[2], 2.0);
}

// A light that clips the sensor should come out white, and not tinted.  Pixels
// that aren't clipped should still get the white balance and the matrix.
TEST(ProcessRawTest, ClippedLightsAreWhite) {
  const std::array<int, 3> white_balance = {73, 64, 157};
  // The Exposure tab found this matrix on orin-1868-1.  Its rows add up to
  // about 0.83.
  const ColorMatrix matrix = {{{1.375, -0.25, -0.296875},
                               {-0.40625, 1.5625, -0.296875},
                               {-0.328125, -0.109375, 1.25}}};
  const double black = kDefaultBlack, white_level = 801;
  const float clipped = kSaturated - black;
  // The first pixel is clipped in every channel.  The second is dim, and not
  // clipped.
  cv::Mat bgr(1, 2, CV_32FC3);
  bgr.at<cv::Vec3f>(0, 0) = {clipped, clipped, clipped};
  bgr.at<cv::Vec3f>(0, 1) = {100, 200, 150};
  ProcessRaw(white_balance, matrix, white_level, black, &bgr);

  // Without the cap, this light would be blue and purple, with red 0.72, green
  // 0.45 and blue 3.2.  The rows of this matrix add up to between 0.81 and
  // 0.86, so it isn't exactly neutral.
  const cv::Vec3f light = bgr.at<cv::Vec3f>(0, 0);
  for (int c = 0; c < 3; ++c) {
    EXPECT_GT(light[c], 0.98f) << c;
  }

  const cv::Vec3f dim = bgr.at<cv::Vec3f>(0, 1);
  const std::array<double, 3> rgb = {150 * 73 / 64.0, 200.0, 100 * 157 / 64.0};
  for (int out = 0; out < 3; ++out) {
    double expected = 0;
    for (int in = 0; in < 3; ++in) expected += matrix[out][in] * rgb[in];
    EXPECT_NEAR(dim[2 - out], expected / white_level, 1e-4) << out;
  }
}

// RawToI420() should match running ProcessRaw(), the sRGB curve and the BT.601
// conversion one at a time, to within rounding.
TEST(RawToI420Test, MatchesTheSteps) {
  const std::array<int, 3> white_balance = {73, 64, 157};
  const ColorMatrix matrix = {{{109 / 64.0, -39 / 64.0, -6 / 64.0},
                               {-16 / 64.0, 92 / 64.0, -12 / 64.0},
                               {-1 / 64.0, -38 / 64.0, 103 / 64.0}}};
  const double black = kDefaultBlack, white_level = 850;
  std::mt19937 random(11);
  std::uniform_int_distribution<int> value(30, 1023);
  cv::Mat bgr16(6, 8, CV_16UC3);
  for (int y = 0; y < bgr16.rows; ++y) {
    for (int x = 0; x < bgr16.cols; ++x) {
      auto &p = bgr16.at<cv::Vec3w>(y, x);
      for (int c = 0; c < 3; ++c) p[c] = value(random);
    }
  }
  // Include a clipped light too.
  bgr16.at<cv::Vec3w>(0, 0) = {1023, 1023, 1023};

  std::vector<uint8_t> i420(bgr16.rows * bgr16.cols * 3 / 2);
  RawToI420(bgr16, white_balance, matrix, white_level, black, i420.data());

  cv::Mat linear;
  bgr16.convertTo(linear, CV_32FC3, 1.0, -black);
  ProcessRaw(white_balance, matrix, white_level, black, &linear);
  const int cols = bgr16.cols, rows = bgr16.rows;
  for (int py = 0; py < rows; py += 2) {
    for (int px = 0; px < cols; px += 2) {
      double r_sum = 0, g_sum = 0, b_sum = 0;
      for (int dy = 0; dy < 2; ++dy) {
        for (int dx = 0; dx < 2; ++dx) {
          const cv::Vec3f p = linear.at<cv::Vec3f>(py + dy, px + dx);
          const double b = 255 * SrgbEncode(p[0]), g = 255 * SrgbEncode(p[1]),
                       r = 255 * SrgbEncode(p[2]);
          EXPECT_NEAR(i420[(py + dy) * cols + px + dx],
                      0.299 * r + 0.587 * g + 0.114 * b, 1.5)
              << px + dx << ", " << py + dy;
          r_sum += r;
          g_sum += g;
          b_sum += b;
        }
      }
      const double r = r_sum / 4, g = g_sum / 4, b = b_sum / 4;
      const int at = (py / 2) * (cols / 2) + px / 2;
      EXPECT_NEAR(
          i420[rows * cols + at],
          std::clamp(-0.168736 * r - 0.331264 * g + 0.5 * b + 128, 0.0, 255.0),
          1.5);
      EXPECT_NEAR(
          i420[rows * cols * 5 / 4 + at],
          std::clamp(0.5 * r - 0.418688 * g - 0.081312 * b + 128, 0.0, 255.0),
          1.5);
    }
  }
  // The light should be white.
  EXPECT_GE(i420[0], 250);
}

TEST(DeltaETest, Differences) {
  EXPECT_NEAR(DeltaE({128, 128, 128}, {128, 128, 128}), 0, 1e-9);
  // Black and white differ by the full range of lightness, which is 100.
  EXPECT_NEAR(DeltaE({255, 255, 255}, {0, 0, 0}), 100, 0.1);
}

}  // namespace
}  // namespace frc::vision::tuning::testing
