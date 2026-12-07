#ifndef FRC_VISION_CALIBRATION_TUNING_H_
#define FRC_VISION_CALIBRATION_TUNING_H_

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "opencv2/core.hpp"

// What the Exposure tab measures and solves, from a KAYETON camera's raw Bayer
// images (ImageFormat::BAYER_GRBG10): its tags' white rings and black insides
// per Bayer channel, the analog gain, white balance and white level they call
// for, and a color matrix from a 24 patch color chart.
//
// Everything is in raw values (10 bits), black included unless it says
// "above black": linear in light and before the ISP, so the white balance and
// color matrix solve in one step rather than being found by iterating on the
// processed picture.
namespace frc::vision::tuning {

// What the AR0234 measured: the black pedestal, and where it saturates.
inline constexpr double kDefaultBlack = 42.0;
inline constexpr int kSaturated = 1020;
inline constexpr int kLevels = 1024;

// A raw image as KAYETON cameras send it: two bytes a pixel, the 10 bit value
// byte0 * 4 + (byte1 & 3), GRBG (even rows green, red; odd rows blue, green).
struct Bayer {
  const uint8_t *data;
  int cols;
  int rows;

  int At(int x, int y) const {
    const uint8_t *p = data + 2 * (static_cast<size_t>(y) * cols + x);
    return p[0] * 4 + (p[1] & 3);
  }
};

// The Bayer channels, by where they sit in each 2x2 block: (row & 1) * 2 +
// (column & 1).
enum Channel : int { kGr = 0, kR = 1, kB = 2, kGb = 3 };

// An 8 bit gray image, half size each way (each 2x2 block's mean), scaled so
// `white` above black is 255 and with a square root curve so dark tags still
// show: for finding tags and charts in, not for measuring.
cv::Mat HalfGray(const Bayer &bayer, double black, double white);

// The same, in color: each 2x2 block's red, mean green and blue, times
// `white_balance` (64 is 1.0), scaled so `white` above black is 255, sRGB
// encoded.  BGR, for OpenCV and the page's preview.
cv::Mat HalfColor(const Bayer &bayer, double black, double white,
                  const std::array<int, 3> &white_balance);

// An AprilTag (36h11) found in an image, its corners in full size pixels,
// in ArUco's order (top left, clockwise).
struct Tag {
  int id = 0;
  std::array<cv::Point2f, 4> corners;
};

// Finds 36h11 tags in `gray` and returns their corners times `scale` (2 for
// a HalfGray image).
std::vector<Tag> FindTags(const cv::Mat &gray, double scale);

// One Bayer channel's raw values over a region.
struct ChannelStats {
  std::array<uint32_t, kLevels> histogram{};
  uint64_t count = 0;
  double mean = 0;
  // Fraction at or above kSaturated.
  double saturated = 0;
  // The value at or below which 99.9% of the pixels are.
  int p999 = 0;
};

// A tag's white ring (between 1.06x and 1.18x of its outline, scaled about
// its middle) and black border (between 0.78x and 0.94x: a 36h11 tag's black
// border is its outer eighth each side), per Bayer channel.
struct TagMeasurement {
  Tag tag;
  std::array<ChannelStats, 4> white;
  std::array<ChannelStats, 4> black;
  // The tag's side in pixels, its mean.
  double side_px = 0;
};

TagMeasurement MeasureTag(const Bayer &bayer, const Tag &tag);

// The analog gain's 64 steps: code (coarse << 4) | fine, as R0x3060 takes it.
double AnalogGainOfCode(int code);
// The code nearest `gain`.
int AnalogGainCodeOf(double gain);

// How much of the sensor's range (black to kSaturated) the brightest tag's
// white uses, at its p99.9, in its brightest channel: 0 to 1.  Measured at
// gain `measured_gain`, predicted at `gain`.
double TagWhiteFraction(const std::vector<TagMeasurement> &tags, double black,
                        double measured_gain, double gain);

// The highest analog gain code whose TagWhiteFraction is at most `target`
// (0.7: the Exposure tab's 60-70% band), or nullopt if there are no tags.
std::optional<int> MostGainCode(const std::vector<TagMeasurement> &tags,
                                double black, double measured_gain,
                                double target);

// The white balance (red, green, blue; 64 is 1.0, green 64) that makes the
// tags' white rings neutral: each channel's gain is 64 * green / that
// channel, from the means above black, fitted over the tags by least squares
// weighted by their pixels.  Rings that are mostly saturated are left out.
// nullopt if no tag is usable.
std::optional<std::array<int, 3>> SolveWhiteBalance(
    const std::vector<TagMeasurement> &tags, double black);

// The white level (the raw value above black, after white balance, which
// the tone curve makes 255) that puts the brightest tag's white at
// `target_out` (205) in the sRGB encoded picture.  nullopt with no tags.
std::optional<double> SolveWhiteLevel(const std::vector<TagMeasurement> &tags,
                                      double black,
                                      const std::array<int, 3> &white_balance,
                                      double target_out);

// The sRGB transfer function, on 0-1.
double SrgbEncode(double linear);
double SrgbDecode(double encoded);

using ColorMatrix = std::array<std::array<double, 3>, 3>;

// The ISP's picture from demosaiced raw, as the Exposure tab previews it:
// `bgr` is B, G, R floats above `black`, made linear output in place, 1.0 at
// `white_level`: white balanced by `white_balance` (R, G, B, 64 is 1.0),
// then through `matrix` (on R, G, B).  Unclipped, for the sRGB curve to clip.
//
// Lights clip the sensor in every channel, so their raw is gray, not their
// color; white balance would make that gray a color (red and blue are boosted
// more than green), and the matrix would push it further, so clipped lights
// came out purple.  Every channel is capped where the least boosted channel
// clips, after white balance, so they come out white, as raw converters do.
void ProcessRaw(const std::array<int, 3> &white_balance,
                const ColorMatrix &matrix, double white_level, double black,
                cv::Mat *bgr);

// The preview: ProcessRaw's picture of `bgr16` (demosaiced raw, 16 bit B, G,
// R, black included), sRGB encoded, as I420 in full range BT.601, as the
// camera's JPEG frames decode, into `i420` (rows * cols * 3 / 2 bytes).  In
// one pass, with tables and integer arithmetic: it runs on every raw frame.
// Rows and columns must be even.
void RawToI420(const cv::Mat &bgr16, const std::array<int, 3> &white_balance,
               const ColorMatrix &matrix, double white_level, double black,
               uint8_t *i420);

// The ColorChecker's 24 patches (2005 values), as 8 bit sRGB, row by row:
// 18 colors, then white to black.
extern const std::array<std::array<uint8_t, 3>, 24> kColorChecker;

// Fits the matrix which takes `camera` (each patch's white balanced linear
// RGB, scaled so the white patch's green matches the reference's) to
// `reference` (linear RGB), by least squares weighted by `weights`, with each
// row summing to 1: it corrects colors and leaves whites alone, since the
// white balance makes them neutral and the white level sets how bright they
// are.  Unconstrained, the misfit of the other patches pulled the rows' sums
// to ~0.83, dimming every white by as much.
ColorMatrix FitColorMatrix(const std::vector<std::array<double, 3>> &camera,
                           const std::vector<std::array<double, 3>> &reference,
                           const std::vector<double> &weights);

// `matrix` as the ISP takes it: in 1/64 steps from -4 to 255/64, each row
// still summing to what it did, to the nearest 1/64, by putting what
// rounding the others lost on the diagonal.
ColorMatrix RoundForIsp(const ColorMatrix &matrix);

// A color chart found in an image: each patch's corners, in full size pixels,
// in kColorChecker's order.
struct Chart {
  std::array<std::array<cv::Point2f, 4>, 24> patches;
};

// Finds a 24 patch chart in `bgr` with OpenCV's ColorChecker detector, and
// returns its patches times `scale`.
std::optional<Chart> FindChart(const cv::Mat &bgr, double scale);

// Each patch's mean per channel (red, mean green, blue) above black, over the
// middle 40% of each side.
std::vector<std::array<double, 3>> MeasurePatches(const Bayer &bayer,
                                                  const Chart &chart,
                                                  double black);

// CIE 1976 color difference between two 8 bit sRGB colors.
double DeltaE(const std::array<double, 3> &a, const std::array<double, 3> &b);

}  // namespace frc::vision::tuning

#endif  // FRC_VISION_CALIBRATION_TUNING_H_
