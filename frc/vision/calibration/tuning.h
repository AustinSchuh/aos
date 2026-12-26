#ifndef FRC_VISION_CALIBRATION_TUNING_H_
#define FRC_VISION_CALIBRATION_TUNING_H_

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "opencv2/core.hpp"

// The math for the Exposure tab, which sets up a KAYETON camera from the
// AprilTags it sees.  This measures the white ring and the black border of each
// tag in a raw Bayer image (ImageFormat::BAYER_GRBG10).  From those, it finds
// the analog gain, white balance and white level to use.  It can also find a
// color matrix from a color chart with 24 patches.
//
// Raw values are proportional to the light above the black level.  That lets us
// solve for the settings directly, instead of by iterating on the processed
// image.
//
// Raw values are 10 bits.  They include the black level, unless a comment says
// "above black".
namespace frc::vision::tuning {

// The AR0234's black level, which is the raw value without any light, and the
// value where it saturates.  Both were measured.
inline constexpr double kDefaultBlack = 42.0;
inline constexpr int kSaturated = 1020;
// The number of values that a raw pixel can have.
inline constexpr int kLevels = 1024;

// A raw image from a KAYETON camera.  Each pixel is two bytes, and its 10 bit
// value is byte0 * 4 + (byte1 & 3).  The pattern is GRBG, so even rows are
// green and red, and odd rows are blue and green.
struct Bayer {
  const uint8_t *data;
  int cols;
  int rows;

  // Returns the raw value of the pixel at column `x` and row `y`.
  int At(int x, int y) const {
    const uint8_t *p = data + 2 * (static_cast<size_t>(y) * cols + x);
    return p[0] * 4 + (p[1] & 3);
  }
};

// The Bayer channels.  Each one's value is its place in the 2x2 block:
//   (row & 1) * 2 + (column & 1)
enum Channel : int { kGr = 0, kR = 1, kB = 2, kGb = 3 };

// Returns an 8 bit gray image at half size, with one pixel for each 2x2 block.
// `white` is the value above black that becomes 255.  A square root curve
// brightens the dark parts, so that dim tags still show.  Use this to find
// tags, and not to measure them.
cv::Mat HalfGray(const Bayer &bayer, double black, double white);

// Returns an 8 bit BGR image at half size, sRGB encoded.  `white_balance` is
// the gain for red, green and blue, where 64 is 1.0.  `white` is the value
// above black, after white balance, that becomes 255.
cv::Mat HalfColor(const Bayer &bayer, double black, double white,
                  const std::array<int, 3> &white_balance);

// A 36h11 AprilTag in an image.  The corners are in full size pixels, clockwise
// from the top left.  The middle of the first pixel is at (0, 0), as in OpenCV.
struct Tag {
  int id = 0;
  std::array<cv::Point2f, 4> corners;
};

// Finds the 36h11 tags in `gray`.  `scale` is how many times larger the full
// size image is, so it's 2 for one from HalfGray().
std::vector<Tag> FindTags(const cv::Mat &gray, double scale);

// Statistics of the raw values from one Bayer channel, in part of an image.
struct ChannelStats {
  std::array<uint32_t, kLevels> histogram{};
  uint64_t count = 0;
  double mean = 0;
  // The fraction of pixels at or above kSaturated.
  double saturated = 0;
  // The 99.9th percentile.
  int p999 = 0;
};

// The raw values of a tag's white ring and black border, for each Bayer
// channel.
struct TagMeasurement {
  Tag tag;
  std::array<ChannelStats, 4> white;
  std::array<ChannelStats, 4> black;
  // The mean length of the tag's sides, in pixels.
  double side_px = 0;
};

// Measures `tag` in the image that it was found in.
TagMeasurement MeasureTag(const Bayer &bayer, const Tag &tag);

// Returns the gain of one of the 64 analog gain codes.  Codes are the same as
// in the sensor's register R0x3060, (coarse << 4) | fine.
double AnalogGainOfCode(int code);
// Returns the code with the gain closest to `gain`.
int AnalogGainCodeOf(double gain);

// Returns how much of the sensor's range the tags' white uses, from 0 at
// `black` to 1 at kSaturated.  This is the 99.9th percentile of the brightest
// channel of the brightest tag.  The tags were measured at the gain
// `measured_gain`, and this predicts the answer for `gain`.
double TagWhiteFraction(const std::vector<TagMeasurement> &tags, double black,
                        double measured_gain, double gain);

// Returns the code for the highest analog gain that keeps TagWhiteFraction() at
// or below `target`.  Returns code 0 if they are all above it, and nullopt if
// there are no tags.
std::optional<int> MostGainCode(const std::vector<TagMeasurement> &tags,
                                double black, double measured_gain,
                                double target);

// Finds the white balance that makes the tags' white rings neutral.  Returns
// the gains for red, green and blue, where 64 is 1.0.  Green is always 64.
// Returns nullopt if every tag is clipped or too dark.
std::optional<std::array<int, 3>> SolveWhiteBalance(
    const std::vector<TagMeasurement> &tags, double black);

// Finds the white level that makes the brightest tag's white come out at
// `target_out`, from 0 to 255, in the sRGB encoded image.  The white level is
// the raw value above black, after white balance, that becomes 255.  Returns
// nullopt if there is no tag brighter than black.
std::optional<double> SolveWhiteLevel(const std::vector<TagMeasurement> &tags,
                                      double black,
                                      const std::array<int, 3> &white_balance,
                                      double target_out);

// The sRGB transfer function and its inverse.  Both take and return 0 to 1.
double SrgbEncode(double linear);
double SrgbDecode(double encoded);

// Multiplies a column of red, green and blue.  It's indexed by [output][input].
using ColorMatrix = std::array<std::array<double, 3>, 3>;

// Processes a demosaiced raw image like the camera's ISP does, up to the sRGB
// curve.
//
// `bgr` is changed in place.  It has 3 channels of floats, in OpenCV's blue,
// green, red order.  They start as raw values above black.  They end as linear
// light, where 1.0 is white, and aren't clipped to that.
//
// `white_balance` is the gain for red, green and blue, where 64 is 1.0.
// `matrix` is applied after it.  `white_level` is the value which then becomes
// 1.0.
void ProcessRaw(const std::array<int, 3> &white_balance,
                const ColorMatrix &matrix, double white_level, double black,
                cv::Mat *bgr);

// Makes the preview from a demosaiced raw image.  This does the same as
// ProcessRaw(), and then sRGB encodes it and converts it to I420.
//
// `bgr16` has 3 channels of 16 bit raw values in blue, green, red order,
// including the black level.  Its width and height must be even.  `i420` needs
// room for rows * cols * 3 / 2 bytes.  It's full range BT.601, which is what
// the camera's JPEG frames decode to.
void RawToI420(const cv::Mat &bgr16, const std::array<int, 3> &white_balance,
               const ColorMatrix &matrix, double white_level, double black,
               uint8_t *i420);

// The colors of the ColorChecker's 24 patches, as 8 bit sRGB.  These are the
// 2005 values.  They go row by row, with 18 colors and then 6 grays from white
// to black.
extern const std::array<std::array<uint8_t, 3>, 24> kColorChecker;

// Finds the color matrix that best maps `camera` to `reference`, by weighted
// least squares.  Each row of the matrix adds up to 1, so white stays white.
//
// Both have a linear red, green and blue for each patch.  `camera` is white
// balanced, and scaled so that the white patch's green matches `reference`.
// `weights` has the weight of each patch.
ColorMatrix FitColorMatrix(const std::vector<std::array<double, 3>> &camera,
                           const std::vector<std::array<double, 3>> &reference,
                           const std::vector<double> &weights);

// Rounds `matrix` to what the ISP can use, which is steps of 1/64 from -4 to
// 255/64.  The sum of each row stays the same, to the nearest 1/64, unless that
// would go past those limits.
ColorMatrix RoundForIsp(const ColorMatrix &matrix);

// A color chart that was found in an image.  This has the corners of each patch
// in full size pixels, in the order of kColorChecker.
struct Chart {
  std::array<std::array<cv::Point2f, 4>, 24> patches;
};

// Finds a chart with 24 patches in `bgr`, or returns nullopt.  `scale` is how
// many times larger the full size image is.
std::optional<Chart> FindChart(const cv::Mat &bgr, double scale);

// Returns the mean red, green and blue of each patch, above black.  This only
// uses the middle 40% of the patch's width and height, to stay away from its
// edges.
std::vector<std::array<double, 3>> MeasurePatches(const Bayer &bayer,
                                                  const Chart &chart,
                                                  double black);

// Returns the CIE 1976 color difference between two colors.  They're sRGB, from
// 0 to 255.
double DeltaE(const std::array<double, 3> &a, const std::array<double, 3> &b);

}  // namespace frc::vision::tuning

#endif  // FRC_VISION_CALIBRATION_TUNING_H_
