#ifndef FRC_VISION_CAMERA_KAYETON_CAMERA_H_
#define FRC_VISION_CAMERA_KAYETON_CAMERA_H_

#include <linux/uvcvideo.h>

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "absl/types/span.h"

#include "aos/util/status.h"
#include "frc/vision/camera_settings_generated.h"

namespace frc::vision {

// Controls KAYETON "Nori Xvision" UVC cameras, such as the KYT-U200-2034B
// AR0234 global shutter module.  They use a Sunplus "Gen60" USB bridge.
//
// These cameras expose the real sensor controls through a vendor UVC extension
// unit, not through the standard UVC controls.  That includes the exposure in
// microseconds, the analog gain, raw Bayer output, and triggering.  The
// standard UVC exposure control isn't in 100 us units and isn't linear.  The
// standard UVC gain control is a digital gain in the ISP.
//
// The camera keeps the values set here across USB resets, except where a
// method says otherwise.
//
// Writing the UVC auto_exposure or exposure_time_absolute control resets the
// shutter and gain here to 0, even if the control's value doesn't change.  That
// hands both back to the ISP.  Writing the UVC gain control doesn't.
class KayetonCamera {
 public:
  // The vendor extension unit's GUID, {0fb885c3-68c2-4547-90f7-8f47579d26ac},
  // in USB descriptor byte order.
  static constexpr std::array<uint8_t, 16> kExtensionUnitGuid = {
      0xc3, 0x85, 0xb8, 0x0f, 0xc2, 0x68, 0x47, 0x45,
      0x90, 0xf7, 0x8f, 0x47, 0x57, 0x9d, 0x26, 0xac};

  // Command numbers of the getters.  The matching setter is the getter + 1.
  enum class Command : uint8_t {
    kPwmFrequencyRatio = 0x00,
    kMultipleVideoSwap = 0x10,
    kVideoType = 0x12,
    kSensorRawInfo = 0x14,
    kSensorBlackLevel = 0x16,
    kSensorShutter = 0x18,
    kSensorGain = 0x1a,
    kSensorMirrorFlip = 0x1c,
    kLensCorrection = 0x1e,
    kSingleAutoWhiteBalance = 0x20,
    kSingleAutoExposure = 0x24,
    kImageOffset = 0x26,
    kWhiteBalanceGain = 0x28,
    kTriggerMode = 0x2a,
    kSoftTriggerFrequency = 0x2c,
    kTriggerCommand = 0x2e,
  };

  enum class VideoType : uint32_t {
    kColor = 0,
    kMono = 1,
    // 10 bit Bayer packed into the YUYV stream.  Each pixel is two bytes, and
    // its value is byte0 * 4 + (byte1 & 3).  The AR0234 module is GRBG.
    kRaw = 2,
  };

  enum class TriggerMode : uint32_t {
    kFreeRunning = 0,
    kSoftware = 1,
    kHardware = 2,
    kCommand = 3,
  };

  enum class MirrorFlip : uint32_t {
    kNormal = 0,
    kMirror = 1,
    kFlip = 2,
    kMirrorFlip = 3,
  };

  struct GainRange {
    uint32_t current;
    uint32_t min;
    uint32_t max;
    uint32_t step;
  };

  // Sends one UVCIOC_CTRL_QUERY.  Returns 0, or -1 with errno set, like ioctl.
  using Transport = std::function<int(struct uvc_xu_control_query *)>;

  // Returns a camera which uses `fd`, an open V4L2 device, or nullptr if the
  // device isn't a KAYETON camera.  `fd` must outlive the result.
  static std::unique_ptr<KayetonCamera> MaybeOpen(int fd);

  // Returns the ID of the vendor extension unit (kExtensionUnitGuid) on the
  // VideoControl interface.  `descriptors` is the device's raw USB descriptors,
  // as read from sysfs.  Returns nullopt if the unit isn't there, or if the
  // descriptors before it are malformed.
  static std::optional<uint8_t> FindExtensionUnit(
      absl::Span<const uint8_t> descriptors);

  KayetonCamera(uint8_t unit_id, Transport transport);

  // Returns the ISP firmware version, e.g. "13.07.00".
  [[nodiscard]] aos::Result<std::string> IspVersion();

  // The exposure time, in microseconds.  Setting it takes effect immediately
  // while streaming, or else when streaming next starts.  The UVC auto_exposure
  // control must be manual.  Otherwise the ISP's auto exposure overrides this.
  [[nodiscard]] aos::Result<uint32_t> SensorShutterUs();
  [[nodiscard]] aos::Status SetSensorShutterUs(uint32_t microseconds);

  // The sensor's analog gain.  On the AR0234 module this is 1 to 15, and it is
  // roughly linear.  15 is about 14.7x.
  [[nodiscard]] aos::Result<GainRange> SensorGain();
  [[nodiscard]] aos::Status SetSensorGain(uint32_t gain);

  [[nodiscard]] aos::Result<VideoType> GetVideoType();
  [[nodiscard]] aos::Status SetVideoType(VideoType type);

  [[nodiscard]] aos::Result<uint32_t> SensorBlackLevel();
  [[nodiscard]] aos::Status SetSensorBlackLevel(uint32_t level);

  [[nodiscard]] aos::Result<bool> LensCorrection();
  [[nodiscard]] aos::Status SetLensCorrection(bool enable);

  [[nodiscard]] aos::Result<MirrorFlip> SensorMirrorFlip();
  [[nodiscard]] aos::Status SetSensorMirrorFlip(MirrorFlip mirror_flip);

  [[nodiscard]] aos::Result<TriggerMode> GetTriggerMode();
  [[nodiscard]] aos::Status SetTriggerMode(TriggerMode mode);

  // The frame rate in TriggerMode::kSoftware, in Hz.
  [[nodiscard]] aos::Result<uint32_t> SoftTriggerFrequency();
  [[nodiscard]] aos::Status SetSoftTriggerFrequency(uint32_t hz);

  // Captures one frame in TriggerMode::kCommand.
  [[nodiscard]] aos::Status TriggerCommand();

  // The manual white balance gains.  All zero means auto white balance.
  [[nodiscard]] aos::Result<KayetonWhiteBalanceT> GetWhiteBalanceGain();
  [[nodiscard]] aos::Status SetWhiteBalanceGain(
      const KayetonWhiteBalanceT &gain);

  // Runs the ISP's auto exposure or auto white balance once.
  [[nodiscard]] aos::Status SingleAutoExposure();
  [[nodiscard]] aos::Status SingleAutoWhiteBalance();

  // Writes one 32 bit word of the camera's memory.  The ISP's registers are
  // memory mapped, so this is how to set them.  Memory can't be read back.
  //
  // The firmware doesn't check the address, so a bad one can crash the camera's
  // CPU.  Unplugging the camera recovers it.  Registers written this way are
  // volatile.
  [[nodiscard]] aos::Status WriteMemory(uint32_t address, uint32_t value);

  // The base address of the first ISP block, which has the main gamma table.
  static constexpr uint32_t kCdsp0Base = 0x90020000;
  // The lookup table type of the gamma table in that block.
  static constexpr uint8_t kGammaTableType = 7;

  // Loads the lookup table `type` of the ISP block at `block_base`.
  //
  // The firmware loads its own tables from flash when streaming starts, so load
  // this one after that.  Frames captured while a table is loading are
  // corrupted.
  [[nodiscard]] aos::Status LoadTable(uint32_t block_base, uint8_t type,
                                      absl::Span<const uint32_t> entries);

  // The gamma table.  Entry i is the 10 bit output for a 10 bit input of 4 * i.
  // The factory table brightens shadows.  It maps 0 to 20.
  static constexpr size_t kGammaTableSize = 256;
  using GammaTable = std::array<uint16_t, kGammaTableSize>;
  [[nodiscard]] aos::Status SetGammaTable(const GammaTable &table);

  // Which signal path feeds the gamma table.  Before the table, the ISP applies
  // these stages in order:
  //   1. White balance.
  //   2. The color matrix, in color only.
  //   3. A 2x gain, in color only.  SetDoubleGain turns it off.
  //   4. A fixed tone curve.
  // The tone curve has separate measurements for mono and color.  See
  // ToneTable.
  enum class ToneInput {
    kMono,
    // Color with the 2x gain off.
    kColor,
    // Color with the 2x gain on, which is the firmware's default.  Raw values
    // more than about 460 above black clip at the top of the tone curve.
    kColorDoubleGain,
  };

  // Returns the gamma table which makes the 8 bit output proportional to the
  // sensor signal after white balance:
  //
  //   output = gain * (10 bit raw value - black)
  //
  // The output clips at 255.
  static GammaTable LinearGammaTable(double gain,
                                     ToneInput input = ToneInput::kMono);

  // Returns the gamma table which makes the 8 bit output the sRGB encoding of
  // the LinearGammaTable(gain) output:
  //
  //   output = 255 * SrgbEncode(gain * (10 bit raw value - black) / 255)
  static GammaTable SrgbGammaTable(double gain,
                                   ToneInput input = ToneInput::kMono);

  // The sRGB transfer function (IEC 61966-2-1), for values in [0, 1].
  static double SrgbEncode(double linear);
  static double SrgbDecode(double encoded);

  // Sets the JPEG quality, from kMinJpegQuality to kMaxJpegQuality.  This is
  // the starting quality and the maximum.  The firmware adjusts the quality on
  // every frame.  It lowers it when the USB buffer overflows, down to
  // min(quality, 60), and slowly raises it again when it doesn't.
  //
  // The scale is the firmware's.  It scales its quality 50 table the way
  // libjpeg does, and 95 here is about 92 by libjpeg's estimate.  The factory
  // maximum is about 71, on both scales.
  //
  // The quality is stored in RAM, so it lasts until the camera is unplugged.
  static constexpr uint8_t kMinJpegQuality = 50;
  static constexpr uint8_t kMaxJpegQuality = 95;
  [[nodiscard]] aos::Status SetJpegQuality(uint8_t quality);

  // Sets the ISP's spatial noise filter.  Starting the stream resets it to the
  // factory's, which is FULL.
  [[nodiscard]] aos::Status SetNoiseFilter(KayetonNoiseFilter filter);

  // Turns off the ISP's edge sharpening.  Writing the UVC sharpness control or
  // starting the stream turns it back on.
  [[nodiscard]] aos::Status DisableSharpening();

  // Turns the ISP's 2x gain before the tone curve on or off.  The firmware
  // turns it on for color, and off for mono, at every stream start, format
  // commit and video type change.
  [[nodiscard]] aos::Status SetDoubleGain(bool enable);
  // The register with the 2x gain, which is bit 0, and its factory value.
  static constexpr uint32_t kDoubleGainRegister = 0x90020130;
  static constexpr uint32_t kDoubleGainFactory = 0x11440003;

  // The ISP's color correction matrix, row major.  It is applied to RGB after
  // white balance.  Starting the stream loads the factory matrix.
  using ColorMatrix = std::array<double, 9>;
  // The factory matrix in firmware 13.07.00.
  static constexpr ColorMatrix kFactoryColorMatrix = {
      109 / 64.0, -39 / 64.0, -6 / 64.0,   //
      -16 / 64.0, 92 / 64.0,  -12 / 64.0,  //
      -1 / 64.0,  -38 / 64.0, 103 / 64.0};
  // Sets the matrix.  Entries are rounded to the nearest 1/64.  Returns an
  // error if any isn't in [-4, 255 / 64].
  [[nodiscard]] aos::Status SetColorMatrix(const ColorMatrix &matrix);

  // Writes a 16 bit register of the image sensor over its I2C bus.  The
  // firmware doesn't check the address, and registers can't be read back.
  //
  // Starting the stream reloads the sensor's registers from flash.
  // SetSensorGain and SetSensorShutterUs write some of them too.  So write
  // registers after any of those.
  [[nodiscard]] aos::Status WriteSensorRegister(uint16_t address,
                                                uint16_t value);

  // The AR0234's analog gain register, R0x3060.  Bits 5:4 select 1x, 2x, 4x or
  // 8x.  Bits 3:0 select a fine gain, which multiplies that.  SetSensorGain
  // writes this register too.
  static constexpr uint16_t kAnalogGainRegister = 0x3060;
  // The measured fine gain for each value of bits 3:0.  0 and 1 give the same
  // gain.
  static constexpr std::array<double, 16> kFineAnalogGains = {
      1.000, 1.002, 1.049, 1.108, 1.125, 1.154, 1.229, 1.275,
      1.296, 1.365, 1.456, 1.494, 1.546, 1.665, 1.767, 1.822};
  static constexpr double kMinAnalogGain = 1.0;
  static constexpr double kMaxAnalogGain = 8.0 * 1.822;
  // Returns the register value whose gain is closest to `gain` on a log scale,
  // and the gain that value gives.
  static std::pair<uint16_t, double> AnalogGainCode(double gain);
  // Sets the analog gain to the closest available step.  Returns that step's
  // gain, or an error if `gain` isn't in [kMinAnalogGain, kMaxAnalogGain].
  [[nodiscard]] aos::Result<double> SetAnalogGain(double gain);

  // The AR0234's digital gain registers.  There is a global gain, and one for
  // each color channel, and they multiply together.  Green1 is the green next
  // to red, and Green2 is the green next to blue.  Each is 4.7 fixed point, so
  // 128 is 1.0.
  //
  // These gains act on the sensor's 10 bit output.  The result still clips at
  // the sensor's maximum, and no information is added.  The ISP's white balance
  // and tone curve gains do the same thing later on.
  static constexpr uint16_t kGlobalDigitalGainRegister = 0x305e;
  static constexpr uint16_t kGreen1DigitalGainRegister = 0x3056;
  static constexpr uint16_t kBlueDigitalGainRegister = 0x3058;
  static constexpr uint16_t kRedDigitalGainRegister = 0x305a;
  static constexpr uint16_t kGreen2DigitalGainRegister = 0x305c;
  static constexpr double kMaxDigitalGain = 2047 / 128.0;
  // Set the global gain, and the gain of each color.  Gains are rounded to the
  // nearest 1/128.  They return an error if one isn't in [0, kMaxDigitalGain].
  [[nodiscard]] aos::Status SetDigitalGain(double gain);
  [[nodiscard]] aos::Status SetColorGains(const KayetonColorGainsT &gains);

  // The camera has 1 MB of flash for user data, as 256 blocks of 4 KB.  It
  // survives firmware updates.
  static constexpr size_t kUserDataBlockSize = 4096;
  static constexpr uint32_t kUserDataBlocks = 256;
  // Returns all kUserDataBlockSize bytes of `block`.
  [[nodiscard]] aos::Result<std::vector<uint8_t>> ReadUserData(uint32_t block);
  // Erases `block`, and writes `data` to the start of it.  The rest of the
  // block reads as 0xff.  Returns an error if `data` is longer than a block.
  [[nodiscard]] aos::Status WriteUserData(uint32_t block,
                                          absl::Span<const uint8_t> data);

  // Sends a getter, and returns its four uint32 results.  This is public for
  // experimenting with commands which aren't wrapped above.
  [[nodiscard]] aos::Result<std::array<uint32_t, 4>> Get(
      uint8_t command, absl::Span<const uint32_t> arguments = {});
  // Sends a setter.  `command` must be odd, as the setters are.
  [[nodiscard]] aos::Status Set(uint8_t command,
                                absl::Span<const uint32_t> arguments);

 private:
  using Packet = std::array<uint8_t, 20>;

  static Packet MakePacket(uint8_t command_class, uint8_t command,
                           absl::Span<const uint32_t> arguments);

  // Runs one UVC query on the command selector.
  [[nodiscard]] aos::Status Query(uint8_t query, Packet *packet);
  // Runs one UVC query on `selector`.
  [[nodiscard]] aos::Status QueryData(uint8_t selector, uint8_t query,
                                      absl::Span<uint8_t> data);

  // Sends a flash command for `address`, and reads back the reply.
  [[nodiscard]] aos::Status FlashCommand(uint8_t command, uint32_t address);

  // Returns the gamma table which makes the 8 bit output
  // encode(gain * (raw - black)).  `encode` maps a linear 8 bit value, which
  // may be above 255, to the 8 bit output.
  static GammaTable ToneTable(double gain, double (*encode)(double),
                              ToneInput input);

  [[nodiscard]] aos::Result<uint32_t> GetOne(Command command);
  [[nodiscard]] aos::Status SetOne(Command command, uint32_t value);

  const uint8_t unit_id_;
  const Transport transport_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CAMERA_KAYETON_CAMERA_H_
