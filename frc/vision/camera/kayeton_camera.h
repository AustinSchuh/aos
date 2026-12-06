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

namespace frc::vision {

// Controls KAYETON "Nori Xvision" UVC cameras (Sunplus "Gen60" USB bridge),
// such as the KYT-U200-2034B AR0234 global shutter module.
//
// These cameras expose the real sensor controls (exposure in microseconds,
// analog gain, raw Bayer output, triggering, ...) through a vendor UVC
// extension unit rather than through the standard UVC controls.  The standard
// UVC exposure control on these cameras is in neither 100 us units nor
// linear, and the standard UVC gain control is a digital ISP gain.
//
// The protocol was reverse engineered by tracing the vendor's
// libNori_Xvision_Std.so (SDK 10.00.06).  Every command is a 20 byte
// SET_CUR on selector 1 of the extension unit, optionally followed by a
// GET_CUR of the same 20 bytes to read the reply:
//
//   byte 0      command; a getter is even and its setter is getter + 1.
//   byte 1      command class; 0x02 for every parameter below.
//   byte 2      0x01.
//   byte 3      0x00.
//   bytes 4-19  up to four little-endian uint32 arguments or results.
//
// The camera echoes bytes 0-3 in its reply.  Values written are retained by
// the camera across USB resets.
//
// Writing the UVC auto_exposure or exposure_time_absolute controls (even with
// their current value) resets the shutter and gain here to 0, which hands
// them back to the ISP.  The UVC gain control doesn't.
class KayetonCamera {
 public:
  // GUID of the vendor extension unit, in USB descriptor byte order
  // ({0fb885c3-68c2-4547-90f7-8f47579d26ac}).
  static constexpr std::array<uint8_t, 16> kExtensionUnitGuid = {
      0xc3, 0x85, 0xb8, 0x0f, 0xc2, 0x68, 0x47, 0x45,
      0x90, 0xf7, 0x8f, 0x47, 0x57, 0x9d, 0x26, 0xac};

  // Command numbers (getters; add 1 for the matching setter).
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
    // 10 bit Bayer (GRBG on the AR0234 module) packed into the YUYV stream:
    // each pixel is two bytes, value = byte0 * 4 + (byte1 & 3).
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

  // 64 is 1.0x; all zero selects the ISP's auto white balance.
  struct WhiteBalanceGain {
    uint32_t red;
    uint32_t green;
    uint32_t blue;

    bool operator==(const WhiteBalanceGain &) const = default;
  };

  // Sends one UVCIOC_CTRL_QUERY; returns 0 or -1 with errno set, like ioctl.
  using Transport = std::function<int(struct uvc_xu_control_query *)>;

  // Returns a camera for the already opened V4L2 device fd if it is a
  // KAYETON camera, or nullptr otherwise.  fd must outlive the result.
  static std::unique_ptr<KayetonCamera> MaybeOpen(int fd);

  // Returns the extension unit ID with kExtensionUnitGuid on the
  // VideoControl interface in the raw USB descriptors (as read from sysfs),
  // if there is one.
  static std::optional<uint8_t> FindExtensionUnit(
      absl::Span<const uint8_t> descriptors);

  KayetonCamera(uint8_t unit_id, Transport transport);

  // Returns the ISP firmware version string, e.g. "13.07.00".
  [[nodiscard]] aos::Result<std::string> IspVersion();

  // Exposure time, in microseconds.  Takes effect immediately while
  // streaming, or when streaming next starts.  The UVC auto_exposure control
  // must be manual or the ISP's auto exposure overrides it.
  [[nodiscard]] aos::Result<uint32_t> SensorShutterUs();
  [[nodiscard]] aos::Status SetSensorShutterUs(uint32_t microseconds);

  // Analog sensor gain.  On the AR0234 module this is 1-15, roughly linear
  // (setting 15 is ~14.7x).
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

  // Frame rate, in Hz, used in TriggerMode::kSoftware.
  [[nodiscard]] aos::Result<uint32_t> SoftTriggerFrequency();
  [[nodiscard]] aos::Status SetSoftTriggerFrequency(uint32_t hz);

  // Captures one frame in TriggerMode::kCommand.
  [[nodiscard]] aos::Status TriggerCommand();

  // Manual white balance gains; all zero means the ISP's auto white balance.
  [[nodiscard]] aos::Result<WhiteBalanceGain> GetWhiteBalanceGain();
  [[nodiscard]] aos::Status SetWhiteBalanceGain(const WhiteBalanceGain &gain);

  // Runs the ISP's auto exposure / auto white balance once.
  [[nodiscard]] aos::Status SingleAutoExposure();
  [[nodiscard]] aos::Status SingleAutoWhiteBalance();

  // The ISP (Sunplus "CDSP") is controlled by memory mapped registers, which
  // the camera lets the host write (but not read) with class 1 command 1:
  //   bytes 0-3   01 01 00 00
  //   bytes 4-7   address
  //   bytes 8-11  value, stored with a single 32 bit write.
  // The firmware doesn't check the address, so this can crash the camera's
  // CPU; unplugging the camera recovers it.  Registers written this way are
  // volatile.
  [[nodiscard]] aos::Status WriteMemory(uint32_t address, uint32_t value);

  // Base address of the first ISP block, which has the main gamma table.
  static constexpr uint32_t kCdsp0Base = 0x90020000;
  // Lookup table type of the gamma table in kCdsp0Base.
  static constexpr uint8_t kGammaTableType = 7;

  // Loads a lookup table through an ISP block's table port: (type << 8) | 3
  // goes to base + 0xf0, the start index to base + 0xf4, then each entry to
  // base + 0xf8, and 0 to base + 0xf0 closes the port.
  //
  // The firmware loads its tables from flash when streaming starts, so a
  // table loaded before then is overwritten.  Frames captured while a table
  // is loading are corrupted.
  [[nodiscard]] aos::Status LoadTable(uint32_t block_base, uint8_t type,
                                      absl::Span<const uint32_t> entries);

  // Gamma table: entry i is the 10 bit output for a 10 bit input of 4 * i.
  // The factory table brightens shadows (it maps 0 to 20).
  static constexpr size_t kGammaTableSize = 256;
  using GammaTable = std::array<uint16_t, kGammaTableSize>;
  [[nodiscard]] aos::Status SetGammaTable(const GammaTable &table);

  // What feeds the gamma table.  The ISP's path to it is: white balance,
  // then (in color) the color matrix, then (in color, unless turned off; see
  // SetDoubleGain) a 2x gain, then a fixed, level dependent curve (raw 70
  // above black becomes ~276, raw 490 ~765, topping out at ~950).  The curve
  // is the same in mono and color within ~5%, except in the shadows, where
  // color's is ~13% lower; each was measured on firmware 13.07.00 with the
  // UVC image controls at their defaults.
  enum class ToneInput {
    kMono,
    // Color with the 2x gain off.
    kColor,
    // Color with the firmware's 2x gain: raw values over ~460 above black
    // reach the top of the curve and clip.
    kColorDoubleGain,
  };

  // Returns the gamma table that makes the 8 bit output proportional to the
  // sensor signal (after white balance): output = gain * (10 bit raw value
  // above black), clipping at 255.  After the table the ISP maps its output
  // c to 1.11 * (c - 34) / 4; this inverts that and the curve before it.
  static GammaTable LinearGammaTable(double gain,
                                     ToneInput input = ToneInput::kMono);

  // Returns the gamma table whose 8 bit output is the sRGB encoding of the
  // LinearGammaTable(gain) image: 255 * sRGB(gain * raw / 255).
  static GammaTable SrgbGammaTable(double gain,
                                   ToneInput input = ToneInput::kMono);

  // The sRGB transfer function (IEC 61966-2-1), for values in [0, 1].
  static double SrgbEncode(double linear);
  static double SrgbDecode(double encoded);

  // JPEG quality, on the firmware's scale (it scales its quality 50 table
  // the way libjpeg does, so 95 here comes out as ~92 by libjpeg's
  // estimate).  The firmware adjusts the quality every frame, backing off
  // when the USB buffer overflows and creeping back up when it doesn't, so
  // this sets the starting point and the maximum; the minimum it may back off
  // to is min(quality, 60).  The factory maximum is ~71 (libjpeg ~71).
  // Stored in RAM, so it lasts until the camera is unplugged.
  static constexpr uint8_t kMinJpegQuality = 50;
  static constexpr uint8_t kMaxJpegQuality = 95;
  [[nodiscard]] aos::Status SetJpegQuality(uint8_t quality);

  // The ISP's spatial noise filter is two stages in series, enabled by bits 0
  // and 1 of the register at 0x90020968 (factory 0x23: both on; bit 5 has no
  // visible effect).  Starting the stream resets it.
  enum class NoiseFilter { kOff, kMedium, kFull };
  [[nodiscard]] aos::Status SetNoiseFilter(NoiseFilter filter);

  // Turns the ISP's edge sharpening off by zeroing its 8 edge gains (bytes at
  // 0x9002091a-0x9002091d and 0x90020946-0x90020949).  The UVC sharpness
  // control sets each gain to its factory value plus (sharpness - 128),
  // clamped to [0, 255], so its minimum of 14 leaves the largest one at 14.
  // Writing the UVC sharpness control or starting the stream sets them
  // again.
  [[nodiscard]] aos::Status DisableSharpening();

  // Turns the ISP's 2x gain in front of its tone curve on or off: bit 0 of
  // 0x90020130, which the firmware sets for color at every stream start,
  // format commit and video type change (and clears for mono).  Memory can't
  // be read back, so this writes the register's factory value, 0x11440003,
  // with bit 0 as asked; the firmware only ever changes bit 0.
  [[nodiscard]] aos::Status SetDoubleGain(bool enable);
  static constexpr uint32_t kDoubleGainRegister = 0x90020130;
  static constexpr uint32_t kDoubleGainFactory = 0x11440003;

  // The ISP's colour correction matrix, row major, applied to RGB after
  // white balance.  Each entry is a 9 bit two's complement value with 64
  // meaning 1.0.  Starting the stream loads the factory matrix.
  using ColorMatrix = std::array<double, 9>;
  // Factory matrix (firmware 13.07.00), in units of 1.0.
  static constexpr ColorMatrix kFactoryColorMatrix = {
      109 / 64.0, -39 / 64.0, -6 / 64.0,   //
      -16 / 64.0, 92 / 64.0,  -12 / 64.0,  //
      -1 / 64.0,  -38 / 64.0, 103 / 64.0};
  // Entries are rounded to the nearest 1/64, and must be in [-4, 255 / 64].
  [[nodiscard]] aos::Status SetColorMatrix(const ColorMatrix &matrix);

  // Writes a 16 bit register of the image sensor over its I2C bus, with class
  // 2 command 1 (bytes 0-3 01 02 00 00, then the register address and value
  // as 32 bit little endian words).  The firmware doesn't check the address.
  // Starting the stream reloads the sensor's register list from flash, and
  // SetSensorGain and SetSensorShutterUs write some registers too, so write
  // after those.  Reading sensor registers back isn't supported.
  [[nodiscard]] aos::Status WriteSensorRegister(uint16_t address,
                                                uint16_t value);

  // The AR0234's analog gain register (R0x3060): bits 5:4 pick 1x, 2x, 4x
  // or 8x, and bits 3:0 a fine gain within the octave.  kFineAnalogGains is
  // the measured fine gain for each value of bits 3:0 (0 and 1 are the
  // same).  SetSensorGain(n) writes this register too.
  static constexpr uint16_t kAnalogGainRegister = 0x3060;
  static constexpr std::array<double, 16> kFineAnalogGains = {
      1.000, 1.002, 1.049, 1.108, 1.125, 1.154, 1.229, 1.275,
      1.296, 1.365, 1.456, 1.494, 1.546, 1.665, 1.767, 1.822};
  static constexpr double kMinAnalogGain = 1.0;
  static constexpr double kMaxAnalogGain = 8.0 * 1.822;
  // Returns the register value whose gain is closest to gain (on a log
  // scale), and the gain it gives.
  static std::pair<uint16_t, double> AnalogGainCode(double gain);
  // Sets the analog gain to the closest available step, and returns that
  // gain.  gain must be in [kMinAnalogGain, kMaxAnalogGain].
  [[nodiscard]] aos::Result<double> SetAnalogGain(double gain);

  // The AR0234's digital gains: a global one (R0x305E) and one per colour
  // channel (green next to red R0x3056, blue R0x3058, red R0x305A, green
  // next to blue R0x305C), all multiplied together.  Each is 4.7 fixed
  // point (128 is 1.0).  They act on the sensor's 10 bit output, so the
  // result still clips at the sensor's maximum, and they add no
  // information: they're the same as the ISP's white balance and tone curve
  // gains, applied before the ISP.
  static constexpr uint16_t kGlobalDigitalGainRegister = 0x305e;
  static constexpr uint16_t kGreen1DigitalGainRegister = 0x3056;
  static constexpr uint16_t kBlueDigitalGainRegister = 0x3058;
  static constexpr uint16_t kRedDigitalGainRegister = 0x305a;
  static constexpr uint16_t kGreen2DigitalGainRegister = 0x305c;
  static constexpr double kMaxDigitalGain = 2047 / 128.0;
  // Gains are rounded to the nearest 1/128 and must be in
  // [0, kMaxDigitalGain].
  [[nodiscard]] aos::Status SetDigitalGain(double gain);
  struct ColorGains {
    double red = 1.0;
    double green = 1.0;
    double blue = 1.0;
    bool operator==(const ColorGains &) const = default;
  };
  [[nodiscard]] aos::Status SetColorGains(const ColorGains &gains);

  // The camera has 1 MB of flash for user data, in 256 blocks of 4 KB, which
  // survives firmware updates.  Class 3 commands access it:
  //   00 03 00 00 <address>  then 512 bytes from selector 5: read.
  //   03 03 00 00 <address>  erase the 4 KB block at address.
  //   01 03 00 00 <address>  then 512 bytes to selector 5: program.
  // Each command is followed by a GET_CUR of the 20 byte reply, like the
  // vendor library does.  Block n is at flash address 0x100000 + n * 0x1000;
  // the firmware is below that, so these only accept block numbers.
  static constexpr size_t kUserDataBlockSize = 4096;
  static constexpr uint32_t kUserDataBlocks = 256;
  [[nodiscard]] aos::Result<std::vector<uint8_t>> ReadUserData(uint32_t block);
  // Erases block and writes data (at most kUserDataBlockSize bytes) to the
  // start of it; the rest of the block reads as 0xff.
  [[nodiscard]] aos::Status WriteUserData(uint32_t block,
                                          absl::Span<const uint8_t> data);

  // Sends a getter and returns the four uint32 results.  Exposed for
  // experimenting with commands not wrapped above.
  [[nodiscard]] aos::Result<std::array<uint32_t, 4>> Get(
      uint8_t command, absl::Span<const uint32_t> arguments = {});
  // Sends a setter (command must be the setter, i.e. odd).
  [[nodiscard]] aos::Status Set(uint8_t command,
                                absl::Span<const uint32_t> arguments);

 private:
  using Packet = std::array<uint8_t, 20>;

  static Packet MakePacket(uint8_t command_class, uint8_t command,
                           absl::Span<const uint32_t> arguments);

  // Runs one UVC query on selector 1.
  [[nodiscard]] aos::Status Query(uint8_t query, Packet *packet);
  // Runs one UVC query on any selector.
  [[nodiscard]] aos::Status QueryData(uint8_t selector, uint8_t query,
                                      absl::Span<uint8_t> data);

  // Sends a class 3 (flash) command for address and reads back the reply.
  [[nodiscard]] aos::Status FlashCommand(uint8_t command, uint32_t address);

  // Returns the gamma table whose 8 bit output is encode(gain * raw), where
  // encode maps a linear 8 bit value (which may be above 255) to the 8 bit
  // output.  See LinearGammaTable.
  static GammaTable ToneTable(double gain, double (*encode)(double),
                              ToneInput input);

  [[nodiscard]] aos::Result<uint32_t> GetOne(Command command);
  [[nodiscard]] aos::Status SetOne(Command command, uint32_t value);

  const uint8_t unit_id_;
  const Transport transport_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CAMERA_KAYETON_CAMERA_H_
