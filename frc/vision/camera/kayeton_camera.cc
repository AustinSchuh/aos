#include "frc/vision/camera/kayeton_camera.h"

#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <limits>
#include <string_view>
#include <utility>

#include "absl/log/absl_check.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"

#include "aos/util/file.h"
#include "aos/util/status.h"

namespace frc::vision {
namespace {

// The vendor protocol
//
// This was reverse engineered by tracing the vendor's libNori_Xvision_Std.so
// (SDK 10.00.06).  Every command is a SET_CUR of 20 bytes on selector 1 of the
// extension unit.  A GET_CUR of the same 20 bytes then reads the reply, for the
// commands which have one.
//
//   byte 0      The command.  A getter is even, and its setter is getter + 1.
//   byte 1      The command class.
//   byte 2      0x01 for the parameter commands, and 0x00 for all others.
//   byte 3      0x00.
//   bytes 4-19  Up to four little-endian uint32 arguments or results.
//
// The camera echoes bytes 0 to 3 in its reply.

// UVC request codes (UVC 1.5 table A-8).
constexpr uint8_t kUvcSetCur = 0x01;
constexpr uint8_t kUvcGetCur = 0x81;

// The selector for commands.  It's the only one the vendor library uses for
// them.
constexpr uint8_t kCommandSelector = 1;

// Class 2 commands get and set the parameters in KayetonCamera::Command.
constexpr uint8_t kParameterClass = 0x02;

// Class 1 command 1 writes a word of memory.  The arguments are the address and
// the value, and the firmware stores the value with a single 32 bit write.
constexpr uint8_t kMemoryClass = 0x01;
constexpr uint8_t kWriteMemoryCommand = 0x01;

// Class 2 command 1, with byte 2 cleared, writes an image sensor register.  The
// arguments are the register's address and the value.
constexpr uint8_t kWriteSensorRegisterCommand = 0x01;

// Class 3 commands access the user data flash.  The argument is the flash
// address.  Each command is followed by a GET_CUR of the reply, as the vendor
// library does.
//   kFlashRead     Then a GET_CUR on kFlashDataSelector reads 512 bytes.
//   kFlashProgram  Then a SET_CUR on kFlashDataSelector writes 512 bytes.
//   kFlashErase    Erases the 4 KB block at the address.
constexpr uint8_t kFlashClass = 0x03;
constexpr uint8_t kFlashRead = 0x00;
constexpr uint8_t kFlashProgram = 0x01;
constexpr uint8_t kFlashErase = 0x03;
constexpr uint8_t kFlashDataSelector = 5;
constexpr size_t kFlashChunkSize = 512;
// The flash address of user data block 0.  The firmware is below it.
constexpr uint32_t kUserDataBase = 0x100000;

// The noise filter register.  It has two filter stages in series, which bits 0
// and 1 enable.  The factory value is 0x23, with both on.  Bit 5 has no visible
// effect, so it's left as it was.
constexpr uint32_t kNoiseFilterAddress = 0x90020968;
constexpr uint32_t kNoiseFilterBase = 0x20;

// The words which hold the 8 edge sharpening gains.  The gains are the bytes at
// 0x9002091a to 0x9002091d and 0x90020946 to 0x90020949.  The other bytes of
// these words are 0 in the firmware's list of registers to load at stream
// start, so it's safe to zero whole words.
constexpr uint32_t kSharpeningGainWords[] = {0x90020918, 0x9002091c, 0x90020944,
                                             0x90020948};

// The color correction matrix has an enable register, and then 9 coefficients.
// Each is 9 bit two's complement, with 64 meaning 1.0.  They are packed two to
// a word, with the first in the low half.
constexpr uint32_t kColorMatrixEnableAddress = 0x90020320;
constexpr uint32_t kColorMatrixAddress = 0x90020324;

// The RAM address of the firmware's JpegQuality, in firmware 13.07.00.  The
// next three bytes are JpegDefCompQuality, JpegMaxCompQuality and
// JpegMinCompQuality.
constexpr uint32_t kJpegQualityAddress = 0x00200d90;

// The registers for loading a lookup table, relative to an ISP block's base.
constexpr uint32_t kTablePortControl = 0xf0;
constexpr uint32_t kTablePortIndex = 0xf4;
constexpr uint32_t kTablePortData = 0xf8;

// USB descriptor constants.
constexpr uint8_t kDescriptorTypeInterface = 0x04;
constexpr uint8_t kDescriptorTypeCsInterface = 0x24;
constexpr uint8_t kInterfaceClassVideo = 0x0e;
constexpr uint8_t kInterfaceSubclassVideoControl = 0x01;
constexpr uint8_t kVcExtensionUnit = 0x06;

uint8_t SetterFor(KayetonCamera::Command command) {
  return static_cast<uint8_t>(command) | 1;
}

}  // namespace

std::unique_ptr<KayetonCamera> KayetonCamera::MaybeOpen(int fd) {
  struct stat st;
  if (fstat(fd, &st) != 0 || !S_ISCHR(st.st_mode)) {
    return nullptr;
  }
  // /sys/dev/char/M:m/device is the USB interface.  Its parent is the USB
  // device, which has the raw descriptors.
  const std::optional<std::string> descriptors =
      aos::util::MaybeReadFileToString(
          absl::StrCat("/sys/dev/char/", major(st.st_rdev), ":",
                       minor(st.st_rdev), "/device/../descriptors"));
  if (!descriptors.has_value()) {
    return nullptr;
  }
  const std::optional<uint8_t> unit_id = FindExtensionUnit(
      absl::Span(reinterpret_cast<const uint8_t *>(descriptors->data()),
                 descriptors->size()));
  if (!unit_id.has_value()) {
    return nullptr;
  }
  return std::make_unique<KayetonCamera>(
      *unit_id, [fd](struct uvc_xu_control_query *query) {
        return ioctl(fd, UVCIOC_CTRL_QUERY, query);
      });
}

std::optional<uint8_t> KayetonCamera::FindExtensionUnit(
    absl::Span<const uint8_t> descriptors) {
  // Each descriptor starts with its length and its type.  Walk through them,
  // keeping track of whether the current interface is the VideoControl one, and
  // look for an extension unit with our GUID.
  bool in_video_control = false;
  while (descriptors.size() >= 2) {
    const uint8_t length = descriptors[0];
    if (length < 2 || length > descriptors.size()) {
      return std::nullopt;
    }
    const uint8_t type = descriptors[1];
    if (type == kDescriptorTypeInterface && length >= 9) {
      in_video_control = descriptors[5] == kInterfaceClassVideo &&
                         descriptors[6] == kInterfaceSubclassVideoControl;
    } else if (in_video_control && type == kDescriptorTypeCsInterface &&
               length >= 20 && descriptors[2] == kVcExtensionUnit &&
               std::memcmp(&descriptors[4], kExtensionUnitGuid.data(),
                           kExtensionUnitGuid.size()) == 0) {
      return descriptors[3];
    }
    descriptors.remove_prefix(length);
  }
  return std::nullopt;
}

KayetonCamera::KayetonCamera(uint8_t unit_id, Transport transport)
    : unit_id_(unit_id), transport_(std::move(transport)) {}

KayetonCamera::Packet KayetonCamera::MakePacket(
    uint8_t command_class, uint8_t command,
    absl::Span<const uint32_t> arguments) {
  ABSL_CHECK_LE(arguments.size(), 4u);
  Packet packet{};
  packet[0] = command;
  packet[1] = command_class;
  packet[2] = 0x01;
  for (size_t i = 0; i < arguments.size(); ++i) {
    for (size_t b = 0; b < 4; ++b) {
      packet[4 + 4 * i + b] = static_cast<uint8_t>(arguments[i] >> (8 * b));
    }
  }
  return packet;
}

aos::Status KayetonCamera::Query(uint8_t query, Packet *packet) {
  return QueryData(kCommandSelector, query, absl::MakeSpan(*packet));
}

aos::Status KayetonCamera::QueryData(uint8_t selector, uint8_t query,
                                     absl::Span<uint8_t> data) {
  struct uvc_xu_control_query xu;
  memset(&xu, 0, sizeof(xu));
  xu.unit = unit_id_;
  xu.selector = selector;
  xu.query = query;
  xu.size = data.size();
  xu.data = data.data();
  if (transport_(&xu) != 0) {
    const int error = errno;
    return aos::ErrFormat(
               "UVC extension unit %d selector %d query 0x%02x "
               "(first byte 0x%02x) failed: %s",
               unit_id_, selector, query, data[0], strerror(error))
        .MakeError();
  }
  return aos::Ok();
}

aos::Status KayetonCamera::FlashCommand(uint8_t command, uint32_t address) {
  // Never touch the firmware, which is below the user data.
  ABSL_CHECK_GE(address, kUserDataBase);
  ABSL_CHECK_LT(address, kUserDataBase + kUserDataBlocks * kUserDataBlockSize);
  Packet packet =
      MakePacket(kFlashClass, command, std::array<uint32_t, 1>{address});
  packet[2] = 0;
  AOS_RETURN_IF_ERROR(Query(kUvcSetCur, &packet));
  return Query(kUvcGetCur, &packet);
}

aos::Result<std::vector<uint8_t>> KayetonCamera::ReadUserData(uint32_t block) {
  if (block >= kUserDataBlocks) {
    return aos::MakeError(
        absl::StrCat("Out of range: No user data block ", block));
  }
  std::vector<uint8_t> data(kUserDataBlockSize);
  const uint32_t base = kUserDataBase + block * kUserDataBlockSize;
  for (size_t offset = 0; offset < data.size(); offset += kFlashChunkSize) {
    AOS_RETURN_IF_ERROR(FlashCommand(kFlashRead, base + offset));
    AOS_RETURN_IF_ERROR(
        QueryData(kFlashDataSelector, kUvcGetCur,
                  absl::MakeSpan(data).subspan(offset, kFlashChunkSize)));
  }
  return data;
}

aos::Status KayetonCamera::WriteUserData(uint32_t block,
                                         absl::Span<const uint8_t> data) {
  if (block >= kUserDataBlocks) {
    return aos::MakeError(
        absl::StrCat("Out of range: No user data block ", block));
  }
  if (data.size() > kUserDataBlockSize) {
    return aos::MakeError(
        absl::StrCat("Invalid argument: ", data.size(),
                     " bytes doesn't fit in a user data block"));
  }
  const uint32_t base = kUserDataBase + block * kUserDataBlockSize;
  AOS_RETURN_IF_ERROR(FlashCommand(kFlashErase, base));
  std::array<uint8_t, kFlashChunkSize> chunk;
  for (size_t offset = 0; offset < data.size(); offset += kFlashChunkSize) {
    chunk.fill(0xff);
    const size_t n = std::min(kFlashChunkSize, data.size() - offset);
    std::copy_n(data.begin() + offset, n, chunk.begin());
    AOS_RETURN_IF_ERROR(FlashCommand(kFlashProgram, base + offset));
    AOS_RETURN_IF_ERROR(
        QueryData(kFlashDataSelector, kUvcSetCur, absl::MakeSpan(chunk)));
  }
  return aos::Ok();
}

aos::Status KayetonCamera::SetNoiseFilter(KayetonNoiseFilter filter) {
  uint32_t stages = 0;
  switch (filter) {
    case KayetonNoiseFilter::OFF:
      stages = 0;
      break;
    case KayetonNoiseFilter::MEDIUM:
      // Bit 1 alone measured halfway between off and full.
      stages = 2;
      break;
    case KayetonNoiseFilter::FULL:
      stages = 3;
      break;
  }
  return WriteMemory(kNoiseFilterAddress, kNoiseFilterBase | stages);
}

aos::Status KayetonCamera::DisableSharpening() {
  // The UVC sharpness control can't do this.  It sets each gain to its factory
  // value plus (sharpness - 128), clamped to [0, 255].  The control's minimum
  // is 14, which leaves the largest gain at 14.
  for (const uint32_t address : kSharpeningGainWords) {
    AOS_RETURN_IF_ERROR(WriteMemory(address, 0));
  }
  return aos::Ok();
}

aos::Status KayetonCamera::SetColorMatrix(const ColorMatrix &matrix) {
  std::array<uint32_t, 9> coefficients;
  for (size_t i = 0; i < matrix.size(); ++i) {
    const long value = std::lround(matrix[i] * 64.0);
    if (!std::isfinite(matrix[i]) || value < -256 || value > 255) {
      return aos::MakeError(absl::StrCat("Out of range: Colour matrix entry ",
                                         i, " (", matrix[i],
                                         ") isn't in [-4, 255 / 64]"));
    }
    coefficients[i] = static_cast<uint32_t>(value) & 0x1ff;
  }
  for (size_t i = 0; i < coefficients.size(); i += 2) {
    const uint32_t word =
        coefficients[i] |
        (i + 1 < coefficients.size() ? coefficients[i + 1] << 16 : 0);
    AOS_RETURN_IF_ERROR(WriteMemory(kColorMatrixAddress + 2 * i, word));
  }
  return WriteMemory(kColorMatrixEnableAddress, 1);
}

aos::Status KayetonCamera::WriteSensorRegister(uint16_t address,
                                               uint16_t value) {
  // Byte 2 must be 0, like in WriteMemory.  The firmware dispatches on the
  // first 32 bit word.
  Packet packet = MakePacket(kParameterClass, kWriteSensorRegisterCommand,
                             std::array<uint32_t, 2>{address, value});
  packet[2] = 0;
  return Query(kUvcSetCur, &packet);
}

std::pair<uint16_t, double> KayetonCamera::AnalogGainCode(double gain) {
  uint16_t best_code = 0;
  double best_gain = 1.0;
  double best_error = std::numeric_limits<double>::infinity();
  for (uint16_t coarse = 0; coarse < 4; ++coarse) {
    for (uint16_t fine = 0; fine < kFineAnalogGains.size(); ++fine) {
      const double step_gain = (1 << coarse) * kFineAnalogGains[fine];
      const double error = std::abs(std::log(step_gain / gain));
      if (error < best_error) {
        best_error = error;
        best_code = static_cast<uint16_t>(coarse << 4 | fine);
        best_gain = step_gain;
      }
    }
  }
  return {best_code, best_gain};
}

aos::Result<double> KayetonCamera::SetAnalogGain(double gain) {
  if (!(gain >= kMinAnalogGain && gain <= kMaxAnalogGain)) {
    return aos::MakeError(absl::StrCat("Out of range: Analog gain ", gain,
                                       " isn't in [", kMinAnalogGain, ", ",
                                       kMaxAnalogGain, "]"));
  }
  const auto [code, actual] = AnalogGainCode(gain);
  AOS_RETURN_IF_ERROR(WriteSensorRegister(kAnalogGainRegister, code));
  return actual;
}

namespace {
aos::Result<uint16_t> DigitalGainCode(std::string_view name, double gain) {
  if (!(gain >= 0.0 && gain <= KayetonCamera::kMaxDigitalGain)) {
    return aos::MakeError(absl::StrCat("Out of range: ", name, " digital gain ",
                                       gain, " isn't in [0, ",
                                       KayetonCamera::kMaxDigitalGain, "]"));
  }
  return static_cast<uint16_t>(std::lround(gain * 128.0));
}
}  // namespace

aos::Status KayetonCamera::SetDigitalGain(double gain) {
  aos::Result<uint16_t> code = DigitalGainCode("Global", gain);
  AOS_RETURN_IF_ERROR(code);
  return WriteSensorRegister(kGlobalDigitalGainRegister, *code);
}

aos::Status KayetonCamera::SetColorGains(const KayetonColorGainsT &gains) {
  aos::Result<uint16_t> red = DigitalGainCode("Red", gains.red);
  aos::Result<uint16_t> green = DigitalGainCode("Green", gains.green);
  aos::Result<uint16_t> blue = DigitalGainCode("Blue", gains.blue);
  for (const aos::Result<uint16_t> *code : {&red, &green, &blue}) {
    if (aos::HasError(*code)) {
      return aos::MakeError(code->error());
    }
  }
  for (const auto &[address, value] :
       {std::pair{kRedDigitalGainRegister, *red},
        std::pair{kGreen1DigitalGainRegister, *green},
        std::pair{kGreen2DigitalGainRegister, *green},
        std::pair{kBlueDigitalGainRegister, *blue}}) {
    AOS_RETURN_IF_ERROR(WriteSensorRegister(address, value));
  }
  return aos::Ok();
}

aos::Status KayetonCamera::SetJpegQuality(uint8_t quality) {
  if (quality < kMinJpegQuality || quality > kMaxJpegQuality) {
    return aos::MakeError(absl::StrCat("Out of range: JPEG quality ",
                                       static_cast<int>(quality), " isn't in [",
                                       static_cast<int>(kMinJpegQuality), ", ",
                                       static_cast<int>(kMaxJpegQuality), "]"));
  }
  // Set the quality, the default and the maximum to `quality`, and the minimum
  // to at most 60.  They are consecutive bytes, so one word sets them all.
  const uint32_t minimum = std::min<uint32_t>(quality, 60);
  return WriteMemory(kJpegQualityAddress, quality | (quality << 8) |
                                              (quality << 16) |
                                              (minimum << 24));
}

aos::Result<std::array<uint32_t, 4>> KayetonCamera::Get(
    uint8_t command, absl::Span<const uint32_t> arguments) {
  Packet packet = MakePacket(kParameterClass, command, arguments);
  const Packet request = packet;
  AOS_RETURN_IF_ERROR(Query(kUvcSetCur, &packet));
  AOS_RETURN_IF_ERROR(Query(kUvcGetCur, &packet));
  if (std::memcmp(packet.data(), request.data(), 3) != 0) {
    return aos::ErrFormat(
               "Data loss: Reply %02x %02x %02x doesn't match command %02x "
               "%02x %02x",
               packet[0], packet[1], packet[2], request[0], request[1],
               request[2])
        .MakeError();
  }
  std::array<uint32_t, 4> result;
  for (size_t i = 0; i < result.size(); ++i) {
    result[i] = 0;
    for (size_t b = 0; b < 4; ++b) {
      result[i] |= static_cast<uint32_t>(packet[4 + 4 * i + b]) << (8 * b);
    }
  }
  return result;
}

aos::Status KayetonCamera::Set(uint8_t command,
                               absl::Span<const uint32_t> arguments) {
  if ((command & 1) == 0) {
    return aos::ErrFormat("Invalid argument: 0x%02x is a getter, not a setter",
                          command)
        .MakeError();
  }
  Packet packet = MakePacket(kParameterClass, command, arguments);
  return Query(kUvcSetCur, &packet);
}

aos::Result<uint32_t> KayetonCamera::GetOne(Command command) {
  aos::Result<std::array<uint32_t, 4>> result =
      Get(static_cast<uint8_t>(command));
  AOS_RETURN_IF_ERROR(result);
  return (*result)[0];
}

aos::Status KayetonCamera::SetOne(Command command, uint32_t value) {
  const uint32_t arguments[] = {value};
  return Set(SetterFor(command), arguments);
}

aos::Result<std::string> KayetonCamera::IspVersion() {
  // Class 0 command 0 returns the version as a NUL terminated string.
  Packet packet = MakePacket(0x00, 0x00, {});
  packet[2] = 0;
  AOS_RETURN_IF_ERROR(Query(kUvcSetCur, &packet));
  AOS_RETURN_IF_ERROR(Query(kUvcGetCur, &packet));
  const char *begin = reinterpret_cast<const char *>(&packet[4]);
  return std::string(begin, strnlen(begin, packet.size() - 4));
}

aos::Result<uint32_t> KayetonCamera::SensorShutterUs() {
  return GetOne(Command::kSensorShutter);
}

aos::Status KayetonCamera::SetSensorShutterUs(uint32_t microseconds) {
  return SetOne(Command::kSensorShutter, microseconds);
}

aos::Result<KayetonCamera::GainRange> KayetonCamera::SensorGain() {
  aos::Result<std::array<uint32_t, 4>> result =
      Get(static_cast<uint8_t>(Command::kSensorGain));
  AOS_RETURN_IF_ERROR(result);
  return GainRange{.current = (*result)[0],
                   .min = (*result)[1],
                   .max = (*result)[2],
                   .step = (*result)[3]};
}

aos::Status KayetonCamera::SetSensorGain(uint32_t gain) {
  return SetOne(Command::kSensorGain, gain);
}

aos::Result<KayetonCamera::VideoType> KayetonCamera::GetVideoType() {
  aos::Result<uint32_t> result = GetOne(Command::kVideoType);
  AOS_RETURN_IF_ERROR(result);
  return static_cast<VideoType>(*result);
}

aos::Status KayetonCamera::SetVideoType(VideoType type) {
  return SetOne(Command::kVideoType, static_cast<uint32_t>(type));
}

aos::Result<uint32_t> KayetonCamera::SensorBlackLevel() {
  return GetOne(Command::kSensorBlackLevel);
}

aos::Status KayetonCamera::SetSensorBlackLevel(uint32_t level) {
  return SetOne(Command::kSensorBlackLevel, level);
}

aos::Result<bool> KayetonCamera::LensCorrection() {
  aos::Result<uint32_t> result = GetOne(Command::kLensCorrection);
  AOS_RETURN_IF_ERROR(result);
  return *result != 0;
}

aos::Status KayetonCamera::SetLensCorrection(bool enable) {
  return SetOne(Command::kLensCorrection, enable ? 1 : 0);
}

aos::Result<KayetonCamera::MirrorFlip> KayetonCamera::SensorMirrorFlip() {
  aos::Result<uint32_t> result = GetOne(Command::kSensorMirrorFlip);
  AOS_RETURN_IF_ERROR(result);
  return static_cast<MirrorFlip>(*result);
}

aos::Status KayetonCamera::SetSensorMirrorFlip(MirrorFlip mirror_flip) {
  return SetOne(Command::kSensorMirrorFlip, static_cast<uint32_t>(mirror_flip));
}

aos::Result<KayetonCamera::TriggerMode> KayetonCamera::GetTriggerMode() {
  aos::Result<uint32_t> result = GetOne(Command::kTriggerMode);
  AOS_RETURN_IF_ERROR(result);
  return static_cast<TriggerMode>(*result);
}

aos::Status KayetonCamera::SetTriggerMode(TriggerMode mode) {
  return SetOne(Command::kTriggerMode, static_cast<uint32_t>(mode));
}

aos::Result<uint32_t> KayetonCamera::SoftTriggerFrequency() {
  return GetOne(Command::kSoftTriggerFrequency);
}

aos::Status KayetonCamera::SetSoftTriggerFrequency(uint32_t hz) {
  return SetOne(Command::kSoftTriggerFrequency, hz);
}

aos::Status KayetonCamera::TriggerCommand() {
  return Set(SetterFor(Command::kTriggerCommand), {});
}

aos::Result<KayetonWhiteBalanceT> KayetonCamera::GetWhiteBalanceGain() {
  aos::Result<std::array<uint32_t, 4>> result =
      Get(static_cast<uint8_t>(Command::kWhiteBalanceGain));
  AOS_RETURN_IF_ERROR(result);
  KayetonWhiteBalanceT gain;
  gain.red = (*result)[0];
  gain.green = (*result)[1];
  gain.blue = (*result)[2];
  return gain;
}

aos::Status KayetonCamera::SetWhiteBalanceGain(
    const KayetonWhiteBalanceT &gain) {
  const uint32_t arguments[] = {gain.red, gain.green, gain.blue};
  return Set(SetterFor(Command::kWhiteBalanceGain), arguments);
}

aos::Status KayetonCamera::WriteMemory(uint32_t address, uint32_t value) {
  // Byte 2 must be 0 here, unlike in the parameter commands.
  Packet packet = MakePacket(kMemoryClass, kWriteMemoryCommand,
                             std::array<uint32_t, 2>{address, value});
  packet[2] = 0;
  return Query(kUvcSetCur, &packet);
}

aos::Status KayetonCamera::SetDoubleGain(bool enable) {
  // The register can't be read back, so write its factory value with bit 0
  // changed.  Bit 0 is the only one the firmware ever changes.
  return WriteMemory(kDoubleGainRegister,
                     enable ? kDoubleGainFactory : kDoubleGainFactory & ~1u);
}

aos::Status KayetonCamera::LoadTable(uint32_t block_base, uint8_t type,
                                     absl::Span<const uint32_t> entries) {
  // Open the table port, set the index to start at, write each entry, and close
  // the port.  The index advances by itself.
  AOS_RETURN_IF_ERROR(WriteMemory(block_base + kTablePortControl,
                                  (static_cast<uint32_t>(type) << 8) | 3));
  AOS_RETURN_IF_ERROR(WriteMemory(block_base + kTablePortIndex, 0));
  for (const uint32_t entry : entries) {
    AOS_RETURN_IF_ERROR(WriteMemory(block_base + kTablePortData, entry));
  }
  return WriteMemory(block_base + kTablePortControl, 0);
}

aos::Status KayetonCamera::SetGammaTable(const GammaTable &table) {
  std::array<uint32_t, kGammaTableSize> entries;
  std::copy(table.begin(), table.end(), entries.begin());
  return LoadTable(kCdsp0Base, kGammaTableType, entries);
}

KayetonCamera::GammaTable KayetonCamera::LinearGammaTable(double gain,
                                                          ToneInput input) {
  return ToneTable(gain, [](double linear) { return linear; }, input);
}

double KayetonCamera::SrgbEncode(double linear) {
  return linear <= 0.0031308 ? 12.92 * linear
                             : 1.055 * std::pow(linear, 1.0 / 2.4) - 0.055;
}

double KayetonCamera::SrgbDecode(double encoded) {
  return encoded <= 0.04045 ? encoded / 12.92
                            : std::pow((encoded + 0.055) / 1.055, 2.4);
}

KayetonCamera::GammaTable KayetonCamera::SrgbGammaTable(double gain,
                                                        ToneInput input) {
  return ToneTable(
      gain,
      [](double linear) {
        return 255.0 * SrgbEncode(std::clamp(linear / 255.0, 0.0, 1.0));
      },
      input);
}

KayetonCamera::GammaTable KayetonCamera::ToneTable(double gain,
                                                   double (*encode)(double),
                                                   ToneInput input) {
  // This inverts the ISP's fixed stages, so that only `encode` is left.  A raw
  // value above black goes through three stages:
  //
  //   c      = curve(raw)
  //   t      = table[c / 4]
  //   output = kPostGain * (t - kPostBlack) / 4
  //
  // We want output = encode(gain * raw).  So for each entry of the table, find
  // the raw value which gives its c, and then solve the last equation for t:
  //
  //   raw    = curve^-1(c)
  //   t      = 4 * encode(gain * raw) / kPostGain + kPostBlack
  //
  // The curve is only known from measurements, on firmware 13.07.00 with the
  // UVC image controls at their defaults.  They are pairs of the raw value
  // above black, and the gamma table input c which it gives.  The code
  // interpolates between them linearly.
  //
  // This is the curve in mono.  It's from captures of the same scene in raw and
  // mono mode, with a straight line gamma table.  Nothing in the scene was
  // between raw 530 and 810.
  static constexpr std::array<std::pair<double, double>, 31> kMonoCurve = {{
      {10, 43},   {30, 128},  {50, 216},  {70, 276},  {90, 318},  {110, 358},
      {130, 391}, {150, 416}, {170, 442}, {190, 466}, {210, 491}, {230, 506},
      {250, 529}, {270, 557}, {290, 571}, {310, 611}, {330, 638}, {350, 650},
      {370, 661}, {390, 692}, {410, 706}, {430, 732}, {450, 739}, {470, 765},
      {490, 765}, {510, 775}, {530, 780}, {810, 942}, {830, 946}, {850, 947},
      {870, 950},
  }};
  // The curve in color, with the 2x gain off.  It agrees with mono's within
  // about 5%, except in the shadows, where it's about 13% lower.
  //
  // It's from an AprilTag's white ring, at a range of shutters and analog
  // gains.  It uses the green channel, because the factory color matrix leaves
  // green at about 1.0.
  //
  // The raw values are from raw mode.  The gamma table inputs are from an
  // identity table, and from a 4x table below raw 63.  Each point is averaged
  // with its neighbors.
  static constexpr std::array<std::pair<double, double>, 27> kColorCurve = {{
      {10, 39},   {14, 52},   {17, 66},    {21, 89},   {35, 127},  {42, 161},
      {49, 188},  {63, 230},  {84, 284},   {105, 334}, {139, 386}, {181, 434},
      {223, 481}, {279, 539}, {335, 598},  {390, 654}, {446, 704}, {502, 747},
      {558, 784}, {613, 814}, {669, 839},  {725, 862}, {781, 884}, {836, 904},
      {892, 919}, {948, 930}, {1004, 940},
  }};
  const absl::Span<const std::pair<double, double>> curve =
      input == ToneInput::kMono
          ? absl::Span<const std::pair<double, double>>(kMonoCurve)
          : absl::Span<const std::pair<double, double>>(kColorCurve);
  // The 2x gain doubles the raw value before the curve.  So the raw value from
  // inverting the curve has to be divided by it.
  const double input_gain = input == ToneInput::kColorDoubleGain ? 2.0 : 1.0;
  // The ISP's fixed scale and offset after the gamma table.
  constexpr double kPostGain = 1.11;
  constexpr double kPostBlack = 34;

  // Inverts the curve.  Returns the raw value which gives the gamma table input
  // `c`.
  const auto raw_for_input = [&](double c) {
    if (c <= curve.front().second) {
      return curve.front().first * c / curve.front().second;
    }
    for (size_t i = 1; i < curve.size(); ++i) {
      const auto [x0, y0] = curve[i - 1];
      const auto [x1, y1] = curve[i];
      if (c <= y1) {
        return y1 == y0 ? x1 : x0 + (c - y0) * (x1 - x0) / (y1 - y0);
      }
    }
    // Extrapolate past the end with the slope over the last few points.
    const auto [xa, ya] = curve[curve.size() - 5];
    const auto [xb, yb] = curve.back();
    return xb + (c - yb) * (xb - xa) / (yb - ya);
  };

  GammaTable table;
  uint16_t previous = 0;
  for (size_t i = 0; i < table.size(); ++i) {
    const double output8 = encode(gain * raw_for_input(4.0 * i) / input_gain);
    const double output = 4.0 * output8 / kPostGain + kPostBlack;
    const uint16_t value =
        static_cast<uint16_t>(std::clamp(std::lround(output), 0l, 1023l));
    // Keep the table monotonic.
    previous = std::max(previous, value);
    table[i] = previous;
  }
  return table;
}

aos::Status KayetonCamera::SingleAutoExposure() {
  return Set(SetterFor(Command::kSingleAutoExposure), {});
}

aos::Status KayetonCamera::SingleAutoWhiteBalance() {
  return Set(SetterFor(Command::kSingleAutoWhiteBalance), {});
}

}  // namespace frc::vision
