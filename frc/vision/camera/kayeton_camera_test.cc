#include "frc/vision/camera/kayeton_camera.h"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "absl/strings/str_cat.h"
#include "gmock/gmock.h"
#include "gtest/gtest.h"

#include "aos/realtime.h"
#include "aos/testing/path.h"
#include "aos/util/file.h"
#include "aos/util/status.h"

namespace frc::vision::testing {
namespace {

using ::testing::ElementsAre;
using ::testing::HasSubstr;

// Returns the error message of `result`, or "" if it isn't an error.
template <typename T>
std::string ErrorMessage(const aos::Result<T> &result) {
  return aos::HasError(result) ? std::string(result.error().message()) : "";
}

std::vector<uint8_t> ReadDescriptors(std::string_view name) {
  const std::string data =
      aos::util::ReadFileToStringOrDie(aos::testing::ArtifactPath(
          absl::StrCat("frc/vision/camera/testdata/", name)));
  return std::vector<uint8_t>(data.begin(), data.end());
}

TEST(KayetonCameraTest, FindsExtensionUnitOnAr0234) {
  EXPECT_EQ(KayetonCamera::FindExtensionUnit(
                ReadDescriptors("kayeton_ar0234_descriptors.bin")),
            3);
}

// The ThriftyCam also has a Sunplus bridge, but a different extension unit.
TEST(KayetonCameraTest, IgnoresOtherSunplusCamera) {
  EXPECT_EQ(KayetonCamera::FindExtensionUnit(
                ReadDescriptors("spca2630_descriptors.bin")),
            std::nullopt);
}

TEST(KayetonCameraTest, RejectsTruncatedDescriptors) {
  std::vector<uint8_t> descriptors =
      ReadDescriptors("kayeton_ar0234_descriptors.bin");
  // Cut the extension unit descriptor in half.  It starts at 0x56.
  descriptors.resize(0x60);
  EXPECT_EQ(KayetonCamera::FindExtensionUnit(descriptors), std::nullopt);
  EXPECT_EQ(KayetonCamera::FindExtensionUnit({}), std::nullopt);
}

// Behaves like the camera.  SET_CUR stores a command, and GET_CUR returns the
// reply.
class FakeCamera {
 public:
  KayetonCamera::Transport transport() {
    return [this](struct uvc_xu_control_query *query) { return Handle(query); };
  }

  // The SET_CUR packets on selector 1.
  std::vector<std::vector<uint8_t>> sets;
  std::array<uint8_t, 20> reply{};
  // Every query on selector 5, which is for the 512 bytes of flash data, as
  // (query, data).
  std::vector<std::pair<uint8_t, std::vector<uint8_t>>> data_queries;
  // What GET_CUR on selector 5 returns.
  std::vector<uint8_t> data_reply = std::vector<uint8_t>(512, 0xff);
  bool fail = false;

 private:
  int Handle(struct uvc_xu_control_query *query) {
    EXPECT_EQ(query->unit, 3);
    if (fail) {
      errno = EPIPE;
      return -1;
    }
    if (query->selector == 5) {
      EXPECT_EQ(query->size, 512);
      if (query->query == 0x81) {
        std::memcpy(query->data, data_reply.data(), query->size);
      }
      data_queries.emplace_back(
          query->query,
          std::vector<uint8_t>(query->data, query->data + query->size));
      return 0;
    }
    EXPECT_EQ(query->selector, 1);
    EXPECT_EQ(query->size, 20);
    if (query->query == 0x01) {
      sets.emplace_back(query->data, query->data + query->size);
      return 0;
    }
    EXPECT_EQ(query->query, 0x81);
    std::memcpy(query->data, reply.data(), reply.size());
    return 0;
  }
};

TEST(KayetonCameraTest, SetShutter) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  ASSERT_TRUE(aos::HasValue(camera.SetSensorShutterUs(1500)));
  ASSERT_EQ(fake.sets.size(), 1u);
  EXPECT_THAT(fake.sets[0], ElementsAre(0x19, 0x02, 0x01, 0x00, 0xdc, 0x05, 0,
                                        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0));
}

TEST(KayetonCameraTest, SetWhiteBalance) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  ASSERT_TRUE(aos::HasValue(
      camera.SetWhiteBalanceGain({.red = 256, .green = 256, .blue = 256})));
  ASSERT_EQ(fake.sets.size(), 1u);
  EXPECT_THAT(fake.sets[0],
              ElementsAre(0x29, 0x02, 0x01, 0x00, 0x00, 0x01, 0, 0, 0x00, 0x01,
                          0, 0, 0x00, 0x01, 0, 0, 0, 0, 0, 0));
}

TEST(KayetonCameraTest, GetGain) {
  FakeCamera fake;
  // This was captured from the AR0234 module.  The last bytes are left over
  // from earlier replies, and are ignored.
  fake.reply = {0x1a, 0x02, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00,
                0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00};
  KayetonCamera camera(3, fake.transport());
  const aos::Result<KayetonCamera::GainRange> gain = camera.SensorGain();
  ASSERT_TRUE(aos::HasValue(gain)) << gain.error();
  EXPECT_EQ(gain->current, 1u);
  EXPECT_EQ(gain->min, 1u);
  EXPECT_EQ(gain->max, 15u);
  EXPECT_EQ(gain->step, 1u);
  ASSERT_EQ(fake.sets.size(), 1u);
  EXPECT_THAT(fake.sets[0], ElementsAre(0x1a, 0x02, 0x01, 0, 0, 0, 0, 0, 0, 0,
                                        0, 0, 0, 0, 0, 0, 0, 0, 0, 0));
}

TEST(KayetonCameraTest, GetRejectsMismatchedReply) {
  FakeCamera fake;
  fake.reply = {0x12, 0x02, 0x01, 0x00};
  KayetonCamera camera(3, fake.transport());
  EXPECT_THAT(ErrorMessage(camera.SensorShutterUs()), HasSubstr("Data loss"));
}

TEST(KayetonCameraTest, IspVersion) {
  FakeCamera fake;
  fake.reply = {0x00, 0x00, 0x00, 0x00, '1', '3', '.', '0', '7', '.',
                '0',  '0',  0,    0,    0,   0,   0,   0,   0,   0};
  KayetonCamera camera(3, fake.transport());
  const aos::Result<std::string> version = camera.IspVersion();
  ASSERT_TRUE(aos::HasValue(version)) << version.error();
  EXPECT_EQ(*version, "13.07.00");
}

TEST(KayetonCameraTest, ReportsErrno) {
  FakeCamera fake;
  fake.fail = true;
  KayetonCamera camera(3, fake.transport());
  EXPECT_THAT(ErrorMessage(camera.SetSensorGain(4)),
              HasSubstr(strerror(EPIPE)));
  EXPECT_THAT(ErrorMessage(camera.SensorGain()), HasSubstr(strerror(EPIPE)));
}

TEST(KayetonCameraTest, WriteMemory) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  ASSERT_TRUE(aos::HasValue(camera.WriteMemory(0x900200f0, 0x0703)));
  ASSERT_EQ(fake.sets.size(), 1u);
  EXPECT_THAT(fake.sets[0],
              ElementsAre(0x01, 0x01, 0x00, 0x00, 0xf0, 0x00, 0x02, 0x90, 0x03,
                          0x07, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0));
}

// The 2x gain is bit 0 of 0x90020130.  The rest is the register's factory
// value.
TEST(KayetonCameraTest, SetDoubleGain) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  ASSERT_TRUE(aos::HasValue(camera.SetDoubleGain(false)));
  ASSERT_TRUE(aos::HasValue(camera.SetDoubleGain(true)));
  ASSERT_EQ(fake.sets.size(), 2u);
  EXPECT_THAT(fake.sets[0],
              ElementsAre(0x01, 0x01, 0x00, 0x00, 0x30, 0x01, 0x02, 0x90, 0x02,
                          0x00, 0x44, 0x11, 0, 0, 0, 0, 0, 0, 0, 0));
  EXPECT_THAT(fake.sets[1],
              ElementsAre(0x01, 0x01, 0x00, 0x00, 0x30, 0x01, 0x02, 0x90, 0x03,
                          0x00, 0x44, 0x11, 0, 0, 0, 0, 0, 0, 0, 0));
}

TEST(KayetonCameraTest, LoadTable) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  const uint32_t entries[] = {34, 1023};
  ASSERT_TRUE(aos::HasValue(camera.LoadTable(0x90020000, 7, entries)));
  // Open the port for table type 7, start at index 0, write the entries, and
  // close the port.
  const std::vector<std::pair<uint32_t, uint32_t>> expected = {
      {0x900200f0, 0x0703},
      {0x900200f4, 0},
      {0x900200f8, 34},
      {0x900200f8, 1023},
      {0x900200f0, 0}};
  ASSERT_EQ(fake.sets.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    const std::vector<uint8_t> &packet = fake.sets[i];
    EXPECT_EQ(packet[0], 0x01);
    EXPECT_EQ(packet[1], 0x01);
    uint32_t address, value;
    std::memcpy(&address, &packet[4], 4);
    std::memcpy(&value, &packet[8], 4);
    EXPECT_EQ(address, expected[i].first) << i;
    EXPECT_EQ(value, expected[i].second) << i;
  }
}

TEST(KayetonCameraTest, SetGammaTableLoadsAllEntries) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  ASSERT_TRUE(aos::HasValue(
      camera.SetGammaTable(KayetonCamera::LinearGammaTable(0.5))));
  EXPECT_EQ(fake.sets.size(), KayetonCamera::kGammaTableSize + 3);
}

// Spot checks the table for a gain of 0.85.  That table measured as linear on
// the camera, with edge midpoints at 0.49 to 0.52.
TEST(KayetonCameraTest, LinearGammaTable) {
  const KayetonCamera::GammaTable table = KayetonCamera::LinearGammaTable(0.85);
  // Black maps to the level which the ISP subtracts after the table.
  EXPECT_EQ(table[0], 34);
  EXPECT_NEAR(table[32], 126, 3);
  EXPECT_NEAR(table[64], 228, 3);
  EXPECT_NEAR(table[96], 419, 3);
  EXPECT_NEAR(table[128], 754, 3);
  EXPECT_EQ(table[160], 1023);
  EXPECT_EQ(table[255], 1023);
  EXPECT_TRUE(std::is_sorted(table.begin(), table.end()));

  // Lower gains clip later.
  const KayetonCamera::GammaTable dim = KayetonCamera::LinearGammaTable(0.3);
  EXPECT_LT(dim[224], 1023);
  EXPECT_TRUE(std::is_sorted(dim.begin(), dim.end()));
}

TEST(KayetonCameraTest, Srgb) {
  for (double x : {0.0, 0.001, 0.0031308, 0.01, 0.18, 0.5, 1.0}) {
    EXPECT_NEAR(KayetonCamera::SrgbDecode(KayetonCamera::SrgbEncode(x)), x,
                1e-9);
  }
  EXPECT_NEAR(KayetonCamera::SrgbEncode(0.18), 0.4614, 1e-4);
  EXPECT_DOUBLE_EQ(KayetonCamera::SrgbEncode(1.0), 1.0);
}

// The sRGB table's output should be the sRGB encoding of the linear table's.
TEST(KayetonCameraTest, SrgbGammaTable) {
  const KayetonCamera::GammaTable linear = KayetonCamera::LinearGammaTable(0.5);
  const KayetonCamera::GammaTable srgb = KayetonCamera::SrgbGammaTable(0.5);
  // Apply the ISP's scale and offset after the table, to get the 8 bit output.
  const auto output8 = [](uint16_t c) { return 1.11 * (c - 34) / 4.0; };
  EXPECT_EQ(srgb[0], 34);
  EXPECT_TRUE(std::is_sorted(srgb.begin(), srgb.end()));
  for (size_t i : {16u, 48u, 96u, 128u}) {
    const double expected = 255.0 * KayetonCamera::SrgbEncode(std::clamp(
                                        output8(linear[i]) / 255.0, 0.0, 1.0));
    // The linear table is rounded too, and sRGB amplifies that in the shadows.
    EXPECT_NEAR(output8(srgb[i]), expected, 2.0) << i;
    // sRGB is brighter than linear everywhere between black and white.
    EXPECT_GT(srgb[i], linear[i]) << i;
  }
}

uint32_t PacketAddress(const std::vector<uint8_t> &packet) {
  uint32_t address;
  std::memcpy(&address, &packet[4], 4);
  return address;
}

// Matches a trace of the vendor library's GetUserData(255).
TEST(KayetonCameraTest, ReadUserData) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  const aos::Result<std::vector<uint8_t>> data = camera.ReadUserData(255);
  ASSERT_TRUE(aos::HasValue(data)) << data.error();
  EXPECT_EQ(data->size(), 4096u);
  ASSERT_EQ(fake.sets.size(), 8u);
  for (size_t i = 0; i < 8; ++i) {
    EXPECT_EQ(fake.sets[i][0], 0x00);
    EXPECT_EQ(fake.sets[i][1], 0x03);
    EXPECT_EQ(fake.sets[i][2], 0x00);
    EXPECT_EQ(PacketAddress(fake.sets[i]), 0x1ff000u + 512 * i);
  }
  ASSERT_EQ(fake.data_queries.size(), 8u);
  for (const auto &[query, bytes] : fake.data_queries) {
    EXPECT_EQ(query, 0x81);
  }
}

// Matches a trace of the vendor library's SetUserData(255).  It erases the
// block, and then programs it 512 bytes at a time.
TEST(KayetonCameraTest, WriteUserData) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  std::vector<uint8_t> data(600);
  for (size_t i = 0; i < data.size(); ++i) {
    data[i] = i & 0xff;
  }
  ASSERT_TRUE(aos::HasValue(camera.WriteUserData(255, data)));
  ASSERT_EQ(fake.sets.size(), 3u);
  EXPECT_EQ(fake.sets[0][0], 0x03);
  EXPECT_EQ(PacketAddress(fake.sets[0]), 0x1ff000u);
  EXPECT_EQ(fake.sets[1][0], 0x01);
  EXPECT_EQ(PacketAddress(fake.sets[1]), 0x1ff000u);
  EXPECT_EQ(fake.sets[2][0], 0x01);
  EXPECT_EQ(PacketAddress(fake.sets[2]), 0x1ff200u);
  ASSERT_EQ(fake.data_queries.size(), 2u);
  EXPECT_EQ(fake.data_queries[0].first, 0x01);
  EXPECT_EQ(fake.data_queries[0].second[511], 511 & 0xff);
  // The second chunk is padded with 0xff, like erased flash.
  EXPECT_EQ(fake.data_queries[1].second[87], 599 & 0xff);
  EXPECT_EQ(fake.data_queries[1].second[88], 0xff);
}

TEST(KayetonCameraTest, UserDataBounds) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  EXPECT_THAT(ErrorMessage(camera.ReadUserData(256)),
              HasSubstr("Out of range"));
  EXPECT_THAT(ErrorMessage(camera.WriteUserData(256, {})),
              HasSubstr("Out of range"));
  EXPECT_THAT(ErrorMessage(camera.WriteUserData(0, std::vector<uint8_t>(4097))),
              HasSubstr("Invalid argument"));
  EXPECT_TRUE(fake.sets.empty());
}

TEST(KayetonCameraTest, SetJpegQuality) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  ASSERT_TRUE(aos::HasValue(camera.SetJpegQuality(95)));
  ASSERT_EQ(fake.sets.size(), 1u);
  // The quality, default, maximum and minimum are written to JpegQuality.
  EXPECT_THAT(fake.sets[0],
              ElementsAre(0x01, 0x01, 0, 0, 0x90, 0x0d, 0x20, 0x00, 95, 95, 95,
                          60, 0, 0, 0, 0, 0, 0, 0, 0));
  EXPECT_THAT(ErrorMessage(camera.SetJpegQuality(96)),
              HasSubstr("Out of range"));
  EXPECT_THAT(ErrorMessage(camera.SetJpegQuality(49)),
              HasSubstr("Out of range"));
}

TEST(KayetonCameraTest, SetNoiseFilter) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  ASSERT_TRUE(aos::HasValue(camera.SetNoiseFilter(KayetonNoiseFilter::OFF)));
  ASSERT_TRUE(aos::HasValue(camera.SetNoiseFilter(KayetonNoiseFilter::MEDIUM)));
  ASSERT_TRUE(aos::HasValue(camera.SetNoiseFilter(KayetonNoiseFilter::FULL)));
  ASSERT_EQ(fake.sets.size(), 3u);
  for (const auto &[i, value] :
       std::vector<std::pair<int, uint8_t>>{{0, 0x20}, {1, 0x22}, {2, 0x23}}) {
    EXPECT_THAT(fake.sets[i],
                ElementsAre(0x01, 0x01, 0, 0, 0x68, 0x09, 0x02, 0x90, value, 0,
                            0, 0, 0, 0, 0, 0, 0, 0, 0, 0));
  }
}

// Returns the address and value of each memory write in `sets`.
std::vector<std::pair<uint32_t, uint32_t>> MemoryWrites(
    const std::vector<std::vector<uint8_t>> &sets) {
  std::vector<std::pair<uint32_t, uint32_t>> writes;
  for (const std::vector<uint8_t> &packet : sets) {
    EXPECT_EQ(packet[0], 0x01);
    EXPECT_EQ(packet[1], 0x01);
    uint32_t address, value;
    std::memcpy(&address, &packet[4], 4);
    std::memcpy(&value, &packet[8], 4);
    writes.emplace_back(address, value);
  }
  return writes;
}

TEST(KayetonCameraTest, DisableSharpening) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  ASSERT_TRUE(aos::HasValue(camera.DisableSharpening()));
  EXPECT_THAT(MemoryWrites(fake.sets),
              ElementsAre(std::pair<uint32_t, uint32_t>{0x90020918, 0},
                          std::pair<uint32_t, uint32_t>{0x9002091c, 0},
                          std::pair<uint32_t, uint32_t>{0x90020944, 0},
                          std::pair<uint32_t, uint32_t>{0x90020948, 0}));
}

TEST(KayetonCameraTest, FactoryColorMatrixMatchesFirmware) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  ASSERT_TRUE(
      aos::HasValue(camera.SetColorMatrix(KayetonCamera::kFactoryColorMatrix)));
  // These are the words in the firmware's stream start register list, and then
  // the enable.
  EXPECT_THAT(MemoryWrites(fake.sets),
              ElementsAre(std::pair<uint32_t, uint32_t>{0x90020324, 0x01d9006d},
                          std::pair<uint32_t, uint32_t>{0x90020328, 0x01f001fa},
                          std::pair<uint32_t, uint32_t>{0x9002032c, 0x01f4005c},
                          std::pair<uint32_t, uint32_t>{0x90020330, 0x01da01ff},
                          std::pair<uint32_t, uint32_t>{0x90020334, 0x00000067},
                          std::pair<uint32_t, uint32_t>{0x90020320, 1}));
}

TEST(KayetonCameraTest, SetColorMatrixRange) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  KayetonCamera::ColorMatrix matrix = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  matrix[4] = -4.0;
  matrix[8] = 255 / 64.0;
  ASSERT_TRUE(aos::HasValue(camera.SetColorMatrix(matrix)));
  EXPECT_EQ(MemoryWrites(fake.sets)[2].second, 0x0100u);  // c11 = -4.0
  EXPECT_EQ(MemoryWrites(fake.sets)[4].second, 0x00ffu);  // c22 = 3.98
  fake.sets.clear();
  matrix[0] = 4.0;
  EXPECT_THAT(ErrorMessage(camera.SetColorMatrix(matrix)),
              HasSubstr("Out of range"));
  matrix[0] = -4.02;
  EXPECT_THAT(ErrorMessage(camera.SetColorMatrix(matrix)),
              HasSubstr("Out of range"));
  EXPECT_TRUE(fake.sets.empty());
}

TEST(KayetonCameraTest, WriteSensorRegister) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  ASSERT_TRUE(aos::HasValue(camera.WriteSensorRegister(0x3070, 0x0002)));
  ASSERT_EQ(fake.sets.size(), 1u);
  // This is class 2 command 1 with byte 2 cleared, then the address and value.
  EXPECT_THAT(fake.sets[0], ElementsAre(0x01, 0x02, 0, 0, 0x70, 0x30, 0, 0,
                                        0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0));
}

TEST(KayetonCameraTest, AnalogGainCode) {
  EXPECT_EQ(KayetonCamera::AnalogGainCode(1.0).first, 0x00);
  EXPECT_EQ(KayetonCamera::AnalogGainCode(2.0).first, 0x10);
  EXPECT_EQ(KayetonCamera::AnalogGainCode(4.0).first, 0x20);
  EXPECT_EQ(KayetonCamera::AnalogGainCode(8.0).first, 0x30);
  // 1.3 is closest to fine step 8 (1.296).
  const auto [code, gain] = KayetonCamera::AnalogGainCode(1.3);
  EXPECT_EQ(code, 0x08);
  EXPECT_DOUBLE_EQ(gain, 1.296);
  EXPECT_EQ(KayetonCamera::AnalogGainCode(KayetonCamera::kMaxAnalogGain).first,
            0x3f);
  // The closest step can be in the octave below.  1.88 is nearer to 1.822
  // (0x0f) than to 2.0 (0x10).
  EXPECT_EQ(KayetonCamera::AnalogGainCode(1.88).first, 0x0f);
}

TEST(KayetonCameraTest, SetAnalogGain) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  const aos::Result<double> actual = camera.SetAnalogGain(2.6);
  ASSERT_TRUE(aos::HasValue(actual));
  // 2 * 1.296 (fine step 8) is closer than 2 * 1.275 (step 7).
  EXPECT_DOUBLE_EQ(*actual, 2.592);
  ASSERT_EQ(fake.sets.size(), 1u);
  EXPECT_EQ(fake.sets[0][4], 0x60);
  EXPECT_EQ(fake.sets[0][5], 0x30);
  EXPECT_EQ(fake.sets[0][8], 0x18);
  EXPECT_THAT(ErrorMessage(camera.SetAnalogGain(0.9)),
              HasSubstr("Out of range"));
  EXPECT_THAT(ErrorMessage(camera.SetAnalogGain(15)),
              HasSubstr("Out of range"));
  EXPECT_EQ(fake.sets.size(), 1u);
}

TEST(KayetonCameraTest, SetDigitalGains) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  ASSERT_TRUE(aos::HasValue(camera.SetDigitalGain(1.5)));
  ASSERT_TRUE(aos::HasValue(
      camera.SetColorGains({.red = 1.0, .green = 0.5, .blue = 2.0})));
  std::vector<std::pair<uint16_t, uint16_t>> writes;
  for (const std::vector<uint8_t> &packet : fake.sets) {
    writes.emplace_back(packet[4] | packet[5] << 8, packet[8] | packet[9] << 8);
  }
  EXPECT_THAT(writes,
              ElementsAre(std::pair<uint16_t, uint16_t>{0x305e, 0xc0},
                          std::pair<uint16_t, uint16_t>{0x305a, 0x80},
                          std::pair<uint16_t, uint16_t>{0x3056, 0x40},
                          std::pair<uint16_t, uint16_t>{0x305c, 0x40},
                          std::pair<uint16_t, uint16_t>{0x3058, 0x100}));
  fake.sets.clear();
  EXPECT_THAT(ErrorMessage(camera.SetDigitalGain(16)),
              HasSubstr("Out of range"));
  EXPECT_THAT(ErrorMessage(camera.SetColorGains({.red = -1})),
              HasSubstr("Out of range"));
  EXPECT_TRUE(fake.sets.empty());
}

TEST(KayetonCameraTest, SetRejectsGetter) {
  FakeCamera fake;
  KayetonCamera camera(3, fake.transport());
  EXPECT_THAT(ErrorMessage(camera.Set(0x18, {})),
              HasSubstr("Invalid argument"));
  EXPECT_TRUE(fake.sets.empty());
}

// camera_reader writes these settings on its realtime thread, so they must not
// allocate.  Any malloc under ScopedRealtime aborts the test.
TEST(KayetonCameraTest, SettingsAreRealtimeSafe) {
  int queries = 0;
  // FakeCamera allocates, so this doesn't use it.  GET_CUR returns zeros.
  KayetonCamera camera(3, [&queries](struct uvc_xu_control_query *query) {
    ++queries;
    if (query->query == 0x81) {
      std::memset(query->data, 0, query->size);
    }
    return 0;
  });
  const KayetonCamera::GammaTable gamma =
      KayetonCamera::SrgbGammaTable(255.0 / 1000);
  aos::ScopedRealtime realtime;
  const auto ok = [](const aos::Status &status) {
    if (!status.has_value()) {
      aos::ScopedNotRealtime not_realtime;
      ADD_FAILURE() << status.error();
    }
  };
  ok(camera.SetVideoType(KayetonCamera::VideoType::kRaw));
  ok(camera.SetVideoType(KayetonCamera::VideoType::kColor));
  ok(camera.SetSensorShutterUs(1500));
  ok(camera.SetSensorGain(4));
  ok(camera.SetWhiteBalanceGain({.red = 300, .green = 256, .blue = 600}));
  ok(camera.SetGammaTable(gamma));
  ok(camera.SetJpegQuality(95));
  ok(camera.SetNoiseFilter(KayetonNoiseFilter::OFF));
  ok(camera.DisableSharpening());
  ok(camera.SetDoubleGain(false));
  ok(camera.SetColorMatrix(KayetonCamera::kFactoryColorMatrix));
  {
    const aos::Result<double> gain = camera.SetAnalogGain(2.9);
    if (!gain.has_value()) {
      aos::ScopedNotRealtime not_realtime;
      ADD_FAILURE() << gain.error();
    }
  }
  ok(camera.SetDigitalGain(1.0));
  ok(camera.SetColorGains({.red = 1.1, .green = 1.0, .blue = 1.3}));
  {
    aos::ScopedNotRealtime not_realtime;
    EXPECT_GT(queries, 0);
  }
}

}  // namespace
}  // namespace frc::vision::testing
