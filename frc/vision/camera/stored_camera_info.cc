#include "frc/vision/camera/stored_camera_info.h"

#include <algorithm>
#include <cstring>
#include <optional>
#include <regex>

#include "absl/crc/crc32c.h"
#include "absl/strings/str_cat.h"

#include "aos/flatbuffer_merge.h"

namespace frc::vision {
namespace {

using calibration::CameraCalibration;

// The layout in flash, with every number little endian:
//   bytes 0-7    kMagic
//   bytes 8-11   kVersion, the version of this layout
//   bytes 12-15  the length of the flatbuffer
//   bytes 16-19  the CRC32C of the flatbuffer
//   bytes 20-23  0
//   bytes 24-    the StoredCameraInfo flatbuffer
constexpr char kMagic[8] = {'A', 'O', 'S', 'C', 'I', 'N', 'F', 'O'};
constexpr uint32_t kVersion = 1;
constexpr size_t kHeaderSize = 24;

void PutU32(uint8_t *out, uint32_t value) {
  for (int i = 0; i < 4; ++i) {
    out[i] = static_cast<uint8_t>(value >> (8 * i));
  }
}

uint32_t GetU32(const uint8_t *in) {
  uint32_t value = 0;
  for (int i = 0; i < 4; ++i) {
    value |= static_cast<uint32_t>(in[i]) << (8 * i);
  }
  return value;
}

uint32_t Crc(absl::Span<const uint8_t> data) {
  return static_cast<uint32_t>(absl::ComputeCrc32c(std::string_view(
      reinterpret_cast<const char *>(data.data()), data.size())));
}

bool Verifies(absl::Span<const uint8_t> flatbuffer) {
  flatbuffers::Verifier verifier(flatbuffer.data(), flatbuffer.size());
  return verifier.VerifyBuffer<StoredCameraInfo>(nullptr);
}

}  // namespace

aos::FlatbufferDetachedBuffer<CameraCalibration> IntrinsicsOf(
    const CameraCalibration &calibration) {
  flatbuffers::FlatBufferBuilder fbb;
  fbb.ForceDefaults(true);
  const auto intrinsics =
      calibration.has_intrinsics()
          ? fbb.CreateVector(calibration.intrinsics()->data(),
                             calibration.intrinsics()->size())
          : flatbuffers::Offset<flatbuffers::Vector<float>>();
  const auto dist_coeffs =
      calibration.has_dist_coeffs()
          ? fbb.CreateVector(calibration.dist_coeffs()->data(),
                             calibration.dist_coeffs()->size())
          : flatbuffers::Offset<flatbuffers::Vector<float>>();
  const auto camera_id =
      calibration.has_camera_id()
          ? fbb.CreateString(calibration.camera_id()->string_view())
          : flatbuffers::Offset<flatbuffers::String>();
  const auto board =
      calibration.has_board()
          ? aos::RecursiveCopyFlatBuffer(calibration.board(), &fbb)
          : flatbuffers::Offset<calibration::BoardSpec>();

  CameraCalibration::Builder builder(fbb);
  if (calibration.has_intrinsics()) {
    builder.add_intrinsics(intrinsics);
  }
  if (calibration.has_dist_coeffs()) {
    builder.add_dist_coeffs(dist_coeffs);
  }
  if (calibration.has_distortion_model()) {
    builder.add_distortion_model(calibration.distortion_model());
  }
  if (calibration.has_camera_id()) {
    builder.add_camera_id(camera_id);
  }
  if (calibration.has_calibration_timestamp()) {
    builder.add_calibration_timestamp(calibration.calibration_timestamp());
  }
  if (calibration.has_reprojection_error()) {
    builder.add_reprojection_error(calibration.reprojection_error());
  }
  if (calibration.has_board()) {
    builder.add_board(board);
  }
  fbb.Finish(builder.Finish());
  return aos::FlatbufferDetachedBuffer<CameraCalibration>(fbb.Release());
}

aos::Result<aos::FlatbufferDetachedBuffer<StoredCameraInfo>>
MakeStoredCameraInfo(const CameraCalibration &calibration,
                     int64_t write_timestamp_ns) {
  if (!calibration.has_intrinsics() || calibration.intrinsics()->size() != 9) {
    return aos::MakeStringLiteralError(
        "Invalid argument: The calibration needs 9 intrinsics");
  }
  // The stored camera_id is the camera's only identity, so it has to be there.
  if (!calibration.has_camera_id() ||
      !std::regex_match(calibration.camera_id()->str(),
                        std::regex("^[0-9][0-9]-[0-9][0-9]$"))) {
    return aos::MakeError(absl::StrCat(
        "Invalid argument: The calibration needs a camera_id, YY-NN, not \"",
        calibration.has_camera_id() ? calibration.camera_id()->string_view()
                                    : std::string_view(),
        "\""));
  }
  const aos::FlatbufferDetachedBuffer<CameraCalibration> intrinsics =
      IntrinsicsOf(calibration);
  flatbuffers::FlatBufferBuilder fbb;
  const auto camera_id = fbb.CreateString(calibration.camera_id()->str());
  const auto copy = aos::RecursiveCopyFlatBuffer(&intrinsics.message(), &fbb);
  StoredCameraInfo::Builder builder(fbb);
  builder.add_camera_id(camera_id);
  builder.add_calibration(copy);
  builder.add_write_timestamp_ns(write_timestamp_ns);
  fbb.Finish(builder.Finish());
  return aos::FlatbufferDetachedBuffer<StoredCameraInfo>(fbb.Release());
}

aos::Result<std::vector<uint8_t>> EncodeStoredCameraInfo(
    absl::Span<const uint8_t> flatbuffer) {
  if (!Verifies(flatbuffer)) {
    return aos::MakeStringLiteralError(
        "Invalid argument: Not a valid StoredCameraInfo");
  }
  if (kHeaderSize + flatbuffer.size() > KayetonCamera::kUserDataBlockSize) {
    return aos::MakeError(absl::StrCat(
        "Invalid argument: The StoredCameraInfo is ", flatbuffer.size(),
        " bytes, which doesn't fit in a user data block"));
  }
  std::vector<uint8_t> data(kHeaderSize + flatbuffer.size(), 0);
  std::memcpy(data.data(), kMagic, sizeof(kMagic));
  PutU32(&data[8], kVersion);
  PutU32(&data[12], flatbuffer.size());
  PutU32(&data[16], Crc(flatbuffer));
  std::copy(flatbuffer.begin(), flatbuffer.end(), data.begin() + kHeaderSize);
  return data;
}

aos::Result<std::optional<aos::FlatbufferVector<StoredCameraInfo>>>
DecodeStoredCameraInfo(absl::Span<const uint8_t> data) {
  if (data.size() < kHeaderSize) {
    return aos::MakeStringLiteralError(
        "Data loss: Too short for a stored camera info header");
  }
  if (std::all_of(data.begin(), data.begin() + kHeaderSize,
                  [](uint8_t b) { return b == 0xff; })) {
    // The flash is erased, so nothing was ever stored.
    return std::nullopt;
  }
  if (std::memcmp(data.data(), kMagic, sizeof(kMagic)) != 0) {
    return aos::MakeStringLiteralError(
        "Data loss: Something other than camera info is stored");
  }
  if (const uint32_t version = GetU32(&data[8]); version != kVersion) {
    return aos::MakeError(absl::StrCat(
        "Data loss: Unknown stored camera info version ", version));
  }
  const uint32_t length = GetU32(&data[12]);
  if (length > data.size() - kHeaderSize) {
    return aos::MakeError(absl::StrCat(
        "Data loss: Stored camera info's length ", length, " is too long"));
  }
  const absl::Span<const uint8_t> flatbuffer =
      data.subspan(kHeaderSize, length);
  if (Crc(flatbuffer) != GetU32(&data[16])) {
    return aos::MakeStringLiteralError(
        "Data loss: Stored camera info's CRC doesn't match");
  }
  if (!Verifies(flatbuffer)) {
    return aos::MakeStringLiteralError(
        "Data loss: Stored camera info doesn't verify");
  }
  aos::ResizeableBuffer buffer;
  buffer.resize(flatbuffer.size());
  std::memcpy(buffer.data(), flatbuffer.data(), flatbuffer.size());
  return aos::FlatbufferVector<StoredCameraInfo>(std::move(buffer));
}

aos::Status WriteStoredCameraInfo(KayetonCamera *camera,
                                  absl::Span<const uint8_t> flatbuffer) {
  aos::Result<std::vector<uint8_t>> data = EncodeStoredCameraInfo(flatbuffer);
  AOS_RETURN_IF_ERROR(data);
  AOS_RETURN_IF_ERROR(camera->WriteUserData(kStoredCameraInfoBlock, *data));
  // Flash can fail to write, so check that it reads back the same.
  aos::Result<std::vector<uint8_t>> read_back =
      camera->ReadUserData(kStoredCameraInfoBlock);
  if (aos::HasError(read_back)) {
    return aos::MakeError(
        absl::StrCat("Data loss: Reading back the camera info failed: ",
                     read_back.error().message()));
  }
  if (read_back->size() < data->size() ||
      !std::equal(data->begin(), data->end(), read_back->begin())) {
    return aos::MakeStringLiteralError(
        "Data loss: The camera info read back isn't what was written");
  }
  return aos::Ok();
}

aos::Result<std::optional<aos::FlatbufferVector<StoredCameraInfo>>>
ReadStoredCameraInfo(KayetonCamera *camera) {
  aos::Result<std::vector<uint8_t>> data =
      camera->ReadUserData(kStoredCameraInfoBlock);
  AOS_RETURN_IF_ERROR(data);
  return DecodeStoredCameraInfo(*data);
}

}  // namespace frc::vision
