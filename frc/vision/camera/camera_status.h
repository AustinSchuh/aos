#ifndef FRC_VISION_CAMERA_CAMERA_STATUS_H_
#define FRC_VISION_CAMERA_CAMERA_STATUS_H_

#include <sys/types.h>

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>

#include "aos/events/event_loop.h"
#include "frc/vision/camera/v4l2_reader.h"
#include "frc/vision/camera_status_generated.h"

namespace frc::vision {

// Returns the model of the camera with these USB IDs.  `name` is the USB
// product string, or the card from VIDIOC_QUERYCAP, or both.
CameraModel IdentifyCamera(uint16_t vendor_id, uint16_t product_id,
                           std::string_view name);

// Returns true if a camera model has a color sensor.  Models we don't know
// count as mono.
bool IsColor(CameraModel model);

// What sysfs says about a USB device.
struct UsbDevice {
  uint16_t vendor_id = 0;
  uint16_t product_id = 0;
  uint16_t device_version = 0;
  std::string manufacturer;
  std::string product;
  std::string serial;
};

// Returns the USB device which the character device `device` belongs to, or
// nullopt if it isn't on USB.  `sysfs` is where sysfs is mounted, which is
// "/sys" outside of tests.
std::optional<UsbDevice> ReadUsbDevice(std::string_view sysfs, dev_t device);

// Sends a CameraStatus for `reader` on `channel`, when the event loop starts
// and then once a second.  `device` is the camera's device file, for the
// status.
class CameraStatusSender {
 public:
  CameraStatusSender(aos::EventLoop *event_loop, V4L2ReaderBase *reader,
                     std::string_view device, std::string_view channel);

  CameraModel model() const { return model_; }

  // Sets a function which packs a KAYETON camera's status, to add to each
  // CameraStatus.  See KayetonV4L2Reader::PackStatus.  Call this before the
  // event loop runs.  `pack` runs in realtime, so it must not allocate.
  void set_kayeton_status(std::function<flatbuffers::Offset<KayetonStatus>(
                              flatbuffers::FlatBufferBuilder *)>
                              pack) {
    pack_kayeton_ = std::move(pack);
  }

 private:
  void Send();

  aos::EventLoop *const event_loop_;
  V4L2ReaderBase *const reader_;
  const std::string device_;
  // These are only read once, since they can't change while the device is open.
  const std::optional<UsbDevice> usb_;
  const CameraModel model_;
  aos::Sender<CameraStatus> sender_;
  std::function<flatbuffers::Offset<KayetonStatus>(
      flatbuffers::FlatBufferBuilder *)>
      pack_kayeton_;

  uint64_t last_images_sent_ = 0;
  int64_t last_error_frames_ = 0;
  aos::monotonic_clock::time_point last_send_time_;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CAMERA_CAMERA_STATUS_H_
