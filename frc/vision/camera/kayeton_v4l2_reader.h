#ifndef FRC_VISION_CAMERA_KAYETON_V4L2_READER_H_
#define FRC_VISION_CAMERA_KAYETON_V4L2_READER_H_

#include <linux/videodev2.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

#include "aos/events/aio.h"
#include "aos/events/event_loop.h"
#include "aos/flatbuffers.h"
#include "aos/time/time.h"
#include "frc/vision/calibration_generated.h"
#include "frc/vision/camera/kayeton_camera.h"
#include "frc/vision/camera/v4l2_reader.h"
#include "frc/vision/camera_settings_generated.h"
#include "frc/vision/camera_status_generated.h"
#include "frc/vision/store_camera_info_generated.h"
#include "frc/vision/stored_camera_info_generated.h"

namespace frc::vision {

// Reads MJPEG (or YUYV) images from a KAYETON (Sunplus "Gen60") USB camera,
// and drives its sensor and ISP through the vendor extension unit (see
// kayeton_camera.h):
//   * exposure_100us and gain set the sensor shutter and analog gain, since
//     the UVC exposure control isn't in 100 us units on these cameras and UVC
//     gain is an ISP digital gain.
//   * The kayeton table of CameraStreamSettings, and the standard V4L2 image
//     controls in CameraStreamSettings, are applied by SetImageSettings.
//
// The camera reloads most of its ISP and sensor settings when streaming
// starts, and some UVC controls overwrite others, so settings which only
// stick while streaming are (re)written as frames arrive.  See
// kayeton_tuning.md for how the settings interact.
class KayetonV4L2Reader : public V4L2ReaderBase {
 public:
  // Returns true if device_name is a KAYETON camera.
  static bool IsKayetonCamera(std::string_view device_name);

  // device_name must be a KAYETON camera.  pixel_format is V4L2_PIX_FMT_MJPEG
  // or V4L2_PIX_FMT_YUYV.
  KayetonV4L2Reader(aos::EventLoop *event_loop, aos::Aio *aio,
                    std::string_view device_name,
                    std::string_view image_channel,
                    const CameraStreamSettings *settings,
                    uint32_t pixel_format = V4L2_PIX_FMT_MJPEG);

  ~KayetonV4L2Reader() override;

  // Sets the sensor shutter; 0 selects the ISP's auto exposure.
  void SetExposure(size_t duration) override;

  // Sets the analog sensor gain, clamped to the camera's range (1-15 on the
  // AR0234 module).
  void SetGain(size_t gain) override;

  // Applies the image processing settings: the standard V4L2 image controls
  // and the KAYETON ISP settings.  Only settings which changed since the last
  // call are written.
  //
  // A gamma table is loaded once the camera is streaming (starting the stream
  // reloads the factory table), and frames which overlap loading it are
  // dropped.
  void SetImageSettings(const CameraStreamSettings &settings);

  // What the camera has been given, as it stands, for CameraStatus.
  flatbuffers::Offset<KayetonStatus> PackStatus(
      flatbuffers::FlatBufferBuilder *fbb) const;

  // Stores request's camera info on the camera, replacing what's there, for
  // the page to flash a calibration to it.  The status says how it went.
  void Store(const StoreCameraInfo &request);

  // The id and intrinsics stored on the camera (see stored_camera_info.h), if
  // it has any.
  const StoredCameraInfo *stored_camera_info() const {
    return stored_camera_info_.has_value() ? &stored_camera_info_->message()
                                           : nullptr;
  }

 private:
  void OnImageReady();

  // Sets the pixel format (pixel_format_, or YUYV for raw), size and frame
  // rate.  The stream must be off.
  void SetFormat(bool raw);
  // Switches streaming raw Bayer (BAYER_GRBG10) on or off.
  void SetRaw(bool raw);

  // Puts the ISP's auto exposure in manual mode so it doesn't override the
  // vendor shutter.
  void EnsureManualExposure();

  // Sets V4L2 control id to value unless *last already says it is; returns
  // whether it wrote it.
  bool SetControl(uint32_t id, int32_t value, std::optional<int32_t> *last);

  void SetIspSettings(const KayetonIspSettings *settings);

  // Marks everything which starting the stream resets as needing writing.
  void ResetPendingAfterStreamOn();

  // Applies pending settings which only stick once the camera is streaming.
  // Returns true if the frame which ended at monotonic_eof should be dropped
  // because it may have been captured while a gamma table was loading.
  bool ApplyPendingSettings(aos::monotonic_clock::time_point monotonic_eof);

  aos::Aio *const aio_;
  const uint32_t pixel_format_;

  std::unique_ptr<KayetonCamera> kayeton_;
  // Whether it's streaming raw Bayer (KayetonVideoType::RAW).
  bool raw_ = false;
  // Whether the constructor has started streaming.
  bool streaming_ = false;
  // Reads what's stored on the camera into stored_camera_info_, or why it
  // can't into stored_error_.
  void ReadStored();

  std::optional<aos::FlatbufferVector<StoredCameraInfo>> stored_camera_info_;
  std::string stored_error_;
  // The last Store, by its sequence, and why it failed, empty if it didn't.
  std::optional<int32_t> store_sequence_;
  std::string store_error_;

  // The last integer gain set, if any.
  std::optional<uint32_t> gain_;

  // The last values written for the standard image controls.
  std::optional<int32_t> sharpness_;
  std::optional<int32_t> brightness_;
  std::optional<int32_t> contrast_;
  std::optional<int32_t> saturation_;
  std::optional<int32_t> gamma_;

  // The last ISP settings written.  white_balance is nullopt for auto white
  // balance, and gamma_table is nullopt for the factory table.
  std::optional<KayetonVideoType> video_type_;
  std::optional<std::optional<KayetonCamera::WhiteBalanceGain>> white_balance_;
  std::optional<KayetonCamera::GammaTable> gamma_table_;
  // True if gamma_table_ needs loading.
  bool gamma_table_pending_ = false;
  std::optional<uint8_t> jpeg_quality_;
  // True if jpeg_quality_ needs writing.
  bool jpeg_quality_pending_ = false;
  std::optional<KayetonCamera::NoiseFilter> noise_filter_;
  // True if noise_filter_ needs writing.
  bool noise_filter_pending_ = false;
  // True if the config turns the edge sharpening off.
  bool disable_sharpening_ = false;
  // True if the edge sharpening needs turning off again.
  bool sharpening_pending_ = false;
  // Whether the config wants the ISP's 2x gain in color, and whether it
  // needs writing (the firmware sets it at stream start).
  bool double_gain_ = false;
  bool double_gain_pending_ = false;
  std::optional<KayetonCamera::ColorMatrix> color_matrix_;
  // True if color_matrix_ needs writing.
  bool color_matrix_pending_ = false;
  // Sensor gains from the config, written (after the stream starts, and
  // after anything which rewrites them) when sensor_gains_pending_.
  std::optional<double> analog_gain_;
  double digital_gain_ = 1.0;
  KayetonCamera::ColorGains color_gains_;
  bool sensor_gains_pending_ = false;
  // The analog gain step last written, and the shutter.
  std::optional<double> applied_analog_gain_;
  std::optional<uint32_t> applied_shutter_us_;
  // What's been written since the stream last started (which reloads the
  // factory's): unset or false is the factory's.
  struct Applied {
    std::optional<uint8_t> jpeg_quality;
    std::optional<KayetonCamera::NoiseFilter> noise_filter;
    bool sharpening_off = false;
    bool double_gain = true;
    bool color_matrix = false;
    bool gamma_table = false;
  };
  Applied applied_;
  // Frames dropped while tables load or after switching to or from raw.
  uint32_t frames_dropped_ = 0;
  // Frames which end before this may have been captured while loading a
  // gamma table.
  aos::monotonic_clock::time_point drop_frames_until_ =
      aos::monotonic_clock::min_time;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CAMERA_KAYETON_V4L2_READER_H_
