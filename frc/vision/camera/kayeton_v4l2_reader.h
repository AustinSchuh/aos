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

// Reads images from a KAYETON USB camera, and controls its sensor and ISP
// through the vendor extension unit.  See kayeton_camera.h for the unit, and
// kayeton_tuning.md for how the settings affect each other.
//
// The camera reloads most of its sensor and ISP settings when streaming starts,
// and writing some UVC controls overwrites other settings.  So the settings
// which streaming resets are written as frames arrive.
class KayetonV4L2Reader : public V4L2ReaderBase {
 public:
  // Returns true if `device_name` is a KAYETON camera.  Dies if it can't be
  // opened.
  static bool IsKayetonCamera(std::string_view device_name);

  // `device_name` must be a KAYETON camera.  `pixel_format` is
  // V4L2_PIX_FMT_MJPEG or V4L2_PIX_FMT_YUYV.
  KayetonV4L2Reader(aos::EventLoop *event_loop, aos::Aio *aio,
                    std::string_view device_name,
                    std::string_view image_channel,
                    const CameraStreamSettings *settings,
                    uint32_t pixel_format = V4L2_PIX_FMT_MJPEG);

  ~KayetonV4L2Reader() override;

  // Sets the sensor's shutter, in units of 100 us.  0 selects the ISP's auto
  // exposure.
  void SetExposure(size_t duration) override;

  // Sets the sensor's analog gain, clamped to the camera's range.  That is 1 to
  // 15 on the AR0234 module.
  void SetGain(size_t gain) override;

  // Applies the standard V4L2 image controls and the KAYETON ISP settings in
  // `settings`.  The ones which have to wait for streaming are applied when the
  // next frame arrives.
  //
  // Frames which may have been captured while a gamma table was loading are
  // dropped.
  void SetImageSettings(const CameraStreamSettings &settings);

  // Builds a KayetonStatus with the settings the camera has now.
  flatbuffers::Offset<KayetonStatus> PackStatus(
      flatbuffers::FlatBufferBuilder *fbb) const;

  // Stores the camera info in `request` on the camera, replacing what's there.
  // PackStatus reports whether it worked.
  void Store(const StoreCameraInfo &request);

  // Returns the id and intrinsics stored on the camera, or nullptr if there are
  // none.  See stored_camera_info.h.
  const StoredCameraInfo *stored_camera_info() const {
    return stored_camera_info_.has_value() ? &stored_camera_info_->message()
                                           : nullptr;
  }

 private:
  void OnImageReady();

  // Sets the pixel format, image size and frame rate.  `raw` selects raw Bayer
  // instead of pixel_format_.  The stream must be off.
  void SetFormat(bool raw);
  // Switches between raw Bayer (BAYER_GRBG10) and processed images.
  void SetRaw(bool raw);

  // Turns off the ISP's auto exposure, which would override the vendor shutter.
  void EnsureManualExposure();

  // Sets the V4L2 control `id` to `value`, unless `*last` is already `value`.
  // Updates `*last`.  Returns whether it wrote the control.
  bool SetControl(uint32_t id, int32_t value, std::optional<int32_t> *last);

  void SetIspSettings(const KayetonIspSettings *settings);

  // Marks every setting which starting the stream resets, so that
  // ApplyPendingSettings writes it again.
  void ResetPendingAfterStreamOn();

  // Writes the settings which are marked as pending.  The camera has to be
  // streaming, or it would reset them.  Returns true if the frame which ended
  // at `monotonic_eof` should be dropped.
  bool ApplyPendingSettings(aos::monotonic_clock::time_point monotonic_eof);

  aos::Aio *const aio_;
  const uint32_t pixel_format_;

  std::unique_ptr<KayetonCamera> kayeton_;
  // True while streaming raw Bayer (KayetonVideoType::RAW).
  bool raw_ = false;
  // True once the constructor has started streaming.
  bool streaming_ = false;
  // Reads the camera info stored on the camera into stored_camera_info_.  If
  // that fails, stored_error_ says why.
  void ReadStored();

  std::optional<aos::FlatbufferVector<StoredCameraInfo>> stored_camera_info_;
  std::string stored_error_;
  // The sequence of the last Store request, and why it failed.  The error is
  // empty if it worked.
  std::optional<int32_t> store_sequence_;
  std::string store_error_;

  // The last gain which SetGain wrote.
  std::optional<uint32_t> gain_;

  // The last values written for the standard image controls.
  std::optional<int32_t> sharpness_;
  std::optional<int32_t> brightness_;
  std::optional<int32_t> contrast_;
  std::optional<int32_t> saturation_;
  std::optional<int32_t> gamma_;

  // The last ISP settings requested.  white_balance_ holds nullopt for auto
  // white balance.  gamma_table_ is nullopt for the factory table.
  //
  // Each _pending_ flag is true if its setting still has to be written.
  std::optional<KayetonVideoType> video_type_;
  std::optional<std::optional<KayetonWhiteBalanceT>> white_balance_;
  std::optional<KayetonCamera::GammaTable> gamma_table_;
  bool gamma_table_pending_ = false;
  std::optional<uint8_t> jpeg_quality_;
  bool jpeg_quality_pending_ = false;
  std::optional<KayetonNoiseFilter> noise_filter_;
  bool noise_filter_pending_ = false;
  // True if the config turns the edge sharpening off.
  bool disable_sharpening_ = false;
  bool sharpening_pending_ = false;
  // Whether the config wants the ISP's 2x gain in color.
  bool double_gain_ = false;
  bool double_gain_pending_ = false;
  std::optional<KayetonCamera::ColorMatrix> color_matrix_;
  bool color_matrix_pending_ = false;
  // The sensor gains from the config.  They have to be written again after the
  // stream starts, and after anything else which overwrites them.
  std::optional<double> analog_gain_;
  double digital_gain_ = 1.0;
  KayetonColorGainsT color_gains_;
  bool sensor_gains_pending_ = false;
  // The analog gain step and the shutter which were last written.  The shutter
  // is nullopt if the ISP has taken it over since.
  std::optional<double> applied_analog_gain_;
  std::optional<uint32_t> applied_shutter_us_;
  // What has been written since the stream last started.  Starting it reloads
  // the factory settings, which the defaults here stand for.
  struct Applied {
    std::optional<uint8_t> jpeg_quality;
    std::optional<KayetonNoiseFilter> noise_filter;
    bool sharpening_off = false;
    bool double_gain = true;
    bool color_matrix = false;
    bool gamma_table = false;
  };
  Applied applied_;
  // The number of frames dropped, either while a table was loading or after
  // switching to or from raw.
  uint32_t frames_dropped_ = 0;
  // Frames which end before this are dropped.  They may have been captured
  // while the camera was changing over.
  aos::monotonic_clock::time_point drop_frames_until_ =
      aos::monotonic_clock::min_time;
};

}  // namespace frc::vision

#endif  // FRC_VISION_CAMERA_KAYETON_V4L2_READER_H_
