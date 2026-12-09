#include <string.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <vector>

#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/str_cat.h"

#include "aos/configuration.h"
#include "aos/containers/inlined_vector.h"
#include "aos/events/event_loop.h"
#include "aos/events/shm_event_loop.h"
#include "aos/init.h"
#include "aos/realtime.h"
#include "frc/vision/require_realtime.h"
#include "frc/vision/turbojpeg_decoder_status_static.h"
#include "frc/vision/vision_generated.h"
#include "turbojpeg.h"

ABSL_FLAG(std::string, config, "aos_config.json",
          "File path of aos configuration");
ABSL_FLAG(std::string, channel, "/camera", "Channel name for the camera.");

ABSL_FLAG(uint32_t, skip, 0,
          "Number of images to skip to reduce the framerate of inference to "
          "reduce GPU load.");

namespace frc::vision {

class TurboJpegDecoder {
 public:
  TurboJpegDecoder(aos::EventLoop *event_loop)
      : event_loop_(event_loop),
        handle_(tjInitDecompress()),
        camera_output_sender_(event_loop_->MakeSender<CameraImage>(
            absl::StrCat(absl::GetFlag(FLAGS_channel), "/gray"))),
        status_sender_(event_loop_->MakeSender<TurboJpegDecoderStatusStatic>(
            absl::StrCat(absl::GetFlag(FLAGS_channel), "/gray"))) {
    ABSL_CHECK(handle_) << "Error initializing turbojpeg decompressor.";
    aos::TimerHandler *status_timer =
        event_loop_->AddTimer([this]() { SendStatus(); });
    event_loop_->OnRun([this, status_timer]() {
      status_window_start_ = event_loop_->monotonic_now();
      // Wait for a full period, so that the first status has a useful one too.
      status_timer->Schedule(status_window_start_ + std::chrono::seconds(1),
                             std::chrono::seconds(1));
    });
    event_loop_->MakeWatcher(
        absl::GetFlag(FLAGS_channel),
        [this](const CameraImage &image) { ProcessImage(image); });
  }

  ~TurboJpegDecoder() { tjDestroy(handle_); }

 private:
  void ProcessImage(const CameraImage &image) {
    // A camera which is being tuned can send raw Bayer images.  They aren't
    // JPEGs, so there's nothing to decode.  calibration_server makes the gray
    // images from them instead.
    if (image.format() == ImageFormat::BAYER_GRBG10) {
      return;
    }
    ABSL_CHECK(image.format() == ImageFormat::MJPEG_MONO ||
               image.format() == ImageFormat::MJPEG_COLOR)
        << ": Expected MJPEG format but got: "
        << EnumNameImageFormat(image.format());

    if (skip_ != 0) {
      --skip_;
      return;
    } else {
      skip_ = absl::GetFlag(FLAGS_skip);
    }

    int width, height, subsamp, colorspace;

    {
      aos::ScopedNotRealtime nrt;
      if (tjDecompressHeader3(handle_, image.data()->data(),
                              image.data()->size(), &width, &height, &subsamp,
                              &colorspace) != 0) {
        ++failed_decodes_;
        const char *const error = tjGetErrorStr();
        const size_t truncated_len =
            strnlen(error, last_error_message_.capacity());
        last_error_message_.resize(truncated_len);
        memcpy(last_error_message_.data(), error, truncated_len);
        ABSL_VLOG(1) << "Error decompressing image: " << error;
        return;
      }
    }

    // Color images are decoded to I420, and mono ones to only gray.
    const bool color = image.format() == ImageFormat::MJPEG_COLOR;
    const size_t gray_size = static_cast<size_t>(width) * height;
    const int chroma_width = (width + 1) / 2;
    const int chroma_height = (height + 1) / 2;
    const size_t output_size =
        color
            ? gray_size + 2 * static_cast<size_t>(chroma_width) * chroma_height
            : gray_size;

    auto builder = camera_output_sender_.MakeBuilder();

    // Allocate space directly in the flatbuffer.
    uint8_t *image_data_ptr = nullptr;
    flatbuffers::Offset<flatbuffers::Vector<uint8_t>> data_offset =
        builder.fbb()->CreateUninitializedVector(output_size, 1,
                                                 &image_data_ptr);

    {
      aos::ScopedNotRealtime nrt;
      const bool failed =
          color ? !DecodeToI420(image, width, height, subsamp, image_data_ptr)
                : tjDecompress2(handle_, image.data()->data(),
                                image.data()->size(), image_data_ptr, width,
                                0 /* pitch */, height, TJPF_GRAY, 0) != 0;
      if (failed) {
        ++failed_decodes_;
        const char *const error = tjGetErrorStr();
        const size_t truncated_len =
            strnlen(error, last_error_message_.capacity());
        last_error_message_.resize(truncated_len);
        memcpy(last_error_message_.data(), error, truncated_len);
        ABSL_VLOG(1) << "Error decompressing image: " << error;
        return;
      }
    }
    ++successful_decodes_;

    // Carry the camera image's UUID through to the decoded image.
    flatbuffers::Offset<flatbuffers::Vector<uint8_t>> capture_uuid_offset;
    if (image.capture_uuid() != nullptr) {
      capture_uuid_offset = builder.fbb()->CreateVector(
          image.capture_uuid()->data(), image.capture_uuid()->size());
    }
    CameraImage::Builder camera_image_builder(*builder.fbb());

    camera_image_builder.add_rows(height);
    camera_image_builder.add_cols(width);
    camera_image_builder.add_data(data_offset);
    if (!capture_uuid_offset.IsNull()) {
      camera_image_builder.add_capture_uuid(capture_uuid_offset);
    }
    camera_image_builder.add_monotonic_timestamp_ns(
        image.monotonic_timestamp_ns());
    camera_image_builder.add_format(color ? frc::vision::ImageFormat::YUV420
                                          : frc::vision::ImageFormat::MONO8);

    builder.CheckOk(builder.Send(camera_image_builder.Finish()));

    ABSL_VLOG(1) << "Decompressed " << image.data()->size() << " bytes to "
                 << width << "x" << height << " in "
                 << std::chrono::duration<double>(
                        event_loop_->monotonic_now() -
                        event_loop_->context().monotonic_event_time)
                        .count()
                 << "sec";
  }

  // Decodes the JPEG in |image| into |out| as I420.  |subsamp| is its TJSAMP_*
  // chroma subsampling.  Only 4:2:2, 4:2:0 and gray are supported.
  //
  // Returns false if it fails.  tjGetErrorStr() has the reason, except when the
  // subsampling isn't supported.
  bool DecodeToI420(const CameraImage &image, int width, int height,
                    int subsamp, uint8_t *out) {
    const int chroma_width = (width + 1) / 2;
    const int chroma_height = (height + 1) / 2;
    uint8_t *const u_out = out + static_cast<size_t>(width) * height;
    uint8_t *const v_out =
        u_out + static_cast<size_t>(chroma_width) * chroma_height;
    // A gray JPEG has no chroma, so fill it in with 128, which is no color.
    if (subsamp == TJSAMP_GRAY) {
      if (tjDecompress2(handle_, image.data()->data(), image.data()->size(),
                        out, width, 0, height, TJPF_GRAY, 0) != 0) {
        return false;
      }
      memset(u_out, 128, 2 * static_cast<size_t>(chroma_width) * chroma_height);
      return true;
    }
    if (subsamp != TJSAMP_422 && subsamp != TJSAMP_420) {
      return false;
    }
    // Decode to planes.  Y goes straight to the output, but the chroma may
    // still have too many rows, so it goes to chroma_.
    const int plane_height = tjPlaneHeight(1, height, subsamp);
    const size_t plane_size = static_cast<size_t>(chroma_width) * plane_height;
    chroma_.resize(2 * plane_size);
    unsigned char *planes[3] = {out, chroma_.data(),
                                chroma_.data() + plane_size};
    int strides[3] = {width, chroma_width, chroma_width};
    if (tjDecompressToYUVPlanes(handle_, image.data()->data(),
                                image.data()->size(), planes, width, strides,
                                height, 0) != 0) {
      return false;
    }
    // I420 has half as many chroma rows as the image.  4:2:0 already does, so
    // copy those rows.  The cameras send 4:2:2, which has all of the rows, so
    // average them in pairs.
    for (int plane = 0; plane < 2; ++plane) {
      const uint8_t *in = chroma_.data() + plane * plane_size;
      uint8_t *const plane_out = plane == 0 ? u_out : v_out;
      for (int row = 0; row < chroma_height; ++row) {
        uint8_t *const row_out =
            plane_out + static_cast<size_t>(row) * chroma_width;
        if (plane_height == chroma_height) {
          memcpy(row_out, in + static_cast<size_t>(row) * chroma_width,
                 chroma_width);
          continue;
        }
        const uint8_t *const first =
            in + static_cast<size_t>(2 * row) * chroma_width;
        const uint8_t *const second =
            in + static_cast<size_t>(std::min(2 * row + 1, plane_height - 1)) *
                     chroma_width;
        for (int x = 0; x < chroma_width; ++x) {
          row_out[x] = (first[x] + second[x] + 1) / 2;
        }
      }
    }
    return true;
  }

  void SendStatus() {
    auto builder = status_sender_.MakeStaticBuilder();
    builder->set_successful_decodes(successful_decodes_);
    builder->set_failed_decodes(failed_decodes_);
    const aos::monotonic_clock::time_point now = event_loop_->monotonic_now();
    builder->set_period_ns((now - status_window_start_).count());
    status_window_start_ = now;
    if (failed_decodes_ > 0) {
      auto error_fbs = builder->add_last_error_message();
      ABSL_CHECK(error_fbs->reserve(last_error_message_.size()));
      error_fbs->SetString(std::string_view(last_error_message_.data(),
                                            last_error_message_.size()));
    }
    builder.CheckOk(builder.Send());
    // Reset counters for next status message.
    successful_decodes_ = 0;
    failed_decodes_ = 0;
  }

  aos::EventLoop *event_loop_;
  tjhandle handle_;
  // The decoded chroma, U and then V, before it's reduced to 4:2:0.
  std::vector<uint8_t> chroma_;
  aos::Sender<CameraImage> camera_output_sender_;

  aos::Sender<TurboJpegDecoderStatusStatic> status_sender_;
  int successful_decodes_ = 0;
  int failed_decodes_ = 0;
  // When the counts above were last reset.
  aos::monotonic_clock::time_point status_window_start_ =
      aos::monotonic_clock::min_time;
  aos::InlinedVector<char, 128> last_error_message_;

  size_t skip_ = 0;
};

int Main() {
  aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));

  aos::ShmEventLoop event_loop(&config.message());

  // Run realtime, with the priority from the config.
  RequireRealtime(&event_loop);

  TurboJpegDecoder turbo_jpeg_decoder(&event_loop);

  event_loop.Run();

  return 0;
}

}  // namespace frc::vision

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);
  return frc::vision::Main();
}
