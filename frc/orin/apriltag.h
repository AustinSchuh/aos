#ifndef FRC_ORIN_APRILTAG_H_
#define FRC_ORIN_APRILTAG_H_

#include <algorithm>
#include <array>
#include <chrono>
#include <limits>
#include <optional>

#include "third_party/apriltag/apriltag.h"

#include "cuda_runtime.h"
#include "device_launch_parameters.h"
#include "frc/orin/blob_pairs.h"
#include "frc/orin/cuda.h"
#include "frc/orin/gpu_image.h"
#include "frc/orin/line_fit_filter.h"
#include "frc/orin/lockless_pool.h"
#include "frc/orin/points.h"
#include "frc/orin/threshold.h"
#include "frc/vision/calibration_generated.h"
#include "frc/vision/vision_generated.h"

namespace frc::apriltag {

struct QuadCorners {
  float corners[4][2];
  bool reversed_border;
  uint32_t blob_index;
};

struct CameraMatrix {
  double fx;
  double cx;
  double fy;
  double cy;
};

struct DistCoeffs {
  double k1;
  double k2;
  double p1;
  double p2;
  double k3;
  double k4;
  double k5;
  double k6;
  // Are we using 5 or 8 parameter model?
  int num_params;
};

// Returns calibration's intrinsics in the forms the detector takes.
// gpu_apriltag and apriltag_benchmark both use these, so the benchmark
// undistorts the way the robot does.
inline CameraMatrix GetCameraMatrix(
    const frc::vision::calibration::CameraCalibration *calibration) {
  auto intrinsics = calibration->intrinsics();
  return CameraMatrix{
      .fx = intrinsics->Get(0),
      .cx = intrinsics->Get(2),
      .fy = intrinsics->Get(4),
      .cy = intrinsics->Get(5),
  };
}

inline DistCoeffs GetDistCoeffs(
    const frc::vision::calibration::CameraCalibration *calibration) {
  auto dist_coeffs = calibration->dist_coeffs();
  int num_params = dist_coeffs->size();
  return DistCoeffs{.k1 = dist_coeffs->Get(0),
                    .k2 = dist_coeffs->Get(1),
                    .p1 = dist_coeffs->Get(2),
                    .p2 = dist_coeffs->Get(3),
                    .k3 = dist_coeffs->Get(4),
                    .k4 = (num_params >= 8 ? dist_coeffs->Get(5) : 0.0),
                    .k5 = (num_params >= 8 ? dist_coeffs->Get(6) : 0.0),
                    .k6 = (num_params >= 8 ? dist_coeffs->Get(7) : 0.0),
                    .num_params = num_params};
}

// GPU based april tag detector.
class GpuDetector {
 public:
  // The number of blobs we will consider when counting april tags.
  static constexpr size_t kMaxBlobs = IndexPoint::kMaxBlobs;

  // Constructs a detector, reserving space for detecting tags of the provided
  // with and height, using the provided detector options.
  //
  // The image must fit the detector's fixed-width fields: width and height are
  // multiples of 8 and at most kMaxImageDimension, and width * height is under
  // 2^22.  --use_neon also needs a MONO8 image with a width that is a multiple
  // of 16.  Blobs with more than kMaxBlobPoints boundary points are rejected as
  // too big, so tags whose outline is longer than about 6144 pixels go
  // undetected, which only matters when width + height is over 3072.
  //
  // With keep_intermediates, Detect() also writes the intermediate results
  // which only the debug methods read and which it otherwise skips: the label
  // image CopyUnionMarkersTo() copies, and the sorted points, line fit points,
  // errors, filtered errors, and peaks the methods from
  // CopySortedSelectedBlobs() to CopyPeaks() copy.
  GpuDetector(size_t width, size_t height, apriltag_detector_t *tag_detector,
              CameraMatrix camera_matrix, DistCoeffs distortion_coefficients,
              vision::ImageFormat image_format,
              bool keep_intermediates = false);
  virtual ~GpuDetector();

  size_t width() const { return width_; }
  size_t height() const { return height_; }

  // Detects april tags in the provided image.
  void Detect(const uint8_t *image, const uint8_t *image_device);

  const std::vector<QuadCorners> &FitQuads() const;

  // The last Detect()'s detections, sorted by id, and by quad within an id, so
  // the same image always gives the same order.
  const zarray_t *Detections() const { return detections_; }

  // Records a CUDA event between every GPU stage of Detect() so StageTimesMs()
  // can report them.  Off by default because each record costs launch-path CPU
  // time and the report adds to Detect()'s latency, and because it launches
  // each stage on its own instead of as one CUDA graph.
  void set_stage_timing(bool stage_timing) {
    stage_timing_ = stage_timing;
    stage_times_ms_.clear();
  }

  // Time each stage of the last Detect() took, in pipeline order, if stage
  // timing is on.  For benchmarking; the names may change as the pipeline
  // does.  "NEON threshold (host)" is host time, and the "UF" stages split
  // "Unionfinding"; the rest sum to GpuTimeMs().
  const std::vector<std::pair<std::string_view, float>> &StageTimesMs() const {
    return stage_times_ms_;
  }
  // Records a CUDA event at the start of Detect() and reads the time since it
  // at the end so GpuTimeMs() can report it.  Off by default because the
  // record and the read cost CPU time on every frame.
  void set_measure_gpu_time(bool measure_gpu_time) {
    measure_gpu_time_ = measure_gpu_time;
  }

  // GPU time of the last Detect(), from the first event on the main stream to
  // the end of the last kernel.  NaN unless measure_gpu_time is on.
  float GpuTimeMs() const { return gpu_time_ms_; }
  // Host time spent after the GPU finished (quad filtering and decoding) in
  // the last Detect().
  float HostDecodeTimeMs() const { return host_decode_time_ms_; }

  // True if the last Detect() found more than kMaxBlobs blob pairs and dropped
  // the frame without detecting anything.
  bool last_frame_overflowed() const { return last_frame_overflowed_; }

  // Debug methods to expose internal state for testing.
  void CopyGrayTo(uint8_t *output) const {
    gray_image_device_.MemcpyTo(output);
  }
  void CopyDecimatedTo(uint8_t *output) const {
    if (use_neon_) {
      std::ranges::copy(decimated_image_mapped_->host_span(), output);
    } else {
      decimated_image_gpu_->MemcpyTo(output);
    }
  }
  void CopyThresholdedTo(uint8_t *output) const {
    if (use_neon_) {
      std::ranges::copy(thresholded_image_mapped_->host_span(), output);
    } else {
      thresholded_image_gpu_->MemcpyTo(output);
    }
  }
  // Only with keep_intermediates.
  void CopyUnionMarkersTo(uint32_t *output) const {
    ABSL_CHECK(keep_intermediates_);
    union_markers_device_.MemcpyTo(output);
  }

  // The points between blobs, in no particular order.  Only valid for frames
  // which did not overflow.
  std::vector<QuadBoundaryPoint> CopyBoundaryPoints() const;

  int NumBoundaryPoints() const {
    return frame_status_.host_ptr()->num_boundary_points;
  }

  void CopyUnionMarkersSizeTo(uint32_t *output) const {
    union_markers_size_device_.MemcpyTo(output);
  }

  // The number of blob pairs.  Past kMaxBlobs, the GPU stops counting some of
  // them.
  int NumQuads() const { return frame_status_.host_ptr()->num_blob_pairs; }

  std::vector<MinMaxExtents> CopyExtents() const {
    return extents_device_.Copy(std::min<size_t>(NumQuads(), kMaxBlobs));
  }

  std::vector<MinMaxExtents> CopySelectedExtents() const {
    return selected_extents_device_.Copy(
        std::min<size_t>(NumQuads(), kMaxBlobs));
  }

  // Every entry, including the empty ones past the blob pairs.
  std::vector<MinMaxExtents> CopyAllSelectedExtents() const {
    return selected_extents_device_.Copy(kMaxBlobs);
  }

  int NumSelectedPairs() const { return num_selected_blobs_device_.Copy()[0]; }

  std::vector<IndexPoint> CopySelectedBlobs() const {
    return selected_blobs_device_.Copy(NumSelectedPairs());
  }

  // From here to CopyPeaks(), only with keep_intermediates.
  std::vector<IndexPoint> CopySortedSelectedBlobs() const {
    ABSL_CHECK(keep_intermediates_);
    return sorted_selected_blobs_device_.Copy(NumSelectedPairs());
  }

  std::vector<LineFitPoint> CopyLineFitPoints() const {
    ABSL_CHECK(keep_intermediates_);
    return line_fit_points_device_.Copy(NumSelectedPairs());
  }

  std::vector<double> CopyErrors() const {
    ABSL_CHECK(keep_intermediates_);
    return errs_device_.Copy(NumSelectedPairs());
  }

  std::vector<double> CopyFilteredErrors() const {
    ABSL_CHECK(keep_intermediates_);
    return filtered_errs_device_.Copy(NumSelectedPairs());
  }
  std::vector<Peak> CopyPeaks() const {
    ABSL_CHECK(keep_intermediates_);
    return filtered_is_local_peak_device_->Copy(NumSelectedPairs());
  }

  // The number of valid quads the GPU fit.
  int NumFitQuads() const { return CopyFitQuads().size(); }

  // The valid quads the GPU fit, in blob order.
  std::vector<FitQuad> CopyFitQuads() const;

  void AdjustCenter(float corners[4][2]) const;

  // TODO(max): We probably don't want to use these after our test images are
  // just orin images
  void SetCameraMatrix(CameraMatrix camera_matrix) {
    camera_matrix_ = camera_matrix;
  }

  void SetDistortionCoefficients(DistCoeffs distortion_coefficients) {
    distortion_coefficients_ = distortion_coefficients;
  }

  // (Re-)distort pixels based on our camera model, using pinhole camera model
  static void ReDistort(double *u, double *v, const CameraMatrix *camera_matrix,
                        const DistCoeffs *distortion_coefficients);

  // Undistort pixels based on our camera model, using iterative algorithm
  // Returns false if we fail to converge
  static bool UnDistort(double *u, double *v, const CameraMatrix *camera_matrix,
                        const DistCoeffs *distortion_coefficients);

  // Moves quad's corners onto the strongest gradients in image near its
  // edges, fitting each edge's line in undistorted pixels.  td->quad_decimate
  // must be 2.
  static void RefineEdges(const apriltag_detector_t *td,
                          const image_u8_t *image, struct quad *quad,
                          const CameraMatrix *camera_matrix,
                          const DistCoeffs *distortion_coefficients);

 private:
  // Enqueues everything from labeling the thresholded image to fitting quads
  // on stream_, recording the stage events if record_stages.  With
  // fork_big_blobs, the big-blob quad fit runs on big_blob_stream_, parallel
  // to the tiny- and small-blob quad fits.
  void EnqueueQuadFitting(bool record_stages, bool fork_big_blobs);

  void UpdateFitQuads();

  void AdjustPixelCenters();

  void DecodeTags();

  // Refines and decodes quad_corners_host_[quad_index] from image, adding what
  // it decodes to detections.
  void DecodeQuad(size_t quad_index, image_u8_t *image, zarray_t *detections);

  // Creates a GPU image wrapped around the provided memory.
  template <typename T>
  GpuImage<T> ToGpuImage(GpuMemory<T> &memory) {
    if (memory.size() == width_ * height_) {
      return GpuImage<T>{
          .data = memory.get(),
          .rows = height_,
          .cols = width_,
          .step = width_,
      };
    } else if (memory.size() == width_ * height_ / 4) {
      return GpuImage<T>{
          .data = memory.get(),
          .rows = height_ / 2,
          .cols = width_ / 2,
          .step = width_ / 2,
      };
    } else {
      ABSL_LOG(FATAL) << "Unknown image shape";
    }
  }

  // Creates a half resolution GPU image wrapped around data.
  template <typename T>
  GpuImage<T> ToDecimatedGpuImage(T *data) {
    return GpuImage<T>{
        .data = data,
        .rows = height_ / 2,
        .cols = width_ / 2,
        .step = width_ / 2,
    };
  }

  // Size of the image.
  const size_t width_;
  const size_t height_;

  // Detector parameters.
  apriltag_detector_t *tag_detector_;

  // --use_neon when constructed, which picks the threshold and how the
  // decimated and thresholded images are allocated.
  const bool use_neon_;
  // Whether Detect() writes the intermediates only the debug methods read.
  // frame_graph_ and launching each stage on its own both read it, so they
  // always agree.
  const bool keep_intermediates_;

  // Stream to operate on.
  CudaStream stream_;
  // The big-blob quad fit's branch of frame_graph_, at the greatest priority,
  // and the events which fork it from stream_ and join it back.
  const int big_blob_priority_ = GreatestStreamPriority();
  CudaStream big_blob_stream_{big_blob_priority_};
  CudaEvent fork_big_blobs_{cudaEventDisableTiming};
  CudaEvent join_big_blobs_{cudaEventDisableTiming};

  // Events between the steps.  Detect() always records the events it waits
  // on, start_ for GPU time or stage timing, and the rest only for stage
  // timing.
  //
  // Every event the host waits on is a cudaEventBlockingSync event.  Sleeping
  // there instead of spinning frees the core while the GPU is busy, which
  // matters most when other processes hold the GPU.
  CudaEvent start_;
  CudaEvent after_image_memcpy_to_device_;
  CudaEvent after_threshold_;
  CudaEvent after_memcpy_gray_;
  // After each of LabelImage's kernels.
  std::array<CudaEvent, 4> after_labeling_kernel_;
  CudaEvent after_bin_pairs_;
  CudaEvent after_rank_pairs_;
  CudaEvent after_pair_extents_;
  CudaEvent after_scatter_;
  CudaEvent after_blob_work_list_;
  CudaEvent after_tiny_blob_quads_;
  CudaEvent after_small_blob_quads_;
  CudaEvent after_quad_fit_{cudaEventBlockingSync};

  // EnqueueQuadFitting(false, true), captured, unless --sync is set.
  // Launching it submits the frame's GPU work after thresholding in one call.
  // The GPU MONO8 threshold reads the image address from image_address_ when
  // it runs, so the graph starts with it when frame_graph_thresholds_, and
  // then submits all of the frame's GPU work.
  std::optional<CudaGraph> frame_graph_;
  bool frame_graph_thresholds_ = false;

  // The device address of the image the GPU MONO8 threshold reads.  Detect()
  // writes it before launching the threshold, and the last frame's threshold
  // finished before the last Detect() returned.
  MappedHostMemory<const uint8_t *> image_address_{1};

  // A stage's time is from begin to end.
  struct Stage {
    std::string_view name;
    CudaEvent *begin;
    CudaEvent *end;
  };
  // The stages StageTimesMs() reports, in order.
  const std::array<Stage, 16> stages_{{
      {"Memcpy", &start_, &after_image_memcpy_to_device_},
      {"Threshold", &after_image_memcpy_to_device_, &after_threshold_},
      {"Memcpy Gray", &after_threshold_, &after_memcpy_gray_},
      {"Unionfinding", &after_memcpy_gray_, &after_labeling_kernel_[2]},
      {"UF Tile", &after_memcpy_gray_, &after_labeling_kernel_[0]},
      {"UF Border", &after_labeling_kernel_[0], &after_labeling_kernel_[1]},
      {"UF Resolve", &after_labeling_kernel_[1], &after_labeling_kernel_[2]},
      {"Label and diff", &after_labeling_kernel_[2],
       &after_labeling_kernel_[3]},
      {"Bin pairs", &after_labeling_kernel_[3], &after_bin_pairs_},
      {"Rank pairs", &after_bin_pairs_, &after_rank_pairs_},
      {"Pair extents", &after_rank_pairs_, &after_pair_extents_},
      {"Scatter selected", &after_pair_extents_, &after_scatter_},
      {"Blob work list", &after_scatter_, &after_blob_work_list_},
      {"Tiny blob quads", &after_blob_work_list_, &after_tiny_blob_quads_},
      {"Small blob quads", &after_tiny_blob_quads_, &after_small_blob_quads_},
      {"Big blob quads", &after_small_blob_quads_, &after_quad_fit_},
  }};

  // TODO(austin): Remove this...
  HostMemory<uint8_t> gray_image_host_;
  const uint8_t *gray_image_host_ptr_;

  // Starting color image.
  GpuMemory<uint8_t> color_image_device_;
  // Full size gray scale image.
  GpuMemory<uint8_t> gray_image_device_;
  // Half resolution, gray, decimated image, and its thresholded twin.  Kernels
  // use them through decimated_image_device_ and thresholded_image_device_.
  //
  // The GPU threshold writes them on the GPU, so without --use_neon they are
  // ordinary device memory.
  //
  // The NEON threshold writes them from the CPU, so with --use_neon they are
  // mapped host memory.  Kernels on any stream may read that, and the CPU only
  // has to wait for the ones using it.  Managed memory would need more care on
  // the Orin, which has no concurrent managed access: the CPU may not touch it
  // while anything in the process runs on the GPU, unless it's attached to one
  // stream, and then only that stream may read it.
  std::optional<GpuMemory<uint8_t>> decimated_image_gpu_;
  std::optional<GpuMemory<uint8_t>> thresholded_image_gpu_;
  std::optional<MappedHostMemory<uint8_t>> decimated_image_mapped_;
  std::optional<MappedHostMemory<uint8_t>> thresholded_image_mapped_;
  uint8_t *decimated_image_device_ = nullptr;
  uint8_t *thresholded_image_device_ = nullptr;

  // The union markers for each pixel, only written with keep_intermediates.
  GpuMemory<uint32_t> union_markers_device_;
  // The size of each blob.  The blob size is stored at the index of the stored
  // union marker id in union_markers_device_ aboe.  Entries no union marker
  // points to hold whatever an earlier frame left there.
  GpuMemory<uint32_t> union_markers_size_device_;
  // LabelImage's scratch: each 2x2 block's roots within its tile, the
  // union-find forest joining the tiles, and the list of the tile-local roots
  // and its length.
  GpuMemory<uint32_t> label_tile_roots_device_;
  GpuMemory<uint32_t> label_forest_device_;
  GpuMemory<uint32_t> label_roots_device_;
  GpuMemory<uint32_t> label_num_roots_device_{1};

  // The points between blobs, in the order LabelImage found them.  LabelImage
  // writes each one's key, and BinBlobPairs replaces it with its blob pair's
  // slot in blob_pairs_device_ << 32 | its point_bits().
  GpuMemory<uint64_t> boundary_points_device_;
  GpuMemory<BlobPairTable> blob_pairs_device_{1};

  // Bounds per blob, one blob per ID.
  GpuMemory<MinMaxExtents> extents_device_;
  // Extents of all the blobs under consideration.
  GpuMemory<MinMaxExtents> selected_extents_device_;

  // Number of keys in selected_blobs_device_.  Only the GPU reads it during
  // Detect().
  GpuMemory<int> num_selected_blobs_device_{/* allocate 1 integer...*/ 1};

  // Compacted blobs which pass our threshold.
  GpuMemory<IndexPoint> selected_blobs_device_;
  // Which selected blobs each quad fit kernel handles.
  GpuMemory<BlobWorkList> blob_work_list_device_{1};
  // Each selected point's sorted point, line fit point, error, filtered
  // error, and peak.  The quad fits only use the first four for blobs too big
  // to keep in shared memory, and write all five for every blob with
  // keep_intermediates.
  GpuMemory<IndexPoint> sorted_selected_blobs_device_;
  // TODO(austin): Can we bound this better?  This is a lot of memory.
  GpuMemory<LineFitPoint> line_fit_points_device_;
  GpuMemory<double> errs_device_;
  GpuMemory<double> filtered_errs_device_;
  // Only allocated with keep_intermediates.
  std::optional<GpuMemory<Peak>> filtered_is_local_peak_device_;

  CameraMatrix camera_matrix_;
  DistCoeffs distortion_coefficients_;

  // The quad fit for each blob, and whether it is valid.  Mapped so the host
  // reads them where the GPU writes them.
  MappedHostMemory<FitQuad> fit_quads_host_{kMaxBlobs};
  MappedHostMemory<bool> fit_quad_valid_host_{kMaxBlobs};
  std::vector<QuadCorners> quad_corners_host_;

  std::unique_ptr<Threshold> threshold_;

  // Cumulative duration of april tag detection.
  std::chrono::nanoseconds execution_duration_{0};
  // Number of detections.
  size_t execution_count_ = 0;
  // True if this is the first detection.
  bool first_ = true;

  bool stage_timing_ = false;
  bool measure_gpu_time_ = false;
  std::vector<std::pair<std::string_view, float>> stage_times_ms_;
  float gpu_time_ms_ = std::numeric_limits<float>::quiet_NaN();
  float host_decode_time_ms_ = 0;
  bool last_frame_overflowed_ = false;

  // What the GPU reports about the frame, for the host to read after the last
  // wait in Detect().
  struct FrameStatus {
    // Nonzero if there were more than kMaxBlobs blob pairs.
    uint32_t overflow;
    // The number of blob pairs.
    uint32_t num_blob_pairs;
    // The number of points between blobs.
    uint32_t num_boundary_points;
  };
  MappedHostMemory<FrameStatus> frame_status_{1};

  // Cached quantities used for tag filtering.
  bool normal_border_ = false;
  bool reversed_border_ = false;
  int min_tag_width_ = 1000000;

  zarray_t *poly0_;
  zarray_t *poly1_;

  zarray_t *detections_ = nullptr;

  // Decodes the quads on the thread calling Detect() and its helpers.
  LocklessPool decode_pool_;
  // Where each decode thread's quad_decode_index() adds detections.
  std::vector<zarray_t *> decode_thread_detections_;
  // What each quad decoded to, one slot per tag family, in quad order.  Slots
  // which decoded nothing are nullptr.
  std::vector<apriltag_detection_t *> quad_detections_;

  const vision::ImageFormat image_format_;
};

}  // namespace frc::apriltag

#endif  // FRC_ORIN_APRILTAG_H_
