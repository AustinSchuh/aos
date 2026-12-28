#include "frc/orin/apriltag.h"

#include <vector>

#include "absl/flags/declare.h"
#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "third_party/apriltag/common/g2d.h"

#include "aos/time/time.h"
#include "frc/orin/labeling_allegretti_2019_BKE.h"
#include "frc/orin/threshold.h"

ABSL_FLAG(bool, use_neon, false, "Use NEON optimized threshold");
ABSL_DECLARE_FLAG(bool, sync);

namespace frc::apriltag {
namespace {

typedef std::chrono::duration<float, std::milli> float_milli;

}  // namespace

GpuDetector::GpuDetector(size_t width, size_t height,
                         apriltag_detector_t *tag_detector,
                         CameraMatrix camera_matrix,
                         DistCoeffs distortion_coefficients,
                         vision::ImageFormat image_format,
                         bool keep_intermediates)
    : width_(width),
      height_(height),
      tag_detector_(tag_detector),
      use_neon_(absl::GetFlag(FLAGS_use_neon)),
      keep_intermediates_(keep_intermediates),
      gray_image_host_(width * height),
      color_image_device_(BytesPerPixel(image_format) * width * height),
      gray_image_device_(width * height),
      union_markers_device_(width / 2 * height / 2),
      union_markers_size_device_(width / 2 * height / 2),
      label_tile_roots_device_(width / 4 * height / 4),
      label_forest_device_(width / 2 * height / 2),
      label_roots_device_(3 * label_tile_roots_device_.size()),
      // Up to 4 points for each pixel off the image's edge.
      boundary_points_device_((width / 2 - 2) * (height / 2 - 2) * 4),
      extents_device_(kMaxBlobs),
      selected_extents_device_(kMaxBlobs),
      selected_blobs_device_(boundary_points_device_.size()),
      sorted_selected_blobs_device_(selected_blobs_device_.size()),
      line_fit_points_device_(selected_blobs_device_.size()),
      errs_device_(line_fit_points_device_.size()),
      filtered_errs_device_(line_fit_points_device_.size()),
      filtered_is_local_peak_device_(line_fit_points_device_.size()),
      camera_matrix_(camera_matrix),
      distortion_coefficients_(distortion_coefficients),
      threshold_(use_neon_ ? MakeNeonThreshold(image_format, width, height)
                           : MakeThreshold(image_format, width, height)),
      decode_pool_(tag_detector->nthreads),
      image_format_(image_format) {
  quad_corners_host_.reserve(kMaxBlobs);

  ABSL_CHECK(width <= kMaxImageDimension && height <= kMaxImageDimension)
      << ": " << width << "x" << height
      << " image: width and height must be at most " << kMaxImageDimension
      << " for the line fit moments to fit";
  ABSL_CHECK_EQ(tag_detector_->quad_decimate, 2);
  ABSL_CHECK(!tag_detector_->qtp.deglitch);
  // The NEON threshold reads one byte per pixel from the host image.
  ABSL_CHECK(!use_neon_ || image_format == vision::ImageFormat::MONO8)
      << ": --use_neon only supports MONO8 images";

  const size_t decimated_size = width / 2 * height / 2;
  if (use_neon_) {
    decimated_image_mapped_.emplace(decimated_size);
    thresholded_image_mapped_.emplace(decimated_size);
    decimated_image_device_ = decimated_image_mapped_->device_ptr();
    thresholded_image_device_ = thresholded_image_mapped_->device_ptr();
  } else {
    decimated_image_gpu_.emplace(decimated_size);
    thresholded_image_gpu_.emplace(decimated_size);
    decimated_image_device_ = decimated_image_gpu_->get();
    thresholded_image_device_ = thresholded_image_gpu_->get();
  }
  // Every frame leaves the blob pair table empty for the next, with each
  // slot's minimums at their largest.
  char *blob_pairs = reinterpret_cast<char *>(blob_pairs_device_.get());
  CHECK_CUDA(
      cudaMemsetAsync(blob_pairs, 0, sizeof(BlobPairTable), stream_.get()));
  for (size_t offset :
       {offsetof(BlobPairTable, min_xs), offsetof(BlobPairTable, min_ys)}) {
    CHECK_CUDA(cudaMemsetAsync(blob_pairs + offset, 0xff,
                               sizeof(BlobPairTable::min_xs), stream_.get()));
  }
  // Every frame leaves LabelImage's list of roots empty for the next.
  CHECK_CUDA(cudaMemsetAsync(label_num_roots_device_.get(), 0, sizeof(uint32_t),
                             stream_.get()));
  // selected_extents_device_ starts out uninitialized, so the first frame
  // writes all of it.
  const uint32_t num_nonempty_selected_extents = kMaxBlobs;
  CHECK_CUDA(cudaMemcpyAsync(
      blob_pairs + offsetof(BlobPairTable, num_nonempty_selected_extents),
      &num_nonempty_selected_extents, sizeof(num_nonempty_selected_extents),
      cudaMemcpyHostToDevice, stream_.get()));
  CHECK_CUDA(cudaStreamSynchronize(stream_.get()));

  for (int i = 0; i < zarray_size(tag_detector_->tag_families); i++) {
    apriltag_family_t *family;
    zarray_get(tag_detector_->tag_families, i, &family);
    if (family->width_at_border < min_tag_width_) {
      min_tag_width_ = family->width_at_border;
    }
    normal_border_ |= !family->reversed_border;
    reversed_border_ |= family->reversed_border;
  }
  min_tag_width_ /= tag_detector_->quad_decimate;
  if (min_tag_width_ < 3) {
    min_tag_width_ = 3;
  }

  poly0_ = g2d_polygon_create_zeros(4);
  poly1_ = g2d_polygon_create_zeros(4);

  detections_ = zarray_create(sizeof(apriltag_detection_t *));
  zarray_ensure_capacity(detections_, kMaxBlobs);
  const int num_families = zarray_size(tag_detector_->tag_families);
  for (int i = 0; i < decode_pool_.threads(); ++i) {
    zarray_t *detections = zarray_create(sizeof(apriltag_detection_t *));
    zarray_ensure_capacity(detections, num_families);
    decode_thread_detections_.push_back(detections);
  }
  quad_detections_.reserve(kMaxBlobs * num_families);

  // Everything from labeling to the quad fit has the same shape every frame,
  // so capture it once, along with the GPU MONO8 threshold, which reads the
  // image address when it runs.  That fixes tag_detector_'s threshold and quad
  // parameters at their values now.  --sync synchronizes between kernels,
  // which a graph can't do.
  if (!absl::GetFlag(FLAGS_sync)) {
    frame_graph_thresholds_ =
        !use_neon_ && image_format_ == vision::ImageFormat::MONO8;
    frame_graph_.emplace(
        &stream_,
        [this]() {
          if (frame_graph_thresholds_) {
            threshold_->ThresholdAndDecimateIndirect(
                image_address_.device_ptr(), decimated_image_device_,
                thresholded_image_device_,
                tag_detector_->qtp.min_white_black_diff, &stream_);
          }
          EnqueueQuadFitting(/*record_stages=*/false, /*fork_big_blobs=*/true);
        },
        /*use_node_priority=*/true);
    // The big-blob sort's overlap with the small-blob sort rests on its
    // priority, and nothing else would notice it going missing.
    const std::vector<int> big_blob_priorities =
        BigBlobSortPriorities(*frame_graph_);
    ABSL_CHECK_EQ(big_blob_priorities.size(), 1u);
    ABSL_CHECK_EQ(big_blob_priorities[0], big_blob_priority_);
  }
}

GpuDetector::~GpuDetector() {
  for (int i = 0; i < zarray_size(detections_); ++i) {
    apriltag_detection_t *det;
    zarray_get(detections_, i, &det);
    apriltag_detection_destroy(det);
  }

  zarray_destroy(detections_);
  for (zarray_t *detections : decode_thread_detections_) {
    zarray_destroy(detections);
  }
  zarray_destroy(poly1_);
  zarray_destroy(poly0_);
}

std::vector<QuadBoundaryPoint> GpuDetector::CopyBoundaryPoints() const {
  // The pairs' keys are gone from the table, but not from their list.
  const std::vector<BlobPairTable> table = blob_pairs_device_.Copy();
  const uint64_t *pairs = table[0].pairs;
  std::vector<uint64_t> rep01s(BlobPairTable::kSlots, 0);
  for (size_t i = 0; i < std::min<size_t>(NumQuads(), kMaxBlobs); ++i) {
    rep01s[pairs[i] & (BlobPairTable::kSlots - 1)] =
        pairs[i] >> BlobPairTable::kSlotBits;
  }
  std::vector<QuadBoundaryPoint> result;
  for (const uint64_t point :
       boundary_points_device_.Copy(NumBoundaryPoints())) {
    QuadBoundaryPoint boundary_point;
    boundary_point.key =
        (rep01s[point >> 32] << QuadBoundaryPoint::kRepEndBit) |
        (point & 0xffffff);
    result.push_back(boundary_point);
  }
  return result;
}

void GpuDetector::Detect(const uint8_t *image, const uint8_t *image_device) {
  const aos::monotonic_clock::time_point start_time =
      aos::monotonic_clock::now();
  // Records event on stream if timing every stage.
  auto record_stage = [this](CudaEvent &event, CudaStream *stream) {
    if (stage_timing_) {
      event.Record(stream);
    }
  };

  // start_ begins the GPU time and the "Memcpy" stage.
  const bool record_start = measure_gpu_time_ || stage_timing_;
  const bool use_graph = frame_graph_.has_value() && !stage_timing_;

  // Threshold the image.
  float neon_threshold_ms = 0;
  if (use_neon_) {
    // We are being asked to do this on the CPU.  Use the CPU source image, and
    // write the results where the GPU can read them without a copy.
    const aos::monotonic_clock::time_point before_threshold =
        aos::monotonic_clock::now();
    threshold_->ThresholdAndDecimate(
        image, decimated_image_mapped_->mutable_host_span().data(),
        thresholded_image_mapped_->mutable_host_span().data(),
        tag_detector_->qtp.min_white_black_diff, &stream_);
    neon_threshold_ms =
        float_milli(aos::monotonic_clock::now() - before_threshold).count();

    if (record_start) {
      start_.Record(&stream_);
    }
    record_stage(after_image_memcpy_to_device_, &stream_);
  } else {
    if (record_start) {
      start_.Record(&stream_);
    }
    // If the image isn't already in device memory, copy it there and update the
    // pointer.
    if (image_device == nullptr) {
      color_image_device_.MemcpyAsyncFrom(image, &stream_);
      image_device = color_image_device_.get();
    }
    record_stage(after_image_memcpy_to_device_, &stream_);

    // Now, threshold on the GPU fully.
    if (image_format_ == vision::ImageFormat::MONO8) {
      // CameraImage.data is a flatbuffer [ubyte] vector, which flatbuffers
      // only aligns to 4 bytes.
      ABSL_CHECK_EQ(reinterpret_cast<uintptr_t>(image_device) % 4, 0u)
          << ": the MONO8 threshold loads the image 4 bytes at a time";
      *image_address_.mutable_host_ptr() = image_device;
      if (!(use_graph && frame_graph_thresholds_)) {
        threshold_->ThresholdAndDecimateIndirect(
            image_address_.device_ptr(), decimated_image_device_,
            thresholded_image_device_, tag_detector_->qtp.min_white_black_diff,
            &stream_);
      }
    } else {
      threshold_->ThresholdAndDecimate(
          image_device, decimated_image_device_, thresholded_image_device_,
          tag_detector_->qtp.min_white_black_diff, &stream_);
    }
  }

  record_stage(after_threshold_, &stream_);

  if (image_format_ != vision::ImageFormat::MONO8) {
    threshold_->ToGreyscale(image_device, gray_image_device_.get(), &stream_);
    gray_image_device_.MemcpyAsyncTo(&gray_image_host_, &stream_);
    gray_image_host_ptr_ = gray_image_host_.get();
  } else {
    gray_image_host_ptr_ = image;
  }

  record_stage(after_memcpy_gray_, &stream_);

  if (use_graph) {
    frame_graph_->Launch(&stream_);
  } else {
    EnqueueQuadFitting(stage_timing_, /*fork_big_blobs=*/false);
  }
  // The host reads the quads where FitQuads writes them, so this is Detect()'s
  // only wait on the GPU.
  after_quad_fit_.Record(&stream_);
  after_quad_fit_.Synchronize();

  // selected_extents_device_ and the other per-blob buffers only hold kMaxBlobs
  // blobs, so the GPU filtered every blob out of an overflowing frame.
  last_frame_overflowed_ = frame_status_.host_ptr()->overflow != 0;
  const uint32_t num_blob_pairs = frame_status_.host_ptr()->num_blob_pairs;
  if (last_frame_overflowed_) {
    ABSL_LOG_EVERY_N_SEC(ERROR, 1)
        << "Dropping a frame with " << num_blob_pairs
        << " or more blob pairs, more than " << kMaxBlobs;
  }

  const aos::monotonic_clock::time_point before_fit_quads =
      aos::monotonic_clock::now();
  UpdateFitQuads();
  AdjustPixelCenters();

  DecodeTags();

  const aos::monotonic_clock::time_point end_time = aos::monotonic_clock::now();

  // TODO(austin): Bring it back to the CPU and see how good we did.

  // Report out how long things took.

  ABSL_VLOG(1) << "Found " << frame_status_.host_ptr()->num_boundary_points
               << " items";
  ABSL_VLOG(1) << "Found compressed runs: " << num_blob_pairs;
  ABSL_VLOG(1) << "Fit " << quad_corners_host_.size() << " quads";
  host_decode_time_ms_ = float_milli(end_time - before_fit_quads).count();
  if (stage_timing_) {
    // Every event completed before after_quad_fit_, which the host already
    // waited on.
    stage_times_ms_.clear();
    if (use_neon_) {
      stage_times_ms_.emplace_back("NEON threshold (host)", neon_threshold_ms);
    }
    for (const Stage &stage : stages_) {
      stage_times_ms_.emplace_back(
          stage.name,
          float_milli(stage.end->ElapsedTime(*stage.begin)).count());
      ABSL_VLOG(1) << "    " << stage.name << " "
                   << stage_times_ms_.back().second << "ms";
    }
  }
  ABSL_VLOG(1) << "  FitQuads "
               << float_milli(end_time - before_fit_quads).count()
               << "ms on host";

  if (measure_gpu_time_) {
    const std::chrono::nanoseconds gpu_time =
        after_quad_fit_.ElapsedTime(start_);
    gpu_time_ms_ = float_milli(gpu_time).count();
    ABSL_VLOG(1) << "Overall " << gpu_time_ms_ << "ms, "
                 << float_milli(end_time - start_time).count() << "ms on host, "
                 << (1000.0 / gpu_time_ms_) << "hz";
    // Average.  Skip the first one as the kernel is warming up and is slower.
    if (!first_) {
      ++execution_count_;
      execution_duration_ += gpu_time;
      ABSL_VLOG(1)
          << "Average overall "
          << float_milli(execution_duration_ / execution_count_).count()
          << "ms, "
          << (1000.0 /
              float_milli(execution_duration_ / execution_count_).count())
          << "hz";
    }
    first_ = false;
  } else {
    gpu_time_ms_ = std::numeric_limits<float>::quiet_NaN();
  }
}

void GpuDetector::EnqueueQuadFitting(bool record_stages, bool fork_big_blobs) {
  // Records event on stream if timing every stage.
  auto record_stage = [record_stages](CudaEvent &event, CudaStream *stream) {
    if (record_stages) {
      event.Record(stream);
    }
  };

  //  Make sure we fit in our mask.
  ABSL_CHECK_LT(width_ * height_, static_cast<size_t>(1 << 22));

  // Unionfind the image, and find the points between blobs.
  LabelImage(ToDecimatedGpuImage(thresholded_image_device_),
             ToGpuImage(union_markers_size_device_),
             keep_intermediates_ ? union_markers_device_.get() : nullptr,
             LabelScratch{
                 .tile_roots = label_tile_roots_device_.get(),
                 .forest = label_forest_device_.get(),
                 .roots = label_roots_device_.get(),
                 .num_roots = label_num_roots_device_.get(),
             },
             boundary_points_device_.get(),
             &blob_pairs_device_.get()->num_points, stream_.get(),
             record_stages ? std::span<CudaEvent>(after_labeling_kernel_)
                           : std::span<CudaEvent>());
  MaybeCheckAndSynchronize("LabelImage");

  ABSL_CHECK((width_ % 8) == 0);
  ABSL_CHECK((height_ % 8) == 0);

  // TODO(austin): Tune for the global shutter camera.
  // 1280 -> 2 * 128 * 5
  // 720 -> 2 * 8 * 5 * 9

  // Longest april tag will be the full perimeter of the image.  Each point
  // results in 2 neighbor points, 1 straight, and one at 45 degrees.  But, we
  // are in decimated space here, and width_ and height_ are in full image
  // space.  And there are 2 sides to each rectangle...
  //
  // Aprilrobotics has a *3 instead of a *2 here since they have duplicated
  // points in their list at this stage.
  const apriltag_size_t max_april_tag_perimeter = 2 * (width_ + height_);
  // SortAndScanBigBlobs holds a whole blob in one block.
  ABSL_CHECK_LE(max_april_tag_perimeter, kMaxBlobPoints);

  // Sum them up by blob pair.
  BinBlobPairs(blob_pairs_device_.get(), boundary_points_device_.get(),
               &stream_);
  MaybeCheckAndSynchronize("BinBlobPairs");
  record_stage(after_bin_pairs_, &stream_);

  // Number the blob pairs in the order sorting their points by pair would put
  // them in, and write their extents in that order.
  RankBlobPairs(blob_pairs_device_.get(), extents_device_.get(), &stream_);
  MaybeCheckAndSynchronize("RankBlobPairs");
  record_stage(after_rank_pairs_, &stream_);

  // Pick the blobs worth fitting quads to by their extents and dot products,
  // and work out where their points go.
  BlobPairExtents(blob_pairs_device_.get(),
                  SelectBlobs(min_tag_width_, reversed_border_, normal_border_,
                              tag_detector_->qtp.min_cluster_pixels,
                              max_april_tag_perimeter),
                  extents_device_.get(), selected_extents_device_.get(),
                  num_selected_blobs_device_.get(),
                  &frame_status_.device_ptr()->overflow,
                  &frame_status_.device_ptr()->num_blob_pairs,
                  &frame_status_.device_ptr()->num_boundary_points, &stream_);
  MaybeCheckAndSynchronize("BlobPairExtents");
  record_stage(after_pair_extents_, &stream_);

  // Copy the selected blobs' points there.
  ScatterSelectedPoints(boundary_points_device_.get(), blob_pairs_device_.get(),
                        extents_device_.get(), selected_extents_device_.get(),
                        selected_blobs_device_.get(), &stream_);
  MaybeCheckAndSynchronize("ScatterSelectedPoints");
  record_stage(after_scatter_, &stream_);

  {
    // Sort each selected blob's points by angle around the blob, and prefix
    // sum their line fit points, in a block per blob.  Blobs are contiguous
    // and in blob order in selected_blobs_device_, so this matches a global
    // sort by (blob, angle, AngleTieKey()), and the host never needs the
    // number of selected points.
    ListBlobs(selected_extents_device_.get(), blob_work_list_device_.get(),
              &stream_);
    MaybeCheckAndSynchronize("ListBlobs");
    auto sort_small_blobs = [&]() {
      SortAndScanSmallBlobs(
          blob_work_list_device_.get(), selected_blobs_device_.get(),
          selected_extents_device_.get(), decimated_image_device_, width_ / 2,
          height_ / 2, sorted_selected_blobs_device_.get(),
          line_fit_points_device_.get(), &stream_);
      MaybeCheckAndSynchronize("SortAndScanSmallBlobs");
    };
    auto sort_big_blobs = [&](CudaStream *stream) {
      SortAndScanBigBlobs(
          blob_work_list_device_.get(), selected_blobs_device_.get(),
          selected_extents_device_.get(), decimated_image_device_, width_ / 2,
          height_ / 2, sorted_selected_blobs_device_.get(),
          line_fit_points_device_.get(), stream);
      MaybeCheckAndSynchronize("SortAndScanBigBlobs");
    };
    if (fork_big_blobs) {
      // Each big-blob block needs a whole SM's registers, so after the
      // small-blob sort, the few of them would leave most SMs idle.  On a
      // branch of its own, the big-blob sort overlaps the small-blob sort
      // instead, as long as its blocks are dispatched before the small-blob
      // blocks fill the SMs.  Its stream's priority sees to that, whatever
      // order the graph's ready kernels would otherwise go in.  The two sorts
      // write disjoint blobs, and FitLines, after the join, reads them first.
      fork_big_blobs_.Record(&stream_);
      big_blob_stream_.Wait(&fork_big_blobs_);
      sort_big_blobs(&big_blob_stream_);
      sort_small_blobs();
      join_big_blobs_.Record(&big_blob_stream_);
      stream_.Wait(&join_big_blobs_);
    } else {
      sort_small_blobs();
      record_stage(after_small_blob_sort_, &stream_);
      sort_big_blobs(&stream_);
    }
  }
  record_stage(after_big_blob_sort_, &stream_);

  FitLines(line_fit_points_device_.get(), num_selected_blobs_device_.get(),
           selected_extents_device_.get(), errs_device_.get(),
           filtered_errs_device_.get(), filtered_is_local_peak_device_.get(),
           &stream_);
  record_stage(after_line_filter_, &stream_);

  apriltag::FitQuads(
      filtered_is_local_peak_device_.get(), line_fit_points_device_.get(),
      selected_extents_device_.get(), kMaxBlobs, max_april_tag_perimeter,
      tag_detector_->qtp.max_nmaxima, tag_detector_->qtp.max_line_fit_mse,
      tag_detector_->qtp.cos_critical_rad, fit_quads_host_.device_ptr(),
      fit_quad_valid_host_.device_ptr(), &stream_);
  MaybeCheckAndSynchronize("FitQuads");
}

}  // namespace frc::apriltag
