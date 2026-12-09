#include <unistd.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cub/device/device_radix_sort.cuh>
#include <cuda/std/tuple>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <optional>
#include <random>
#include <span>
#include <string>
#include <tuple>
#include <unordered_map>

#include "absl/flags/declare.h"
#include "absl/flags/flag.h"
#include "absl/flags/reflection.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/log/absl_vlog_is_on.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_join.h"
#include "gtest/gtest.h"
#include "opencv2/calib3d.hpp"
#include "opencv2/highgui.hpp"
#include "opencv2/imgproc.hpp"
#include "third_party/apriltag/apriltag.h"
#include "third_party/apriltag/common/unionfind.h"
#include "third_party/apriltag/tag16h5.h"
#include "third_party/apriltag/tag36h11.h"

#include "aos/flatbuffer_merge.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/testing/path.h"
#include "aos/testing/random_seed.h"
#include "aos/time/time.h"
#include "frc/orin/apriltag.h"
#include "frc/orin/labeling_allegretti_2019_BKE.h"
#include "frc/vision/vision_generated.h"
#include "tools/cpp/runfiles/runfiles.h"

namespace numbers = std::numbers;

ABSL_FLAG(int32_t, pixel_border, 10,
          "Size of image border within which to reject detected corners");
ABSL_FLAG(double, min_decision_margin, 50.0,
          "Minimum decision margin (confidence) for an apriltag detection");

ABSL_FLAG(bool, debug, false, "If true, write debug images.");

ABSL_DECLARE_FLAG(int32_t, debug_blob_index);
ABSL_DECLARE_FLAG(bool, use_neon);

// Get access to the intermediates of aprilrobotics.
extern "C" {

image_u8_t *threshold(apriltag_detector_t *td, image_u8_t *im);
unionfind_t *connected_components(apriltag_detector_t *td, image_u8_t *threshim,
                                  int w, int h, int ts);

zarray_t *gradient_clusters(apriltag_detector_t *td, image_u8_t *threshim,
                            int w, int h, int ts, unionfind_t *uf);

struct pt {
  // Note: these represent 2*actual value.
  uint16_t x, y;
  int16_t gx, gy;

  float slope;
};

struct line_fit_pt {
  double Mx, My;
  double Mxx, Myy, Mxy;
  double W;  // total weight
};

struct line_fit_pt *compute_lfps(int sz, zarray_t *cluster, image_u8_t *im);

void fit_line(struct line_fit_pt *lfps, int sz, int i0, int i1,
              double *lineparm, double *err, double *mse);

int fit_quad(apriltag_detector_t *td, image_u8_t *im, zarray_t *cluster,
             struct quad *quad, int tag_width, bool normal_border,
             bool reversed_border);

}  // extern C

std::ostream &operator<<(std::ostream &os, const line_fit_pt &point) {
  os << "{Mx:" << std::setprecision(20) << point.Mx
     << ", My:" << std::setprecision(20) << point.My
     << ", Mxx:" << std::setprecision(20) << point.Mxx
     << ", Myy:" << std::setprecision(20) << point.Myy
     << ", Mxy:" << std::setprecision(20) << point.Mxy << ", W:" << point.W
     << "}";
  return os;
}

namespace frc::apriltag {
std::ostream &operator<<(std::ostream &os,
                         const frc::apriltag::LineFitPoint &point) {
  os << "{Mx:" << point.Mx / 2.0 << ", My:" << point.My / 2.0
     << ", Mxx:" << point.Mxx / 4.0 << ", Mxy:" << point.Mxy / 4.0
     << ", Myy:" << point.Myy / 4.0 << ", W:" << point.W << "}";
  return os;
}

}  // namespace frc::apriltag

// Converts a cv::Mat to an aprilrobotics image.
image_u8_t ToImageu8t(const cv::Mat &img) {
  return image_u8_t{
      .width = img.cols,
      .height = img.rows,
      .stride = img.cols,
      .buf = img.data,
  };
}

namespace frc::apriltag::testing {

// Checks that 2 images match.
void CheckImage(image_u8_t compare_im_one, image_u8_t compare_im_two,
                std::string_view label) {
  ABSL_CHECK_EQ(compare_im_one.width, compare_im_two.width);
  ABSL_CHECK_EQ(compare_im_one.height, compare_im_two.height);
  ssize_t p = 0;
  for (int j = 0; j < compare_im_one.height; ++j) {
    for (int i = 0; i < compare_im_one.width; ++i) {
      if (p < 0) {
        ABSL_LOG(INFO) << i << " " << j << ": "
                       << static_cast<int>(
                              compare_im_one.buf[j * compare_im_one.stride + i])
                       << " (address + " << j * compare_im_one.stride + i
                       << ") vs "
                       << static_cast<int>(
                              compare_im_two.buf[j * compare_im_two.stride + i])
                       << " (address + " << j * compare_im_two.stride + i
                       << ") for " << label;

        ++p;
      }

      ABSL_CHECK_EQ(compare_im_one.buf[j * compare_im_one.stride + i],
                    compare_im_two.buf[j * compare_im_two.stride + i])
          << "First Image Value "
          << (int)compare_im_one.buf[j * compare_im_one.stride + i] << " "
          << "Second Image Value "
          << (int)compare_im_two.buf[j * compare_im_two.stride + i] << " "
          << "At " << i << ", " << j << " for " << label;
    }
  }
}

// Stores info about a blob.
struct BlobInfo {
  size_t size;
  size_t min_x;
  size_t min_y;
  size_t max_x;
  size_t max_y;
  size_t april_robotics_id;
  size_t bounding_area() const { return (max_x - min_x) * (max_y - min_y); }
};

// Checks that the aprilrobotics and GPU code agree on the results of
// unionfinding.
std::map<uint32_t, BlobInfo> CheckUnionfind(unionfind_t *uf,
                                            cv::Mat union_markers,
                                            const uint32_t *union_markers_size,
                                            cv::Mat threshold) {
  const size_t width = union_markers.cols;
  const size_t height = union_markers.rows;
  std::map<uint32_t, uint32_t> id_remap;
  std::map<uint32_t, size_t> cuda_id_count;

  for (size_t y = 0; y < height; ++y) {
    for (size_t x = 0; x < width; ++x) {
      uint32_t v = unionfind_get_representative(uf, y * width + x);
      uint32_t v_remapped;
      {
        auto it = cuda_id_count.emplace(union_markers.ptr<uint32_t>(y)[x], 1);
        if (!it.second) {
          ++it.first->second;
        }
      }
      auto it = id_remap.find(v);
      if (it == id_remap.end()) {
        v_remapped = union_markers.ptr<uint32_t>(y)[x];
        id_remap.insert(std::make_pair(v, v_remapped));
      } else {
        v_remapped = it->second;
      }

      ABSL_CHECK_EQ(v_remapped, union_markers.ptr<uint32_t>(y)[x])
          << "At " << x << ", " << y;
    }
  }
  for (auto [key, value] : cuda_id_count) {
    ABSL_VLOG(2) << "Found " << key << " num times " << value;
  }
  ABSL_LOG(INFO) << "Found " << id_remap.size()
                 << " blob ids in aprilrobotics.";

  std::map<uint32_t, BlobInfo> blob_sizes;

  for (size_t y = 0; y < height; ++y) {
    for (size_t x = 0; x < width; ++x) {
      auto it = blob_sizes.emplace(
          union_markers.ptr<uint32_t>(y)[x],
          BlobInfo{
              .size = 1,
              .min_x = x,
              .min_y = y,
              .max_x = x,
              .max_y = y,
              .april_robotics_id =
                  unionfind_get_representative(uf, y * width + x),
          });
      if (!it.second) {
        BlobInfo *info = &(it.first->second);
        ++(info->size);
        ABSL_CHECK_EQ(info->april_robotics_id,
                      unionfind_get_representative(uf, y * width + x));
        info->min_x = std::min(info->min_x, x);
        info->max_x = std::max(info->max_x, x);
        info->min_y = std::min(info->min_y, y);
        info->max_y = std::max(info->max_y, y);
      }
    }
  }

  for (size_t y = 0; y < height; ++y) {
    for (size_t x = 0; x < width; ++x) {
      const uint32_t blob_id = union_markers.ptr<uint32_t>(y)[x];
      const BlobInfo &blob_info = blob_sizes[blob_id];
      if (threshold.at<uint8_t>(y, x) == 127) {
        ABSL_CHECK_EQ(0u, union_markers_size[blob_id])
            << " at (" << x << ", " << y << ") -> " << blob_id;
        continue;
      }

      if (blob_info.size >= 25u) {
        ABSL_CHECK_LE(25u, union_markers_size[blob_id])
            << " at (" << x << ", " << y << ") -> " << blob_id;
      } else {
        ABSL_CHECK_EQ(blob_info.size, union_markers_size[blob_id])
            << " at (" << x << ", " << y << ") -> " << blob_id;
      }
    }
  }

  ABSL_LOG(INFO) << "Union finding + stats passed.";

  return blob_sizes;
}

// Makes a tag detector.
apriltag_detector_t *MakeTagDetector(apriltag_family_t *tag_family) {
  apriltag_detector_t *tag_detector = apriltag_detector_create();

  apriltag_detector_add_family_bits(tag_detector, tag_family, 1);

  tag_detector->nthreads = 6;
  tag_detector->wp = workerpool_create(tag_detector->nthreads);
  tag_detector->qtp.min_white_black_diff = 5;
  tag_detector->debug = absl::GetFlag(FLAGS_debug);

  return tag_detector;
}

// TODO(max): Create a function which will take in the calibration data
CameraMatrix create_camera_matrix() {
  return CameraMatrix{
      1,
      1,
      1,
      1,
  };
}

DistCoeffs create_distortion_coefficients_five() {
  return DistCoeffs{0, 0, 0, 0, 0, 0, 0, 0, 5};
}

DistCoeffs create_distortion_coefficients_eight() {
  return DistCoeffs{0, 0, 0, 0, 0, 0, 0, 0, 8};
}

// The GPU functions the exact references below call, which the host can't
// reproduce bit for bit: clang's CUDA hypotf() takes an approximate square
// root (sqrt.approx.f32), and its atan2f() is not glibc's.
enum class GpuMathFunction : uint32_t { kHypotf, kAtan2f };

struct GpuMathCall {
  GpuMathFunction function;
  float a;
  float b;
};

__global__ void EvaluateGpuMathCalls(const GpuMathCall *calls, float *results,
                                     uint32_t num_calls) {
  const uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < num_calls) {
    const GpuMathCall call = calls[i];
    results[i] = call.function == GpuMathFunction::kHypotf
                     ? hypotf(call.a, call.b)
                     : atan2f(call.a, call.b);
  }
}

// Evaluates GpuMathFunctions on the GPU, a batch at a time, for references
// which do the rest of their math on the host.
class GpuMath {
 public:
  // Return the GPU's result, or 0 until Run() has evaluated the call.
  float Hypotf(float x, float y) {
    return Call(GpuMathFunction::kHypotf, x, y);
  }
  float Atan2f(float y, float x) {
    return Call(GpuMathFunction::kAtan2f, y, x);
  }

  // Returns reference(), once every call it makes has been evaluated.  It runs
  // again after each batch, so it must not have side effects.
  template <typename Reference>
  auto Run(Reference reference) {
    auto result = reference();
    while (EvaluateNewCalls()) {
      result = reference();
    }
    return result;
  }

 private:
  static uint64_t Key(float a, float b) {
    return static_cast<uint64_t>(std::bit_cast<uint32_t>(a)) << 32 |
           std::bit_cast<uint32_t>(b);
  }

  float Call(GpuMathFunction function, float a, float b) {
    const auto [it, inserted] =
        results_[static_cast<size_t>(function)].try_emplace(Key(a, b), 0.0f);
    if (inserted) {
      new_calls_.push_back(GpuMathCall{.function = function, .a = a, .b = b});
    }
    return it->second;
  }

  // Evaluates the calls made since the last batch, and returns whether there
  // were any.
  bool EvaluateNewCalls() {
    if (new_calls_.empty()) {
      return false;
    }
    GpuMemory<GpuMathCall> calls_device(new_calls_.size());
    GpuMemory<float> results_device(new_calls_.size());
    calls_device.MemcpyFrom(new_calls_.data());
    constexpr uint32_t kThreads = 256;
    EvaluateGpuMathCalls<<<(new_calls_.size() + kThreads - 1) / kThreads,
                           kThreads>>>(calls_device.get(), results_device.get(),
                                       new_calls_.size());
    CHECK_CUDA(cudaGetLastError());
    const std::vector<float> results = results_device.Copy();
    for (size_t i = 0; i < new_calls_.size(); ++i) {
      const GpuMathCall &call = new_calls_[i];
      results_[static_cast<size_t>(call.function)][Key(call.a, call.b)] =
          results[i];
    }
    new_calls_.clear();
    return true;
  }

  // By function, then by Key() of the arguments.
  std::array<std::unordered_map<uint64_t, float>, 2> results_;
  std::vector<GpuMathCall> new_calls_;
};

// Weighted moments of some points in half pixels: W sums their weights, Mx
// their weights times x, Mxy their weights times x y, and so on, and N counts
// them.
//
// int64_t has plenty of room for these sums: the biggest, Mxx of a blob at the
// detector's limits (kMaxBlobPoints, kMaxPointW and kMaxImageDimension), is
// about 2^43.  Products of two of them can need more.  The GPU keeps Mx, My,
// and W in 32 bits, where they fit too, so they always match these.
struct ReferenceMoments {
  int64_t Mx = 0;
  int64_t My = 0;
  int64_t Mxx = 0;
  int64_t Myy = 0;
  int64_t Mxy = 0;
  int64_t W = 0;
  int64_t N = 0;

  ReferenceMoments operator+(const ReferenceMoments &other) const {
    return ReferenceMoments{
        .Mx = Mx + other.Mx,
        .My = My + other.My,
        .Mxx = Mxx + other.Mxx,
        .Myy = Myy + other.Myy,
        .Mxy = Mxy + other.Mxy,
        .W = W + other.W,
        .N = N + other.N,
    };
  }
  ReferenceMoments operator-(const ReferenceMoments &other) const {
    return ReferenceMoments{
        .Mx = Mx - other.Mx,
        .My = My - other.My,
        .Mxx = Mxx - other.Mxx,
        .Myy = Myy - other.Myy,
        .Mxy = Mxy - other.Mxy,
        .W = W - other.W,
        .N = N - other.N,
    };
  }
  bool operator==(const ReferenceMoments &) const = default;
};

std::ostream &operator<<(std::ostream &os, const ReferenceMoments &moments) {
  return os << "{Mx:" << moments.Mx << ", My:" << moments.My
            << ", Mxx:" << moments.Mxx << ", Myy:" << moments.Myy
            << ", Mxy:" << moments.Mxy << ", W:" << moments.W
            << ", N:" << moments.N << "}";
}

// Returns a blob's sorted points' line fit points, the prefix sums of their
// moments, added up as aprilrobotics' compute_lfps() does.  Each point's weight
// comes from the decimated image's gradient at it.
std::vector<ReferenceMoments> ReferenceLineFitPoints(
    std::span<const IndexPoint> points, const cv::Mat &decimated,
    GpuMath &math) {
  std::vector<ReferenceMoments> result;
  result.reserve(points.size());
  ReferenceMoments sum;
  for (const IndexPoint point : points) {
    // Adjusted for the pixel center bias.
    const int64_t x = point.x() + 1;
    const int64_t y = point.y() + 1;
    const int ix = x / 2;
    const int iy = y / 2;
    int64_t W = 1;
    if (ix > 0 && ix + 1 < decimated.cols && iy > 0 &&
        iy + 1 < decimated.rows) {
      const int grad_x =
          decimated.at<uint8_t>(iy, ix + 1) - decimated.at<uint8_t>(iy, ix - 1);
      const int grad_y =
          decimated.at<uint8_t>(iy + 1, ix) - decimated.at<uint8_t>(iy - 1, ix);
      W = static_cast<int32_t>(math.Hypotf(grad_x, grad_y) + 1);
    }
    sum = sum + ReferenceMoments{
                    .Mx = W * x,
                    .My = W * y,
                    .Mxx = W * x * x,
                    .Myy = W * y * y,
                    .Mxy = W * x * y,
                    .W = W,
                    .N = 1,
                };
    result.push_back(sum);
  }
  return result;
}

// Returns the moments of a blob's points i0 to i1 from its line fit points,
// wrapping around the end of the blob when i0 > i1, as aprilrobotics'
// fit_line() does.
ReferenceMoments RangeMoments(std::span<const ReferenceMoments> line_fit_points,
                              uint32_t i0, uint32_t i1) {
  const ReferenceMoments before =
      i0 > 0 ? line_fit_points[i0 - 1] : ReferenceMoments{};
  if (i0 < i1) {
    return line_fit_points[i1] - before;
  }
  return line_fit_points.back() - before + line_fit_points[i1];
}

// A line fit to some moments, in the floats the GPU computes it in.
struct ReferenceLine {
  // The sum and the mean of the squared errors.
  float err;
  float mse;
  // The line's unit normal, if asked for.
  float normal[2];
};

// Returns FitLine()'s fit of a line to moments, whose error is also
// FitLineError()'s.  The integer math is exact.  Only the float operations
// follow the GPU's, since the fits are compared bit for bit.
ReferenceLine ReferenceFitLine(const ReferenceMoments &moments,
                               bool with_normal, GpuMath &math) {
  // The products can be over 2^63.  The GPU lets them wrap, since the
  // differences fit, but this has room for them.
  const __int128 Mx = moments.Mx;
  const __int128 My = moments.My;
  const __int128 W = moments.W;
  const __int128 Cxx = moments.Mxx * W - Mx * Mx;
  const __int128 Cxy = moments.Mxy * W - Mx * My;
  const __int128 Cyy = moments.Myy * W - My * My;
  const float hypot =
      math.Hypotf(static_cast<float>(Cxx - Cyy), static_cast<float>(2 * Cxy));
  // This rounds the exact 8 W^2 once, as the GPU must.
  const float eig_small =
      (static_cast<float>(Cxx + Cyy) - hypot) / static_cast<float>(8 * W * W);
  ReferenceLine line{
      .err = moments.N * eig_small, .mse = eig_small, .normal = {0, 0}};
  if (with_normal) {
    // The longer of two candidate normals.  The GPU contracts each sum of
    // squares into an fma.
    const float nx1 = static_cast<float>(Cxx - Cyy) - hypot;
    const float ny1 = static_cast<float>(2 * Cxy);
    const float nx2 = static_cast<float>(2 * Cxy);
    const float ny2 = static_cast<float>(Cyy - Cxx) - hypot;
    const bool first =
        std::fma(nx1, nx1, ny1 * ny1) > std::fma(ny2, ny2, nx2 * nx2);
    const float nx = first ? nx1 : nx2;
    const float ny = first ? ny1 : ny2;
    const float length = math.Hypotf(nx, ny);
    line.normal[0] = nx / length;
    line.normal[1] = ny / length;
  }
  return line;
}

// A blob's line fit errors, and their filtered errors.
struct ReferenceErrors {
  std::vector<double> errs;
  std::vector<double> filtered_errs;
};

// Returns FitBlobQuad()'s errors for a blob's line fit points.
ReferenceErrors ReferenceBlobErrors(
    std::span<const ReferenceMoments> line_fit_points, GpuMath &math) {
  const uint32_t count = line_fit_points.size();
  const uint32_t ksz = std::min<uint32_t>(20, count / 12);
  ReferenceErrors result;
  for (uint32_t i = 0; i < count; ++i) {
    // Fits the points within ksz of point i, wrapping around the blob.
    result.errs.push_back(
        ReferenceFitLine(
            RangeMoments(line_fit_points, (i + count - ksz) % count,
                         (i + ksz) % count),
            /*with_normal=*/false, math)
            .err);
  }
  constexpr size_t kFilterSize = FilterCoefficients().size();
  for (uint32_t i = 0; i < count; ++i) {
    // The GPU contracts each step into an fma.
    double filtered_error = 0;
    for (size_t j = 0; j < kFilterSize; ++j) {
      filtered_error =
          std::fma(result.errs[(i + j + count - kFilterSize / 2) % count],
                   FilterCoefficients()[j], filtered_error);
    }
    result.filtered_errs.push_back(filtered_error);
  }
  return result;
}

// Returns whether point i of a blob is a peak of its filtered errors.
bool IsPeak(std::span<const double> filtered_errs, size_t i) {
  const size_t count = filtered_errs.size();
  return filtered_errs[i] > filtered_errs[(i + count - 1) % count] &&
         filtered_errs[i] > filtered_errs[(i + 1) % count];
}

// Returns the point indices of the corners of the quad the GPU fits to a blob,
// or nullopt if it fits none.  As in aprilrobotics' fit_quad(), every
// combination of 4 of the best peaks is tried in order, and the first with the
// smallest error wins.  The best peaks are the first max_nmaxima in a stable
// sort by float -filtered error, which QuadFitTail()'s ranking must match.
std::optional<std::array<uint32_t, 4>> ReferenceQuadIndices(
    std::span<const ReferenceMoments> line_fit_points,
    std::span<const double> filtered_errs,
    const apriltag_quad_thresh_params &qtp, GpuMath &math) {
  const uint32_t count = line_fit_points.size();
  std::vector<std::pair<float, uint32_t>> peaks;
  for (uint32_t i = 0; i < count; ++i) {
    if (IsPeak(filtered_errs, i)) {
      peaks.emplace_back(static_cast<float>(-filtered_errs[i]), i);
    }
  }
  if (peaks.size() < 4) {
    return std::nullopt;
  }
  std::stable_sort(
      peaks.begin(), peaks.end(),
      [](const auto &a, const auto &b) { return a.first < b.first; });
  std::vector<uint32_t> maxima;
  for (size_t i = 0; i < std::min<size_t>(peaks.size(), qtp.max_nmaxima); ++i) {
    maxima.push_back(peaks[i].second);
  }
  std::sort(maxima.begin(), maxima.end());

  const auto fit = [&](uint32_t i0, uint32_t i1, bool with_normal) {
    return ReferenceFitLine(RangeMoments(line_fit_points, i0, i1), with_normal,
                            math);
  };
  const int nmaxima = maxima.size();
  double best_error = std::numeric_limits<double>::infinity();
  std::optional<std::array<uint32_t, 4>> best;
  for (int m0 = 0; m0 < nmaxima - 3; ++m0) {
    const uint32_t i0 = maxima[m0];
    for (int m1 = m0 + 1; m1 < nmaxima - 2; ++m1) {
      const uint32_t i1 = maxima[m1];
      const ReferenceLine line01 = fit(i0, i1, /*with_normal=*/true);
      if (line01.mse > qtp.max_line_fit_mse) {
        continue;
      }
      for (int m2 = m1 + 1; m2 < nmaxima - 1; ++m2) {
        const uint32_t i2 = maxima[m2];
        const ReferenceLine line12 = fit(i1, i2, /*with_normal=*/true);
        if (line12.mse > qtp.max_line_fit_mse) {
          continue;
        }
        const double dot =
            static_cast<double>(line01.normal[0]) * line12.normal[0] +
            static_cast<double>(line01.normal[1]) * line12.normal[1];
        if (std::abs(dot) > qtp.cos_critical_rad) {
          continue;
        }
        for (int m3 = m2 + 1; m3 < nmaxima; ++m3) {
          const uint32_t i3 = maxima[m3];
          const ReferenceLine line23 = fit(i2, i3, /*with_normal=*/false);
          if (line23.mse > qtp.max_line_fit_mse) {
            continue;
          }
          const ReferenceLine line30 = fit(i3, i0, /*with_normal=*/false);
          if (line30.mse > qtp.max_line_fit_mse) {
            continue;
          }
          const double error = static_cast<double>(line01.err) + line12.err +
                               line23.err + line30.err;
          if (error < best_error) {
            best_error = error;
            best = {i0, i1, i2, i3};
          }
        }
      }
    }
  }
  // The GPU's own test of the whole quad, with its float product.
  if (!best.has_value() ||
      !(best_error < qtp.max_line_fit_mse * static_cast<float>(count))) {
    return std::nullopt;
  }
  return best;
}

// How many of a frame's sorted points share an angle with the point before
// them.
struct AngleTies {
  // In blobs the rank sort orders, and in the bigger ones FixAngleTies()
  // orders.
  size_t rank_sorted = 0;
  size_t radix_sorted = 0;
  // Of those in the bigger blobs, how many start a warp's or a chunk's share
  // of FixAngleTies()' points.
  size_t warp_starts = 0;
  size_t chunk_starts = 0;
};

class CudaAprilTagDetector {
 public:
  CudaAprilTagDetector(
      size_t width, size_t height,
      apriltag_family_t *tag_family = tag16h5_create(),
      vision::ImageFormat image_format = vision::ImageFormat::YUYV422)
      : image_format_(image_format),
        tag_family_(tag_family),
        tag_detector_(MakeTagDetector(tag_family_)),
        gray_cuda_(cv::Size(width, height), CV_8UC1),
        decimated_cuda_(gray_cuda_.size() / 2, CV_8UC1),
        thresholded_cuda_(decimated_cuda_.size(), CV_8UC1),
        union_markers_(decimated_cuda_.size(), CV_32SC1),
        union_markers_size_(decimated_cuda_.size(), CV_32SC1),
        gpu_detector_(width, height, tag_detector_, create_camera_matrix(),
                      create_distortion_coefficients_five(), image_format,
                      /*keep_intermediates=*/true),
        width_(width),
        height_(height) {
    // Report out info about our GPU.
    {
      cudaDeviceProp prop;
      ABSL_CHECK_EQ(cudaGetDeviceProperties(&prop, 0), cudaSuccess);

      ABSL_LOG(INFO) << "Device: sm_" << prop.major << prop.minor;
#define DUMP(x) ABSL_LOG(INFO) << "" #x ": " << prop.x;
      DUMP(sharedMemPerBlock);
      DUMP(l2CacheSize);
      DUMP(maxThreadsPerBlock);
      DUMP(maxThreadsPerMultiProcessor);
      DUMP(memoryBusWidth);
      DUMP(multiProcessorCount);
      DUMP(maxBlocksPerMultiProcessor);
      DUMP(name);
      DUMP(warpSize);

#undef DUMP
    }

    // Pre-compute the border and width thresholds.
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
  }

  ~CudaAprilTagDetector() {
    if (aprilrobotics_detections_ != nullptr) {
      apriltag_detections_destroy(aprilrobotics_detections_);
    }
    apriltag_detector_destroy(tag_detector_);
    free(tag_family_);
  }

  // Detects tags on the GPU.  image_device, if not null, is the device address
  // of color_image's data.
  void DetectGPU(cv::Mat color_image, const uint8_t *image_device = nullptr) {
    ABSL_CHECK_EQ(color_image.size(), gray_cuda_.size());

    gpu_detector_.Detect(color_image.data, image_device);

    // A MONO8 image is its own gray image, so the GPU makes none.
    if (image_format_ != vision::ImageFormat::MONO8) {
      gpu_detector_.CopyGrayTo(gray_cuda_.data);
    }
    gpu_detector_.CopyDecimatedTo(decimated_cuda_.data);
    gpu_detector_.CopyThresholdedTo(thresholded_cuda_.data);

    gpu_detector_.CopyUnionMarkersTo(
        reinterpret_cast<uint32_t *>(union_markers_.data));
    gpu_detector_.CopyUnionMarkersSizeTo(
        reinterpret_cast<uint32_t *>(union_markers_size_.data));

    compressed_union_marker_pair_ = gpu_detector_.CopyBoundaryPoints();
    // The GPU sums up each blob pair's points without sorting them by pair,
    // so sort them here for the checks which go through the pairs in order.
    sorted_union_marker_pair_ = compressed_union_marker_pair_;
    std::stable_sort(sorted_union_marker_pair_.begin(),
                     sorted_union_marker_pair_.end(),
                     [](const QuadBoundaryPoint a, const QuadBoundaryPoint b) {
                       return a.rep01() < b.rep01();
                     });
    num_compressed_union_marker_pair_ = gpu_detector_.NumBoundaryPoints();
    extents_cuda_ = gpu_detector_.CopyExtents();
    selected_extents_cuda_ = gpu_detector_.CopySelectedExtents();
    selected_blobs_cuda_ = gpu_detector_.CopySelectedBlobs();
    sorted_selected_blobs_cuda_ = gpu_detector_.CopySortedSelectedBlobs();
    line_fit_points_cuda_ = gpu_detector_.CopyLineFitPoints();
    errors_device_ = gpu_detector_.CopyErrors();
    filtered_errors_device_ = gpu_detector_.CopyFilteredErrors();
    peaks_device_ = gpu_detector_.CopyPeaks();
    num_quads_ = gpu_detector_.NumQuads();

    fit_quads_ = gpu_detector_.FitQuads();
    fit_quads_cuda_ = gpu_detector_.CopyFitQuads();

    ABSL_LOG(INFO) << "num_compressed_union_marker_pair "
                   << sorted_union_marker_pair_.size();
  }

  // Detects tags on the CPU.
  void DetectCPU(cv::Mat color_image) {
    cv::Mat gray_image = ToGray(color_image);
    image_u8_t im = {
        .width = gray_image.cols,
        .height = gray_image.rows,
        .stride = gray_image.cols,
        .buf = gray_image.data,
    };

    ABSL_LOG(INFO) << "Starting CPU detect.";
    if (aprilrobotics_detections_ != nullptr) {
      apriltag_detections_destroy(aprilrobotics_detections_);
    }
    aprilrobotics_detections_ = apriltag_detector_detect(tag_detector_, &im);

    timeprofile_display(tag_detector_->tp);

    for (int i = 0; i < zarray_size(aprilrobotics_detections_); i++) {
      apriltag_detection_t *det;
      zarray_get(aprilrobotics_detections_, i, &det);

      if (det->decision_margin > absl::GetFlag(FLAGS_min_decision_margin)) {
        ABSL_LOG(INFO) << "Found tag number " << det->id
                       << " hamming: " << det->hamming
                       << " margin: " << det->decision_margin;
      }
    }
  }

  // Checks that the union finding algorithms agree.
  std::vector<QuadBoundaryPoint> CheckUnionMarkerPairs(
      const std::map<uint32_t, BlobInfo> &blob_sizes) const {
    std::vector<QuadBoundaryPoint> expected_union_marker_pair;

    const size_t width = thresholded_cuda_.cols;
    const size_t height = thresholded_cuda_.rows;

    expected_union_marker_pair.resize((width - 2) * (height - 2) * 4,
                                      QuadBoundaryPoint());

    ABSL_LOG(INFO) << "Width: " << width << ", Height " << height;

    auto ToIndex = [&](size_t x, size_t y) {
      return x - 1 + (y - 1) * (width - 2);
    };

    // The GPU finds points in no particular order.  Put each where a dense
    // array of 4 points per pixel has it, so every point is compared.
    std::vector<QuadBoundaryPoint> union_marker_pair(
        (width - 2) * (height - 2) * 4, QuadBoundaryPoint());
    for (const QuadBoundaryPoint point : compressed_union_marker_pair_) {
      ABSL_CHECK(point.nonzero());
      ABSL_CHECK_GE(point.base_x(), 1u);
      ABSL_CHECK_LT(point.base_x(), width - 1);
      ABSL_CHECK_GE(point.base_y(), 1u);
      ABSL_CHECK_LT(point.base_y(), height - 1);
      QuadBoundaryPoint &dense_point =
          union_marker_pair[ToIndex(point.base_x(), point.base_y()) +
                            point.dxy() * (width - 2) * (height - 2)];
      ABSL_CHECK(!dense_point.nonzero()) << ": found " << point << " twice";
      dense_point = point;
    }

    size_t wrong = 0;
    size_t right_nonzero = 0;

    for (size_t y = 1; y < height - 1; ++y) {
      for (size_t x = 1; x < width - 1; ++x) {
        const uint8_t v0 = thresholded_cuda_.at<uint8_t>(y, x);
        const uint64_t rep0 = union_markers_.ptr<uint32_t>(y)[x];
        const auto blob0 = blob_sizes.find(rep0)->second;

        size_t offset = 0;
        for (auto [dx, dy] : {std::pair<ssize_t, ssize_t>{1, 0},
                              std::pair<ssize_t, ssize_t>{1, 1},
                              std::pair<ssize_t, ssize_t>{0, 1},
                              std::pair<ssize_t, ssize_t>{-1, 1}}) {
          const uint8_t v1 = thresholded_cuda_.at<uint8_t>(y + dy, x + dx);
          const uint32_t rep1 = union_markers_.ptr<uint32_t>(y + dy)[x + dx];
          const auto blob1 = blob_sizes.find(rep1)->second;

          // OK, blob 1, 1 is special.  We only do it if blocks 2 and the blob
          // let of x won't be connected.
          //      ________
          //      | x | 0 |
          //  -------------
          //  | 3 | 2 | 1 |
          //  -------------
          //
          //  We are fine checking this all here since we verify that we agree
          //  with aprilrobotics at the end to make sure the overall logic
          //  matches.
          bool consider_blob = true;
          if (offset == 3) {
            const uint8_t v1_block_left =
                thresholded_cuda_.at<uint8_t>(y + 0, x - 1);
            const uint32_t rep1_block_left =
                union_markers_.ptr<uint32_t>(y + 0)[x - 1];
            const uint8_t v1_block_2 =
                thresholded_cuda_.at<uint8_t>(y + 1, x + 0);
            const uint32_t rep1_block_2 =
                union_markers_.ptr<uint32_t>(y + 1)[x + 0];
            if (v1_block_left != 127 && v1_block_2 != 127 &&
                (v1_block_left + v1_block_2) == 255 &&
                blob_sizes.find(rep1_block_left)->second.size >= 25 &&
                blob_sizes.find(rep1_block_2)->second.size >= 25 && x != 1) {
              consider_blob = false;
            }
          }

          QuadBoundaryPoint point;
          if (consider_blob && blob0.size >= 25 && blob1.size >= 25 &&
              v0 != 127) {
            if (v0 + v1 == 255) {
              if (rep0 < rep1) {
                point.set_rep1(rep1);
                point.set_rep0(rep0);
              } else {
                point.set_rep1(rep0);
                point.set_rep0(rep1);
              }
              point.set_base_xy(x, y);
              point.set_dxy(offset);
              point.set_black_to_white(v1 > v0);
            }
          }
          size_t index = ToIndex(x, y) + offset * (width - 2) * (height - 2);

          QuadBoundaryPoint actual = union_marker_pair[index];
          if (!point.near(actual)) {
            ABSL_CHECK_LT(wrong, 10u);
            ABSL_LOG(WARNING)
                << "point == actual (" << std::hex << point << ", " << actual
                << ") : Failed at (" << std::dec << x << ", " << y << ") + ("
                << dx << ", " << dy << "), v0: " << static_cast<int>(v0)
                << ", v1: " << static_cast<int>(v1) << ", rep0: " << std::hex
                << rep0 << " rep1: " << rep1 << " rep0 size: " << std::dec
                << blob0.size << " rep1 size: " << std::dec << blob1.size
                << " consider_blob " << consider_blob;
            ++wrong;
          } else if (point.nonzero()) {
            right_nonzero++;
            ABSL_VLOG(2) << "point == actual (" << std::hex << point << ", "
                         << actual << ") : Success at (" << std::dec << x
                         << ", " << y << ") + (" << dx << ", " << dy
                         << "), v0: " << static_cast<int>(v0)
                         << ", v1: " << static_cast<int>(v1)
                         << ", rep0: " << std::hex << rep0 << " rep1: " << rep1;
            point = actual;
          }
          expected_union_marker_pair[index] = point;

          ++offset;
        }
      }
    }
    ABSL_CHECK_EQ(wrong, 0u) << ", got " << right_nonzero << " right";

    for (size_t i = 0; i < expected_union_marker_pair.size(); ++i) {
      ABSL_CHECK_EQ(expected_union_marker_pair[i], union_marker_pair[i]);
    }

    return expected_union_marker_pair;
  }

  // Checks that the compressed marker pairs GPU algorithm agrees with a naive
  // CPU version.  Returns the expected points.
  std::vector<QuadBoundaryPoint> CheckCompressedUnionMarkerPairs(
      const std::vector<QuadBoundaryPoint> &expected_union_marker_pair,
      const std::vector<QuadBoundaryPoint> &compressed_union_marker_pair)
      const {
    std::vector<QuadBoundaryPoint> expected_compressed_union_marker_pair;
    {
      size_t nonzero_count = 0;
      for (const QuadBoundaryPoint x : expected_union_marker_pair) {
        if (x.nonzero()) {
          ++nonzero_count;
        }
      }
      // Rip out all the zeros.
      expected_compressed_union_marker_pair.reserve(nonzero_count);
      for (const QuadBoundaryPoint x : expected_union_marker_pair) {
        if (x.nonzero()) {
          expected_compressed_union_marker_pair.push_back(x);
        }
      }

      ABSL_CHECK_EQ(compressed_union_marker_pair.size(),
                    expected_compressed_union_marker_pair.size());
    }

    // Now, sort the points.
    std::sort(expected_compressed_union_marker_pair.begin(),
              expected_compressed_union_marker_pair.end(),
              [&](const QuadBoundaryPoint a, const QuadBoundaryPoint b) {
                if (a.rep01() != b.rep01()) {
                  return a.rep01() < b.rep01();
                }

                return a < b;
              });

    // The GPU finds points in no particular order, so compare them as sets.
    std::vector<QuadBoundaryPoint> points = compressed_union_marker_pair;
    std::sort(points.begin(), points.end());
    for (size_t i = 0; i < points.size(); ++i) {
      ABSL_CHECK_EQ(expected_compressed_union_marker_pair[i], points[i]);
    }

    return expected_compressed_union_marker_pair;
  }

  // Sorts the list of points by slope and blob ID.
  std::vector<QuadBoundaryPoint> SlopeSortPoints(
      std::vector<QuadBoundaryPoint> points) const {
    std::map<uint64_t, std::pair<float, float>> blob_centers;

    // The slope algorithm used by aprilrobotics.
    auto ComputeSlope = [&blob_centers](QuadBoundaryPoint pair) -> float {
      const int32_t x = pair.x();
      const int32_t y = pair.y();

      auto blob_center = blob_centers.find(pair.rep01());
      ABSL_CHECK(blob_center != blob_centers.end());

      const float cx = blob_center->second.first;
      const float cy = blob_center->second.second;

      float quadrants[2][2] = {{-1 * (2 << 15), 0}, {2 * (2 << 15), 2 << 15}};

      float dx = x - cx;
      float dy = y - cy;

      float quadrant = quadrants[dy > 0][dx > 0];
      if (dy < 0) {
        dy = -dy;
        dx = -dx;
      }

      if (dx < 0) {
        float tmp = dx;
        dx = dy;
        dy = -tmp;
      }

      return quadrant + dy / dx;
    };

    // The theta algorithm used by cuda.
    auto ComputeTheta = [&blob_centers](QuadBoundaryPoint pair) -> long double {
      const int32_t x = pair.x();
      const int32_t y = pair.y();

      auto blob_center = blob_centers.find(pair.rep01());
      ABSL_CHECK(blob_center != blob_centers.end());

      const float cx = blob_center->second.first;
      const float cy = blob_center->second.second;

      float dx = x - cx;
      float dy = y - cy;

      // make atan2 more accurate than cuda to correctly sort
      return atan2f64(dy, dx);
    };

    for (size_t i = 0; i < points.size();) {
      uint64_t first_rep01 = points[i].rep01();

      int min_x, min_y, max_x, max_y;
      min_x = max_x = points[i].x();
      min_y = max_y = points[i].y();

      size_t j = i;
      for (; j < points.size() && points[j].rep01() == first_rep01; ++j) {
        QuadBoundaryPoint pt = points[j];

        int x = pt.x();
        int y = pt.y();
        min_x = std::min(min_x, x);
        max_x = std::max(max_x, x);
        min_y = std::min(min_y, y);
        max_y = std::max(max_y, y);
      }

      const float cx = (max_x + min_x) * 0.5 + 0.05118;
      const float cy = (max_y + min_y) * 0.5 + -0.028581;

      blob_centers[first_rep01] = std::make_pair(cx, cy);
      i = j;
    }

    std::sort(points.begin(), points.end(),
              [&](const QuadBoundaryPoint a, const QuadBoundaryPoint b) {
                if (a.rep01() != b.rep01()) {
                  return a.rep01() < b.rep01();
                }

                const float slopea = ComputeSlope(a);
                const float slopeb = ComputeSlope(b);

                // Sigh, apparently the slope algorithm isn't great and
                // sometimes ends up with matching slopes.  In that case,
                // compute the actual angle to the X axis too and sort with it.
                //
                // Aprilrobotics ignores this case and ends up with an
                // indeterminate solution.  We don't, so we notice.
                if (slopea == slopeb) {
                  return ComputeTheta(a) < ComputeTheta(b);
                }
                return slopea < slopeb;
              });
    return points;
  }

  // Filters blobs using the the various size thresholds that aprilrobotics
  // uses.
  std::vector<std::vector<QuadBoundaryPoint>> FilterBlobs(
      std::vector<std::vector<QuadBoundaryPoint>> blobs) const {
    std::vector<std::vector<QuadBoundaryPoint>> result;
    const size_t max_april_tag_perimeter =
        std::min<size_t>(2 * (width_ + height_), kMaxBlobPoints);
    ABSL_LOG(ERROR) << "Max permiter test " << max_april_tag_perimeter;

    for (std::vector<QuadBoundaryPoint> &blob : blobs) {
      int min_x, min_y, max_x, max_y;
      min_x = max_x = blob[0].x();
      min_y = max_y = blob[0].y();

      for (const QuadBoundaryPoint pt : blob) {
        int x = pt.x();
        int y = pt.y();
        min_x = std::min(min_x, x);
        max_x = std::max(max_x, x);
        min_y = std::min(min_y, y);
        max_y = std::max(max_y, y);
      }

      float dot = 0;

      const float cx = (min_x + max_x) * 0.5 + 0.05118;
      const float cy = (min_y + max_y) * 0.5 - 0.028581;

      for (size_t j = 0; j < blob.size(); ++j) {
        dot += (static_cast<float>(blob[j].x()) - cx) * blob[j].gx() +
               (static_cast<float>(blob[j].y()) - cy) * blob[j].gy();
      }

      const bool quad_reversed_border = dot < 0;

      if (!reversed_border_ && quad_reversed_border) {
        continue;
      }
      if (!normal_border_ && !quad_reversed_border) {
        continue;
      }
      if ((max_x - min_x) * (max_y - min_y) < min_tag_width_) {
        continue;
      }
      if (blob.size() < 24) {
        continue;
      }
      if (blob.size() <
          static_cast<size_t>(tag_detector_->qtp.min_cluster_pixels)) {
        continue;
      }
      if (blob.size() > max_april_tag_perimeter) {
        continue;
      }

      result.emplace_back(std::move(blob));
    }

    return result;
  }

  // Produces sorted lists of clusters from AprilRobotics' intermediate
  // clusters.
  std::vector<std::vector<uint64_t>> AprilRoboticsPoints(
      image_u8_t *thresholded_im, unionfind_t *uf) const {
    zarray_t *clusters =
        gradient_clusters(tag_detector_, thresholded_im, thresholded_im->width,
                          thresholded_im->height, thresholded_im->stride, uf);

    std::vector<std::vector<uint64_t>> april_grouped_points;
    for (int i = 0; i < zarray_size(clusters); i++) {
      zarray_t *cluster;
      zarray_get(clusters, i, &cluster);

      uint16_t min_x = std::numeric_limits<uint16_t>::max();
      uint16_t max_x = 0;
      uint16_t min_y = std::numeric_limits<uint16_t>::max();
      uint16_t max_y = 0;
      std::vector<std::tuple<float, uint64_t>> pts;
      for (int j = 0; j < zarray_size(cluster); j++) {
        struct pt *p;
        zarray_get_volatile(cluster, j, &p);
        min_x = std::min(p->x, min_x);
        min_y = std::min(p->y, min_y);
        max_x = std::max(p->x, max_x);
        max_y = std::max(p->y, max_y);
      }

      // add some noise to (cx,cy) so that pixels get a more diverse set
      // of theta estimates. This will help us remove more points.
      // (Only helps a small amount. The actual noise values here don't
      // matter much at all, but we want them [-1, 1]. (XXX with
      // fixed-point, should range be bigger?)
      const float cx = (min_x + max_x) * 0.5 + 0.05118;
      const float cy = (min_y + max_y) * 0.5 + -0.028581;

      float quadrants[2][2] = {{-1 * (2 << 15), 0}, {2 * (2 << 15), 2 << 15}};

      for (int j = 0; j < zarray_size(cluster); j++) {
        struct pt *p;
        zarray_get_volatile(cluster, j, &p);

        float dx = p->x - cx;
        float dy = p->y - cy;

        float quadrant = quadrants[dy > 0][dx > 0];
        if (dy < 0) {
          dy = -dy;
          dx = -dx;
        }

        if (dx < 0) {
          float tmp = dx;
          dx = dy;
          dy = -tmp;
        }
        p->slope = quadrant + dy / dx;
        pts.push_back(std::make_pair(p->slope, p->x + p->y * width_));
      }

      // Slope sort doesn't always combine duplicates because of duplicate
      // slopes. Sort by point first, remove duplicates, then sort by slope.
      std::sort(
          pts.begin(), pts.end(),
          [](std::tuple<float, uint64_t> a, std::tuple<float, uint64_t> b) {
            return std::get<1>(a) < std::get<1>(b);
          });
      size_t before_size = pts.size();
      pts.erase(std::unique(pts.begin(), pts.end(),
                            [](std::tuple<float, uint64_t> a,
                               std::tuple<float, uint64_t> b) {
                              return std::get<1>(a) == std::get<1>(b);
                            }),
                pts.end());
      ABSL_CHECK_EQ(pts.size(), before_size);

      std::sort(
          pts.begin(), pts.end(),
          [](std::tuple<float, uint64_t> a, std::tuple<float, uint64_t> b) {
            return std::get<0>(a) < std::get<0>(b);
          });

      ABSL_VLOG(1) << "aprilrobotics points of " << pts.size() << " center ("
                   << cx << ", " << cy << ")";

      std::vector<uint64_t> transformed_points;
      transformed_points.reserve(pts.size());
      for (std::tuple<float, uint64_t> pt : pts) {
        ABSL_VLOG(1) << "    (" << std::get<1>(pt) % width_ << ", "
                     << std::get<1>(pt) / width_ << ") slope "
                     << std::get<0>(pt);
        transformed_points.push_back(std::get<1>(pt));
      }

      april_grouped_points.emplace_back(std::move(transformed_points));
    }

    // Now sort the groups of points into a reproducible result by sorting by
    // size and then smallest point first.
    std::sort(april_grouped_points.begin(), april_grouped_points.end(),
              [](auto &x, auto &y) {
                if (x.size() == y.size()) {
                  for (size_t j = 0; j < x.size(); ++j) {
                    if (x[j] == y[j]) {
                      continue;
                    }
                    return x[j] < y[j];
                  }
                  ABSL_LOG(FATAL) << "Equal";
                }
                return x.size() < y.size();
              });

    for (int i = 0; i < zarray_size(clusters); i++) {
      zarray_t *cluster;
      zarray_get(clusters, i, &cluster);
      zarray_destroy(cluster);
    }
    zarray_destroy(clusters);

    return april_grouped_points;
  }

  // Sorts point lists by size.  These points need to have an x() and y().
  template <typename T>
  std::vector<std::vector<T>> SortPointSizes(
      std::vector<std::vector<T>> in) const {
    std::sort(in.begin(), in.end(), [this](auto &a, auto &b) {
      if (a.size() == b.size()) {
        // Use point ID as the tie breaker.
        for (size_t j = 0; j < a.size(); ++j) {
          const uint32_t point_x = a[j].x() + a[j].y() * width_;
          const uint32_t point_y = b[j].x() + b[j].y() * width_;
          if (point_x == point_y) {
            continue;
          }
          return point_x < point_y;
        }
        ABSL_LOG(FATAL) << "Equal";
      }
      return a.size() < b.size();
    });

    return in;
  }

  // Sorts grouped points by size and point.
  std::vector<std::vector<QuadBoundaryPoint>> SortPoints(
      std::vector<std::vector<QuadBoundaryPoint>> in) const {
    for (std::vector<QuadBoundaryPoint> &grouped_points : in) {
      std::sort(grouped_points.begin(), grouped_points.end(),
                [this](const QuadBoundaryPoint &a, const QuadBoundaryPoint &b) {
                  return std::make_tuple(a.rep01(), a.x() + a.y() * width_) <
                         std::make_tuple(b.rep01(), b.x() + b.y() * width_);
                });
    }

    return SortPointSizes(std::move(in));
  }

  // Sorts outer points list by size and point.
  std::vector<std::vector<uint64_t>> SortAprilroboticsPointSizes(
      std::vector<std::vector<uint64_t>> april_grouped_points) const {
    std::sort(april_grouped_points.begin(), april_grouped_points.end(),
              [](auto &x, auto &y) {
                if (x.size() == y.size()) {
                  for (size_t j = 0; j < x.size(); ++j) {
                    if (x[j] == y[j]) {
                      continue;
                    }
                    return x[j] < y[j];
                  }
                  ABSL_LOG(FATAL) << "Equal";
                }
                return x.size() < y.size();
              });
    return april_grouped_points;
  }

  // Sorts points and points lists for Aprilrobotics by size and point id.
  std::vector<std::vector<uint64_t>> SortAprilroboticsPoints(
      std::vector<std::vector<uint64_t>> april_grouped_points) const {
    for (std::vector<uint64_t> &points : april_grouped_points) {
      std::sort(points.begin(), points.end());
    }
    return SortAprilroboticsPointSizes(april_grouped_points);
  }

  // Prints out a list of CUDA points.
  void PrintCudaPoints(
      const std::vector<std::vector<QuadBoundaryPoint>> &cuda_grouped_points,
      const std::map<uint32_t, BlobInfo> &blob_sizes) const {
    for (const std::vector<QuadBoundaryPoint> &points : cuda_grouped_points) {
      const uint32_t rep0 = points[0].rep0();
      const uint32_t rep1 = points[0].rep1();
      ABSL_VLOG(1) << "CUDA points of " << rep0 << "+" << rep1
                   << " aprilrobotics blob: "
                   << blob_sizes.find(rep0)->second.april_robotics_id << "+"
                   << blob_sizes.find(rep1)->second.april_robotics_id << " ("
                   << std::hex
                   << ((static_cast<uint64_t>(std::max(
                            blob_sizes.find(rep0)->second.april_robotics_id,
                            blob_sizes.find(rep1)->second.april_robotics_id))
                        << 32) |
                       std::min(
                           blob_sizes.find(rep0)->second.april_robotics_id,
                           blob_sizes.find(rep1)->second.april_robotics_id))
                   << std::dec << ") size " << points.size();
      for (const QuadBoundaryPoint point : points) {
        ABSL_VLOG(1) << "    (" << point.x() << ", " << point.y() << ")";
      }
    }

    ABSL_LOG(INFO) << "Found runs overall " << cuda_grouped_points.size();
  }

  // Groups marker pairs by runs of rep01().
  std::vector<std::vector<QuadBoundaryPoint>> CudaGroupedPoints(
      const std::vector<QuadBoundaryPoint> &compressed_union_marker_pairs)
      const {
    std::vector<std::vector<QuadBoundaryPoint>> cuda_grouped_points;
    cuda_grouped_points.emplace_back();

    QuadBoundaryPoint start = compressed_union_marker_pairs[0];
    for (size_t i = 0; i < compressed_union_marker_pairs.size(); ++i) {
      QuadBoundaryPoint current = compressed_union_marker_pairs[i];
      ABSL_CHECK_GE(current.rep01(), start.rep01())
          << " Failed on index " << i << " of "
          << compressed_union_marker_pairs.size();
      if ((start.rep01()) != (current.rep01())) {
        cuda_grouped_points.emplace_back(
            std::vector<QuadBoundaryPoint>{current});
      } else {
        cuda_grouped_points.back().emplace_back(current);
      }
      start = current;
    }

    return cuda_grouped_points;
  }

  // Groups marker pairs by runs of rep01().
  std::vector<std::vector<IndexPoint>> CudaGroupedPoints(
      const std::vector<IndexPoint> &compressed_cuda_points) const {
    std::vector<std::vector<IndexPoint>> cuda_grouped_points;
    cuda_grouped_points.emplace_back();

    IndexPoint start = compressed_cuda_points[0];
    for (size_t i = 0; i < compressed_cuda_points.size(); ++i) {
      IndexPoint current = compressed_cuda_points[i];
      ABSL_CHECK_GE(current.blob_index(), start.blob_index())
          << " Failed on index " << i << " of "
          << compressed_cuda_points.size();
      if ((start.blob_index()) != (current.blob_index())) {
        cuda_grouped_points.emplace_back(std::vector<IndexPoint>{current});
      } else {
        cuda_grouped_points.back().emplace_back(current);
      }
      start = current;
    }

    return cuda_grouped_points;
  }

  // Checks that both april robotics and Cuda agree on point grouping.  No
  // ordering is implied here, that is checked later.
  void CheckAprilRoboticsAndCudaContainSamePoints(
      const std::vector<std::vector<uint64_t>> &april_grouped_points,
      const std::vector<std::vector<QuadBoundaryPoint>> &cuda_grouped_points)
      const {
    const std::vector<std::vector<QuadBoundaryPoint>>
        cuda_point_sorted_grouped_points = SortPoints(cuda_grouped_points);
    const std::vector<std::vector<uint64_t>> april_sorted_grouped_points =
        SortAprilroboticsPoints(april_grouped_points);

    ABSL_CHECK_EQ(april_sorted_grouped_points.size(),
                  cuda_point_sorted_grouped_points.size());
    for (size_t i = 0; i < april_sorted_grouped_points.size(); ++i) {
      ABSL_CHECK_EQ(april_sorted_grouped_points[i].size(),
                    cuda_point_sorted_grouped_points[i].size());
      for (size_t j = 0; j < april_sorted_grouped_points[i].size(); ++j) {
        ABSL_CHECK_EQ(april_sorted_grouped_points[i][j],
                      cuda_point_sorted_grouped_points[i][j].x() +
                          cuda_point_sorted_grouped_points[i][j].y() * width_)
            << ": On list of size " << april_sorted_grouped_points[i].size()
            << ", failed on point " << j << "("
            << april_sorted_grouped_points[i][j] % width_ << ", "
            << april_sorted_grouped_points[i][j] / width_ << ") vs ("
            << cuda_point_sorted_grouped_points[i][j].x() << ", "
            << cuda_point_sorted_grouped_points[i][j].y() << ")";
      }
    }
  }

  // Tests that the extents and dot products match the cuda versions.  Returns
  // the number of selected blobs, and their points, without angles.
  std::pair<size_t, std::vector<IndexPoint>> CheckCudaExtents(
      const std::vector<std::vector<QuadBoundaryPoint>> &cuda_grouped_points,
      const std::vector<MinMaxExtents> &extents_cuda) const {
    std::vector<IndexPoint> selected_blobs;
    const size_t max_april_tag_perimeter =
        std::min<size_t>(2 * (width_ + height_), kMaxBlobPoints);
    size_t selected_quads = 0;
    {
      size_t i = 0;
      size_t starting_offset = 0;
      ABSL_CHECK_EQ(cuda_grouped_points.size(), extents_cuda.size());
      for (const std::vector<QuadBoundaryPoint> &points : cuda_grouped_points) {
        size_t min_x, min_y, max_x, max_y;
        min_x = max_x = points[0].x();
        min_y = max_y = points[0].y();

        for (const QuadBoundaryPoint pt : points) {
          size_t x = pt.x();
          size_t y = pt.y();
          min_x = std::min(min_x, x);
          max_x = std::max(max_x, x);
          min_y = std::min(min_y, y);
          max_y = std::max(max_y, y);
        }

        const MinMaxExtents extents = extents_cuda[i];
        ABSL_CHECK_EQ(extents.min_x, min_x);
        ABSL_CHECK_EQ(extents.max_x, max_x);
        ABSL_CHECK_EQ(extents.min_y, min_y);
        ABSL_CHECK_EQ(extents.max_y, max_y);
        ABSL_CHECK_EQ(extents.count, points.size());
        ABSL_CHECK_EQ(extents.starting_offset, starting_offset)
            << " for index " << i;

        // The GPU appends points in a different order every run, so the sums
        // are integers, which don't depend on it.
        int64_t gx_sum = 0;
        int64_t gy_sum = 0;
        int64_t pxgx_plus_pygy_sum = 0;
        for (const QuadBoundaryPoint pt : points) {
          gx_sum += pt.gx();
          gy_sum += pt.gy();
          pxgx_plus_pygy_sum += static_cast<int64_t>(pt.x()) * pt.gx() +
                                static_cast<int64_t>(pt.y()) * pt.gy();
        }
        ABSL_CHECK_EQ(extents.gx_sum, gx_sum) << " for index " << i;
        ABSL_CHECK_EQ(extents.gy_sum, gy_sum) << " for index " << i;
        ABSL_CHECK_EQ(extents.pxgx_plus_pygy_sum, pxgx_plus_pygy_sum)
            << " for index " << i;

        // sum((x - cx) * gx + (y - cy) * gy), without rounding the center.
        const double cx = (min_x + max_x) * 0.5 + 0.05118;
        const double cy = (min_y + max_y) * 0.5 - 0.028581;
        const double dot = pxgx_plus_pygy_sum - cx * gx_sum - cy * gy_sum;

        bool good_blob_size =
            points.size() >= 24 && points.size() <= max_april_tag_perimeter &&
            points.size() >=
                static_cast<size_t>(tag_detector_->qtp.min_cluster_pixels) &&
            static_cast<int>((max_x - min_x) * (max_y - min_y)) >=
                min_tag_width_;

        // Test that the summed dot product is right.
        ABSL_CHECK_LT(std::abs(extents.dot() - dot) / std::abs(dot), 1e-2)
            << ": for point " << i << ", cuda -> " << extents.dot()
            << ", C++ -> " << dot;

        const bool quad_reversed_border = dot < 0;

        ABSL_VLOG(1) << "For point " << i << ", cuda -> " << extents.dot()
                     << ", C++ -> " << dot << " size " << points.size()
                     << " border "
                     << (!(!reversed_border_ && quad_reversed_border) &&
                         !(!normal_border_ && !quad_reversed_border))
                     << " area: "
                     << (extents.max_x - extents.min_x) *
                            (extents.max_y - extents.min_y)
                     << " min_area: " << min_tag_width_;

        if (good_blob_size && !(!reversed_border_ && quad_reversed_border) &&
            !(!normal_border_ && !quad_reversed_border)) {
          ++selected_quads;
          for (size_t j = 0; j < points.size(); ++j) {
            selected_blobs.emplace_back(i, points[j].point_bits());
          }
        }

        starting_offset += points.size();
        ++i;
      }
    }
    return std::make_pair(selected_quads, selected_blobs);
  }

  // Tests that the filtered points lists are sorted by key.
  void CheckFilteredCudaPoints(
      const std::vector<IndexPoint> &selected_blobs,
      const std::vector<IndexPoint> &selected_blobs_cuda) const {
    ABSL_CHECK_EQ(selected_blobs.size(), selected_blobs_cuda.size());
    for (size_t i = 0;
         i < std::min(selected_blobs.size(), selected_blobs_cuda.size()); ++i) {
      ABSL_VLOG(1) << "Got blob[" << i << "] -> " << selected_blobs[i] << " vs "
                   << selected_blobs_cuda[i];
      ABSL_CHECK_EQ(selected_blobs[i].blob_index(),
                    selected_blobs_cuda[i].blob_index());
    }
  }

  // Checks each per-blob step from ScatterSelectedPoints to the quad fits
  // exactly against host references.  CheckSortedFilteredCudaPoints(),
  // CheckErrors(), and CheckQuads() compare with aprilrobotics, which computes
  // in double and orders points with the same angle differently, so they let
  // small differences through, and with them a wrong but repeatable result.
  // selected_blobs holds the selected blobs' points, without angles.  Returns
  // the ties in angle the frame had for the sorts to order.
  AngleTies CheckQuadFitsExactly(std::vector<IndexPoint> selected_blobs) const {
    GpuMath math;

    // ScatterSelectedPoints gives each blob its points, with the angles
    // AddTheta() gives them, in no particular order.  Keys sort by blob first.
    selected_blobs = math.Run([&]() {
      std::vector<IndexPoint> result = selected_blobs;
      for (IndexPoint &point : result) {
        const MinMaxExtents &extents = extents_cuda_[point.blob_index()];
        const float theta =
            (math.Atan2f(point.y() - extents.cy(), point.x() - extents.cx()) +
             numbers::pi) *
            8e6;
        point.set_theta(std::max<long long int>(0, llrintf(theta)));
      }
      return result;
    });
    const auto by_key = [](IndexPoint a, IndexPoint b) {
      return a.key < b.key;
    };
    std::sort(selected_blobs.begin(), selected_blobs.end(), by_key);
    std::vector<IndexPoint> scattered = selected_blobs_cuda_;
    std::sort(scattered.begin(), scattered.end(), by_key);
    ABSL_CHECK_EQ(scattered.size(), selected_blobs.size());
    for (size_t i = 0; i < scattered.size(); ++i) {
      ABSL_CHECK_EQ(scattered[i].key, selected_blobs[i].key)
          << ": selected point " << i << " by key is " << scattered[i]
          << ", expected " << selected_blobs[i];
    }

    // The quad fits sort each blob's points by angle, and points with the
    // same angle by AngleTieKey(): by dxy, then base_y, then base_x.
    std::vector<IndexPoint> sorted = selected_blobs_cuda_;
    std::stable_sort(sorted.begin(), sorted.end(),
                     [](IndexPoint a, IndexPoint b) {
                       return std::make_tuple(a.blob_index(), a.theta(),
                                              a.dxy(), a.base_y(), a.base_x()) <
                              std::make_tuple(b.blob_index(), b.theta(),
                                              b.dxy(), b.base_y(), b.base_x());
                     });
    ABSL_CHECK_EQ(sorted_selected_blobs_cuda_.size(), sorted.size());
    for (size_t i = 0; i < sorted.size(); ++i) {
      ABSL_CHECK_EQ(sorted_selected_blobs_cuda_[i].key, sorted[i].key)
          << ": sorted point " << i << " is " << sorted_selected_blobs_cuda_[i]
          << ", expected " << sorted[i];
    }

    // The rest goes blob by blob, from each one's sorted points.
    struct Blob {
      uint32_t index;
      size_t offset;
      std::span<const IndexPoint> points;
    };
    std::vector<Blob> blobs;
    AngleTies ties;
    for (size_t start = 0; start < sorted.size();) {
      size_t end = start + 1;
      while (end < sorted.size() &&
             sorted[end].blob_index() == sorted[start].blob_index()) {
        ++end;
      }
      // The quad fits rank sort blobs of up to 256 points.  FixAngleTies()
      // takes the rest a block of 256 threads at a time, or of 512 for those
      // of over 2048 points.
      const size_t count = end - start;
      const size_t chunk = count > 2048 ? 512 : 256;
      for (size_t i = 1; i < count; ++i) {
        if (sorted[start + i].theta() != sorted[start + i - 1].theta()) {
          continue;
        }
        if (count <= 256) {
          ++ties.rank_sorted;
          continue;
        }
        ++ties.radix_sorted;
        ties.warp_starts += i % 32 == 0;
        ties.chunk_starts += i % chunk == 0;
      }
      blobs.push_back(Blob{
          .index = sorted[start].blob_index(),
          .offset = start,
          .points =
              std::span<const IndexPoint>(sorted).subspan(start, end - start),
      });
      start = end;
    }

    const std::vector<std::vector<ReferenceMoments>> line_fit_points =
        math.Run([&]() {
          std::vector<std::vector<ReferenceMoments>> result;
          for (const Blob &blob : blobs) {
            result.push_back(
                ReferenceLineFitPoints(blob.points, decimated_cuda_, math));
          }
          return result;
        });
    for (size_t b = 0; b < blobs.size(); ++b) {
      for (size_t i = 0; i < blobs[b].points.size(); ++i) {
        const LineFitPoint &point = line_fit_points_cuda_[blobs[b].offset + i];
        const ReferenceMoments actual{
            .Mx = point.Mx,
            .My = point.My,
            .Mxx = point.Mxx,
            .Myy = point.Myy,
            .Mxy = point.Mxy,
            .W = point.W,
            .N = static_cast<int64_t>(i + 1),
        };
        ABSL_CHECK(actual == line_fit_points[b][i] &&
                   point.blob_index == blobs[b].index)
            << ": line fit point " << i << " of blob " << blobs[b].index
            << " is " << actual << " of blob " << point.blob_index
            << ", expected " << line_fit_points[b][i];
      }
    }

    const std::vector<ReferenceErrors> errors = math.Run([&]() {
      std::vector<ReferenceErrors> result;
      for (const std::vector<ReferenceMoments> &points : line_fit_points) {
        result.push_back(ReferenceBlobErrors(points, math));
      }
      return result;
    });
    for (size_t b = 0; b < blobs.size(); ++b) {
      const ReferenceErrors &expected = errors[b];
      // Every error goes first, since each filtered error reads the errors on
      // both sides of it.
      for (size_t i = 0; i < blobs[b].points.size(); ++i) {
        const size_t position = blobs[b].offset + i;
        ABSL_CHECK_EQ(std::bit_cast<uint64_t>(errors_device_[position]),
                      std::bit_cast<uint64_t>(expected.errs[i]))
            << std::setprecision(17) << ": error " << i << " of blob "
            << blobs[b].index << " is " << errors_device_[position]
            << ", expected " << expected.errs[i];
      }
      for (size_t i = 0; i < blobs[b].points.size(); ++i) {
        const size_t position = blobs[b].offset + i;
        ABSL_CHECK_EQ(
            std::bit_cast<uint64_t>(filtered_errors_device_[position]),
            std::bit_cast<uint64_t>(expected.filtered_errs[i]))
            << std::setprecision(17) << ": filtered error " << i << " of blob "
            << blobs[b].index << " is " << filtered_errors_device_[position]
            << ", expected " << expected.filtered_errs[i];
        const Peak &peak = peaks_device_[position];
        const float peak_error = static_cast<float>(-expected.filtered_errs[i]);
        const uint16_t peak_blob_index = IsPeak(expected.filtered_errs, i)
                                             ? blobs[b].index
                                             : Peak::kNoPeak();
        ABSL_CHECK(std::bit_cast<uint32_t>(peak.error) ==
                       std::bit_cast<uint32_t>(peak_error) &&
                   peak.filtered_point_index == position &&
                   peak.blob_index == peak_blob_index)
            << std::setprecision(9) << ": peak " << i << " of blob "
            << blobs[b].index << " is {" << peak.error << ", "
            << peak.filtered_point_index << ", " << peak.blob_index
            << "}, expected {" << peak_error << ", " << position << ", "
            << peak_blob_index << "}";
      }
    }

    const std::vector<std::optional<std::array<uint32_t, 4>>> quads =
        math.Run([&]() {
          std::vector<std::optional<std::array<uint32_t, 4>>> result;
          for (size_t b = 0; b < blobs.size(); ++b) {
            result.push_back(ReferenceQuadIndices(line_fit_points[b],
                                                  errors[b].filtered_errs,
                                                  tag_detector_->qtp, math));
          }
          return result;
        });
    // fit_quads_cuda_ has the valid quads, in blob order.
    size_t num_quads = 0;
    for (size_t b = 0; b < blobs.size(); ++b) {
      const bool has_quad =
          num_quads < fit_quads_cuda_.size() &&
          fit_quads_cuda_[num_quads].blob_index == blobs[b].index;
      ABSL_CHECK_EQ(has_quad, quads[b].has_value())
          << ": for the quad of blob " << blobs[b].index;
      if (!has_quad) {
        continue;
      }
      const FitQuad &quad = fit_quads_cuda_[num_quads++];
      const std::array<uint32_t, 4> &indices = *quads[b];
      ABSL_CHECK(std::equal(indices.begin(), indices.end(), quad.indices))
          << ": the quad of blob " << blobs[b].index << " has corners "
          << absl::StrJoin(quad.indices, ", ") << ", expected "
          << absl::StrJoin(indices, ", ");
      for (int c = 0; c < 4; ++c) {
        const LineFitMoments &moments = quad.moments[c];
        const ReferenceMoments actual{
            .Mx = moments.Mx,
            .My = moments.My,
            .Mxx = moments.Mxx,
            .Myy = moments.Myy,
            .Mxy = moments.Mxy,
            .W = moments.W,
            .N = moments.N,
        };
        const ReferenceMoments expected =
            RangeMoments(line_fit_points[b], indices[c], indices[(c + 1) % 4]);
        ABSL_CHECK(actual == expected)
            << ": side " << c << " of the quad of blob " << blobs[b].index
            << " is " << actual << ", expected " << expected;
      }
    }
    ABSL_CHECK_EQ(num_quads, fit_quads_cuda_.size())
        << ": quads for blobs with no points";
    ABSL_LOG(INFO) << "Checked " << sorted.size() << " points in "
                   << blobs.size() << " blobs and " << num_quads
                   << " quads exactly.  Points sharing an angle with the one "
                      "before: "
                   << ties.rank_sorted << " rank sorted, " << ties.radix_sorted
                   << " radix sorted, of which " << ties.warp_starts
                   << " start a warp's points and " << ties.chunk_starts
                   << " a chunk's.";
    return ties;
  }

  // CheckQuadFitsExactly() on its own, for images too unlike a real frame to
  // compare with aprilrobotics.
  AngleTies CheckQuadFitsExactly() const {
    const std::vector<IndexPoint> selected_blobs =
        CheckCudaExtents(CudaGroupedPoints(sorted_union_marker_pair_),
                         extents_cuda_)
            .second;
    CheckFilteredCudaPoints(selected_blobs, selected_blobs_cuda_);
    return CheckQuadFitsExactly(selected_blobs);
  }

  // Tests that the cuda sorted point list matches C++.
  void CheckSortedFilteredCudaPoints(
      const std::vector<std::vector<QuadBoundaryPoint>>
          &slope_sorted_expected_grouped_points,
      size_t selected_quads, const std::vector<IndexPoint> &selected_blobs,
      const std::vector<IndexPoint> &sorted_selected_blobs_cuda) const {
    ABSL_CHECK_EQ(selected_blobs.size(), sorted_selected_blobs_cuda.size());
    const std::vector<std::vector<IndexPoint>> cuda_grouped_points =
        CudaGroupedPoints(sorted_selected_blobs_cuda);

    ABSL_CHECK_EQ(cuda_grouped_points.size(), selected_quads);
    ABSL_CHECK_EQ(slope_sorted_expected_grouped_points.size(), selected_quads);

    size_t missmatched_points = 0;
    for (size_t i = 0; i < cuda_grouped_points.size(); ++i) {
      const std::vector<IndexPoint> &cuda_grouped_blob = cuda_grouped_points[i];
      const std::vector<QuadBoundaryPoint> &slope_sorted_points =
          slope_sorted_expected_grouped_points[i];

      ABSL_CHECK_EQ(cuda_grouped_blob.size(), slope_sorted_points.size());
      if (ABSL_VLOG_IS_ON(1) && cuda_grouped_blob[0].blob_index() == 160) {
        for (size_t j = 0; j < cuda_grouped_points[i].size(); ++j) {
          ABSL_LOG(INFO) << "For blob " << cuda_grouped_blob[0].blob_index()
                         << ", got " << cuda_grouped_blob[j] << " ("
                         << cuda_grouped_blob[j].x() << ", "
                         << cuda_grouped_blob[j].y() << ") expected "
                         << slope_sorted_points[j] << " ("
                         << slope_sorted_points[j].x() << ", "
                         << slope_sorted_points[j].y() << ")";
        }
      }

      size_t missmatched_runs = 0;

      // recalculates the theta to be used in the following check
      std::map<uint64_t, std::pair<float, float>> blob_centers;
      auto ComputeTheta =
          [&blob_centers](QuadBoundaryPoint pair) -> long double {
        const int32_t x = pair.x();
        const int32_t y = pair.y();

        auto blob_center = blob_centers.find(pair.rep01());
        ABSL_CHECK(blob_center != blob_centers.end());

        const float cx = blob_center->second.first;
        const float cy = blob_center->second.second;

        float dx = x - cx;
        float dy = y - cy;

        return atan2f64(dy, dx);
      };

      // refinds blob centers
      for (size_t i = 0; i < slope_sorted_points.size();) {
        uint64_t first_rep01 = slope_sorted_points[i].rep01();

        int min_x, min_y, max_x, max_y;
        min_x = max_x = slope_sorted_points[i].x();
        min_y = max_y = slope_sorted_points[i].y();

        size_t j = i;
        for (; j < slope_sorted_points.size() &&
               slope_sorted_points[j].rep01() == first_rep01;
             ++j) {
          QuadBoundaryPoint pt = slope_sorted_points[j];

          int x = pt.x();
          int y = pt.y();
          min_x = std::min(min_x, x);
          max_x = std::max(max_x, x);
          min_y = std::min(min_y, y);
          max_y = std::max(max_y, y);
        }

        const float cx = (max_x + min_x) * 0.5 + 0.05118;
        const float cy = (max_y + min_y) * 0.5 + -0.028581;

        blob_centers[first_rep01] = std::make_pair(cx, cy);
        i = j;
      }

      for (size_t j = 0; j < cuda_grouped_points[i].size(); ++j) {
        if (cuda_grouped_blob[j].x() != slope_sorted_points[j].x() ||
            cuda_grouped_blob[j].y() != slope_sorted_points[j].y()) {
          size_t allowable_swapped_indices = 1;
          long double max_allowed_imprecision = 3e-7;
          // search through indixes j - a to j + a to see if they're swapped
          // also only doesn't count if the precision needed to differentiate is
          // less than max_allowed_imprecision
          bool is_allowable = false;
          const size_t k_begin = j >= allowable_swapped_indices
                                     ? j - allowable_swapped_indices
                                     : 0;
          const size_t k_end = std::min(j + allowable_swapped_indices + 1,
                                        slope_sorted_points.size());
          for (size_t k = k_begin; k < k_end; k++) {
            if (cuda_grouped_blob[j].x() == slope_sorted_points[k].x() &&
                cuda_grouped_blob[j].y() == slope_sorted_points[k].y() &&
                abs(ComputeTheta(slope_sorted_points[k]) -
                    ComputeTheta(slope_sorted_points[j])) <
                    max_allowed_imprecision) {
              is_allowable = true;
            }
          }
          if (is_allowable) {
            continue;
          }
          ++missmatched_points;
          ++missmatched_runs;
          // We shouldn't see a lot of points in a row which don't match.
          ABSL_VLOG(0) << "Missmatched point in blob "
                       << cuda_grouped_blob[0].blob_index() << ", point " << j
                       << " (" << cuda_grouped_blob[j].x() << ", "
                       << cuda_grouped_blob[j].y() << "), theta "
                       << cuda_grouped_blob[j].theta() << " vs ("
                       << slope_sorted_points[j].x() << ", "
                       << slope_sorted_points[j].y() << "), in size "
                       << cuda_grouped_points[i].size();
          ABSL_CHECK_LE(missmatched_runs, 4u);
        } else {
          missmatched_runs = 0;
        }
      }
    }

    // Or a lot of points overall.  The slope algo has duplicate points, and
    // is occasionally wrong.
    ABSL_CHECK_LE(missmatched_points, 25u);
  }

  void CheckCudaFilteredExtents(
      const std::vector<MinMaxExtents> &selected_extents_cuda,
      const std::vector<IndexPoint> &sorted_selected_blobs_cuda) {
    size_t start = 0;
    size_t sorted_point_index = 0;
    for (size_t i = 0; i < selected_extents_cuda.size(); ++i) {
      ABSL_VLOG(1) << "Extent " << i << " started at "
                   << selected_extents_cuda[i].starting_offset << " with count "
                   << selected_extents_cuda[i].count;
      ABSL_CHECK_EQ(selected_extents_cuda[i].starting_offset, start)
          << " for extent " << i;
      size_t found_blobs = 0;
      ABSL_CHECK_EQ(selected_extents_cuda[i].starting_offset,
                    sorted_point_index);
      while (sorted_point_index < sorted_selected_blobs_cuda.size() &&
             sorted_selected_blobs_cuda[sorted_point_index].blob_index() == i) {
        ++found_blobs;
        ++sorted_point_index;
      }
      ABSL_CHECK_EQ(found_blobs, selected_extents_cuda[i].count);
      start += selected_extents_cuda[i].count;
    }
  }

  void CheckErrors(const std::vector<IndexPoint> &sorted_selected_blobs_cuda,
                   const std::vector<LineFitPoint> &line_fit_points_cuda,
                   const std::vector<double> &errors_device,
                   const std::vector<double> &filtered_errors_device,
                   const std::vector<Peak> &peaks_device) {
    std::vector<std::vector<IndexPoint>> grouped_points =
        CudaGroupedPoints(sorted_selected_blobs_cuda);
    image_u8_t quad_im = ToImageu8t(decimated_cuda_);
    size_t accumulated_size = 0u;
    size_t blob_index = 0u;
    size_t bad_errors = 0u;
    size_t summed_cuda_pts = 0;
    for (const std::vector<IndexPoint> &group : grouped_points) {
      std::vector<double> errs;
      errs.resize(group.size(), 0.0);
      const size_t ksz = std::min<size_t>(20u, group.size() / 12);

      zarray_t *cluster = zarray_create(sizeof(struct pt));

      for (size_t i = 0; i < group.size(); i++) {
        pt p{
            .x = static_cast<uint16_t>(group[i].x()),
            .y = static_cast<uint16_t>(group[i].y()),
            .gx = 0,
            .gy = 0,
            .slope = 0.0,
        };
        zarray_add(cluster, &p);
      }

      ABSL_CHECK_EQ(static_cast<size_t>(zarray_size(cluster)), group.size());

      struct line_fit_pt *lfps = compute_lfps(group.size(), cluster, &quad_im);

      ABSL_VLOG(1) << "Inspecting blob of size " << group.size()
                   << " global start " << accumulated_size;
      for (size_t i = 0; i < group.size(); i++) {
        if (group[i].blob_index() ==
            (size_t)absl::GetFlag(FLAGS_debug_blob_index)) {
          ABSL_LOG(INFO) << "For idx " << i << " global "
                         << accumulated_size + i << "(" << group[i].x() << ", "
                         << group[i].y() << "), cuda: "
                         << line_fit_points_cuda[accumulated_size + i]
                         << " aprilrobotics " << lfps[i];
        }
        ABSL_CHECK_EQ(line_fit_points_cuda[accumulated_size + i].Mx / 2.0,
                      lfps[i].Mx)
            << ": for blob index " << group[i].blob_index();
        ABSL_CHECK_EQ(line_fit_points_cuda[accumulated_size + i].My / 2.0,
                      lfps[i].My)
            << ": for blob index " << group[i].blob_index();
        ABSL_CHECK_EQ(line_fit_points_cuda[accumulated_size + i].Mxx / 4.0,
                      lfps[i].Mxx)
            << ": for blob index " << group[i].blob_index();
        ABSL_CHECK_EQ(line_fit_points_cuda[accumulated_size + i].Mxy / 4.0,
                      lfps[i].Mxy)
            << ": for blob index " << group[i].blob_index();
        ABSL_CHECK_EQ(line_fit_points_cuda[accumulated_size + i].Myy / 4.0,
                      lfps[i].Myy)
            << ": for blob index " << group[i].blob_index();
        ABSL_CHECK_EQ(line_fit_points_cuda[accumulated_size + i].W, lfps[i].W)
            << ": for blob index " << group[i].blob_index();
      }

      for (size_t i = 0; i < group.size(); i++) {
        if (group[i].blob_index() ==
            (size_t)absl::GetFlag(FLAGS_debug_blob_index)) {
          ABSL_LOG(INFO) << "  Cuda error[" << i << "] -> "
                         << errors_device[accumulated_size + i] << ", filtered "
                         << filtered_errors_device[i + accumulated_size];
        }
      }

      for (size_t i = 0; i < group.size(); i++) {
        const size_t i0 = (i + group.size() - ksz) % group.size();
        const size_t i1 = (i + ksz) % group.size();
        const size_t gi0 = accumulated_size + i0;
        const size_t gi1 = accumulated_size + i1;

        fit_line(lfps, group.size(), i0, i1, NULL, &errs[i], NULL);

        if (std::abs(errs[i] - errors_device[accumulated_size + i]) >=
            0.001 * std::max<double>(1.0, errs[i])) {
          ABSL_VLOG(1) << "i0   aprilrobotics " << lfps[i0];
          ABSL_VLOG(1) << "i0            cuda " << line_fit_points_cuda[gi0];
          ABSL_VLOG(1) << " dMx: "
                       << (lfps[i0].Mx * 2 - line_fit_points_cuda[gi0].Mx);
          ABSL_VLOG(1) << " dMy: "
                       << (lfps[i0].My * 2 - line_fit_points_cuda[gi0].My);
          ABSL_VLOG(1) << " dMxx: "
                       << (lfps[i0].Mxx * 4 - line_fit_points_cuda[gi0].Mxx);
          ABSL_VLOG(1) << " dMxy: "
                       << (lfps[i0].Mxy * 4 - line_fit_points_cuda[gi0].Mxy);
          ABSL_VLOG(1) << " dMyy: "
                       << (lfps[i0].Myy * 4 - line_fit_points_cuda[gi0].Myy);
          ABSL_VLOG(1) << " dW: " << (lfps[i0].W - line_fit_points_cuda[gi0].W);
          ABSL_VLOG(1) << "i1   aprilrobotics " << lfps[i1];
          ABSL_VLOG(1) << "i1            cuda " << line_fit_points_cuda[gi1];
          ABSL_VLOG(1) << " dMx: "
                       << (lfps[i1].Mx * 2 - line_fit_points_cuda[gi1].Mx);
          ABSL_VLOG(1) << " dMy: "
                       << (lfps[i1].My * 2 - line_fit_points_cuda[gi1].My);
          ABSL_VLOG(1) << " dMxx: "
                       << (lfps[i1].Mxx * 4 - line_fit_points_cuda[gi1].Mxx);
          ABSL_VLOG(1) << " dMxy: "
                       << (lfps[i1].Mxy * 4 - line_fit_points_cuda[gi1].Mxy);
          ABSL_VLOG(1) << " dMyy: "
                       << (lfps[i1].Myy * 4 - line_fit_points_cuda[gi1].Myy);
          ABSL_VLOG(1) << " dW: " << (lfps[i1].W - line_fit_points_cuda[gi1].W);
          ABSL_VLOG(1) << "derror: " << errs[i] << " - "
                       << errors_device[accumulated_size + i] << " = "
                       << errs[i] - errors_device[accumulated_size + i];

          ++bad_errors;
        }
      }

      std::vector<float> filter_coefficients;
      {
        // Stolen directly from aprilrobotics to test.

        double sigma = 1;  // was 3

        // cutoff = exp(-j*j/(2*sigma*sigma));
        // log(cutoff) = -j*j / (2*sigma*sigma)
        // log(cutoff)*2*sigma*sigma = -j*j;

        // how big a filter should we use? We make our kernel big
        // enough such that we represent any values larger than
        // 'cutoff'.

        // XXX Tunable (though not super useful to change)
        double cutoff = 0.05;
        int fsz = sqrt(-log(cutoff) * 2 * sigma * sigma) + 1;
        fsz = 2 * fsz + 1;

        // For default values of cutoff = 0.05, sigma = 3,
        // we have fsz = 17.

        for (int i = 0; i < fsz; i++) {
          int j = i - fsz / 2;
          filter_coefficients.push_back(exp(-j * j / (2 * sigma * sigma)));
          ABSL_CHECK_EQ(filter_coefficients[i], FilterCoefficients()[i]);
        }
      }

      std::vector<double> filtered_errors;
      filtered_errors.resize(group.size(), 0.0);

      for (size_t i = 0; i < group.size(); i++) {
        double accumulated_cuda = 0;
        double accumulated = 0;
        for (int filter_coefficient_index = 0;
             filter_coefficient_index <
             static_cast<int>(filter_coefficients.size());
             filter_coefficient_index++) {
          const double e =
              errs[(i + filter_coefficient_index -
                    filter_coefficients.size() / 2 + group.size()) %
                   group.size()];
          accumulated += e * filter_coefficients[filter_coefficient_index];

          const double e_cuda =
              errors_device[(i + filter_coefficient_index -
                             filter_coefficients.size() / 2 + group.size()) %
                                group.size() +
                            accumulated_size];
          accumulated_cuda +=
              e_cuda * filter_coefficients[filter_coefficient_index];
        }
        filtered_errors[i] = accumulated;

        // Make sure the filter math works.  This can be a lot tighter since the
        // error calc appears to be less accurate.
        ABSL_CHECK_LT(std::abs(accumulated_cuda -
                               filtered_errors_device[accumulated_size + i]),
                      1e-3)
            << " Failed to match error at blob " << blob_index << " index " << i
            << " global index " << accumulated_size + i
            << " for a blob of size " << group.size() << " expected "
            << filtered_errors[i] << " got "
            << filtered_errors_device[accumulated_size + i];

        // Make sure it hasn't walked too far off from the actual error.
        /*
        ABSL_CHECK_LT(std::abs(filtered_errors[i] -
                          filtered_errors_device[accumulated_size + i]),
                 1e-1)
            << " Failed to match error at blob " << blob_index << " index " << i
            << " global index " << accumulated_size + i
            << " for a blob of size " << group.size() << " expected "
            << filtered_errors[i] << " got "
            << filtered_errors_device[accumulated_size + i];
            */
      }

      // Now, check the peaks.
      size_t num_peaks_cuda = 0;
      size_t num_peaks_april = 0;
      for (size_t i = 0; i < group.size(); i++) {
        double before_aprilrobotics =
            filtered_errors[(i + group.size() - 1) % group.size()];
        double after_aprilrobotics = filtered_errors[(i + 1) % group.size()];
        double us_aprilrobotics = filtered_errors[i];

        double before_cuda =
            filtered_errors_device[(i + group.size() - 1) % group.size() +
                                   accumulated_size];
        double after_cuda =
            filtered_errors_device[(i + 1) % group.size() + accumulated_size];
        double us_cuda = filtered_errors_device[i + accumulated_size];

        const bool is_peak_aprilrobotics =
            us_aprilrobotics > before_aprilrobotics &&
            us_aprilrobotics > after_aprilrobotics;
        const bool is_peak_cuda = us_cuda > before_cuda && us_cuda > after_cuda;

        if (is_peak_aprilrobotics) {
          ++num_peaks_april;
        }
        // We don't agree...  But it is on little stupid stuff.
        /*ABSL_CHECK_EQ(is_peak_aprilrobotics, peaks_device[accumulated_size +
           i])
            << " Failed to match peak at blob " << blob_index << " index " << i
            << " global index " << accumulated_size + i
            << " for a blob of size " << group.size() << " compared "
            << before_aprilrobotics << " vs " << us_aprilrobotics << " vs "
            << after_aprilrobotics;*/
        ABSL_CHECK_EQ(
            is_peak_cuda,
            peaks_device[accumulated_size + i].blob_index != Peak::kNoPeak())
            << " Failed to match peak at blob " << blob_index << " index " << i
            << " global index " << accumulated_size + i
            << " for a blob of size " << group.size() << " compared "
            << before_cuda << " vs " << us_cuda << " vs " << after_cuda;
        ABSL_CHECK_EQ(peaks_device[accumulated_size + i].filtered_point_index,
                      accumulated_size + i);
        ABSL_CHECK_LE(peaks_device[accumulated_size + i].error,
                      -filtered_errors_device[accumulated_size + i] + 1e-3);
        ABSL_CHECK_GE(peaks_device[accumulated_size + i].error,
                      -filtered_errors_device[accumulated_size + i] - 1e-3);
        if (is_peak_cuda) {
          ABSL_CHECK_EQ(peaks_device[accumulated_size + i].blob_index,
                        group[0].blob_index())
              << " Failed to match peak at blob " << blob_index << " index "
              << i << " global index " << accumulated_size + i
              << " for a blob of size " << group.size() << " compared "
              << before_cuda << " vs " << us_cuda << " vs " << after_cuda;
        }
        if (is_peak_cuda) {
          ++num_peaks_cuda;
          ++summed_cuda_pts;
        }
      }

      (void)num_peaks_cuda;
      (void)num_peaks_april;
      // ABSL_CHECK_EQ(num_peaks_cuda, num_peaks_april);

      zarray_destroy(cluster);
      free(lfps);
      accumulated_size += group.size();
      ++blob_index;
    }
    ABSL_LOG(INFO) << "Overall, found " << summed_cuda_pts << " peaks with "
                   << bad_errors << " bad errors.";
    // ABSL_CHECK_LT(bad_errors, 60u);
  }

  // Orders the clusters reported by AprilRobotics to match the inbound cuda
  // cluster order.
  zarray_t *OrderAprilroboticsLikeCuda(
      image_u8_t *thresholded_im, unionfind_t *uf,
      const std::vector<std::vector<QuadBoundaryPoint>> &cuda_grouped_points)
      const {
    // Step 1, label both the cuda and april robotics points with their original
    // index. Step 2, sort both, retaining the indices. Step 3, reorder the
    // april robotics points to match the cuda points using the indices.
    zarray_t *clusters =
        gradient_clusters(tag_detector_, thresholded_im, thresholded_im->width,
                          thresholded_im->height, thresholded_im->stride, uf);

    // Reorder a copy of april robotics clusters to our format.
    struct AprilClusterIndexPair {
      size_t index;
      std::vector<uint64_t> points;
    };
    std::vector<AprilClusterIndexPair> april_points;

    for (int i = 0; i < zarray_size(clusters); i++) {
      zarray_t *cluster;
      zarray_get(clusters, i, &cluster);

      AprilClusterIndexPair points;
      points.index = i;

      for (int j = 0; j < zarray_size(cluster); j++) {
        struct pt *p;
        zarray_get_volatile(cluster, j, &p);

        points.points.push_back(p->x + p->y * width_);
      }

      std::sort(points.points.begin(), points.points.end());
      points.points.erase(
          std::unique(points.points.begin(), points.points.end()),
          points.points.end());
      april_points.emplace_back(std::move(points));
    }

    // And sort the blobs now.
    std::sort(april_points.begin(), april_points.end(), [](auto &x, auto &y) {
      if (x.points.size() == y.points.size()) {
        for (size_t j = 0; j < x.points.size(); ++j) {
          if (x.points[j] == y.points[j]) {
            continue;
          }
          return x.points[j] < y.points[j];
        }
        ABSL_LOG(FATAL) << "Equal";
      }
      return x.points.size() < y.points.size();
    });

    struct CudaClusterIndexPair {
      size_t index;
      std::vector<QuadBoundaryPoint> points;
    };

    // Do the same for CUDA.
    std::vector<CudaClusterIndexPair> cuda_points;
    for (size_t i = 0; i < cuda_grouped_points.size(); ++i) {
      CudaClusterIndexPair points;
      points.points = cuda_grouped_points[i];
      points.index = i;

      std::sort(points.points.begin(), points.points.end(),
                [this](const QuadBoundaryPoint &a, const QuadBoundaryPoint &b) {
                  ABSL_CHECK_EQ(a.rep01(), b.rep01());
                  return a.x() + a.y() * width_ < b.x() + b.y() * width_;
                });
      cuda_points.emplace_back(std::move(points));
    }

    // And sort the blobs.
    std::sort(cuda_points.begin(), cuda_points.end(), [this](auto &x, auto &y) {
      if (x.points.size() == y.points.size()) {
        for (size_t j = 0; j < x.points.size(); ++j) {
          if (x.points[j].x() + x.points[j].y() * width_ ==
              y.points[j].x() + y.points[j].y() * width_) {
            continue;
          }
          return x.points[j].x() + x.points[j].y() * width_ <
                 y.points[j].x() + y.points[j].y() * width_;
        }
        ABSL_LOG(FATAL) << "Equal";
      }
      return x.points.size() < y.points.size();
    });

    // OK, we now have the cuda points in the same order as the aprilrobotics
    // points.  First ABSL_CHECK that they match, just in case...
    std::vector<zarray_t *> sorted_result;
    sorted_result.resize(cuda_points.size());

    ABSL_CHECK_EQ(april_points.size(), cuda_points.size());
    for (size_t i = 0; i < april_points.size(); ++i) {
      ABSL_CHECK_EQ(april_points[i].points.size(),
                    cuda_points[i].points.size());
      for (size_t j = 0; j < april_points[i].points.size(); ++j) {
        ABSL_CHECK_EQ(april_points[i].points[j],
                      cuda_points[i].points[j].x() +
                          cuda_points[i].points[j].y() * width_)
            << ": " << i << " " << j;
      }

      // And, while we are iterating, make a vector with the clusters in the
      // right order.
      zarray_t *cluster;
      zarray_get(clusters, april_points[i].index, &cluster);
      sorted_result[cuda_points[i].index] = cluster;
    }

    // Finally, put it back in the clusters.
    for (size_t i = 0; i < april_points.size(); ++i) {
      zarray_set(clusters, i, &sorted_result[i], nullptr);
    }

    return clusters;
  }

  void CheckQuads(const zarray_t *clusters,
                  std::vector<IndexPoint> sorted_selected_blobs_cuda,
                  const std::vector<QuadCorners> &fit_quads) {
    std::vector<std::vector<IndexPoint>> sorted_blobs;
    for (auto blob : CudaGroupedPoints(sorted_selected_blobs_cuda)) {
      while (blob[0].blob_index() > sorted_blobs.size()) {
        sorted_blobs.emplace_back();
      }
      sorted_blobs.emplace_back(std::move(blob));
    }

    image_u8_t quad_im = ToImageu8t(decimated_cuda_);

    std::vector<bool> aprilrobotics_valid;
    std::vector<struct quad> aprilrobotics_quad;
    aprilrobotics_valid.resize(zarray_size(clusters));
    aprilrobotics_quad.resize(zarray_size(clusters));

    for (int i = 0; i < zarray_size(clusters); ++i) {
      struct quad quad_result;

      zarray_t *cluster;
      zarray_get(clusters, i, &cluster);

      if (i == absl::GetFlag(FLAGS_debug_blob_index)) {
        ABSL_LOG(INFO) << "cuda points for blob " << i << " are";
        for (size_t j = 0; j < sorted_blobs[i].size(); ++j) {
          ABSL_LOG(INFO) << "  blob[" << j << "]: (" << sorted_blobs[i][j].x()
                         << ", " << sorted_blobs[i][j].y() << ")";
        }
      }
      ABSL_VLOG(1) << "Going to fit quad " << i << " of size "
                   << zarray_size(cluster);
      int valid_blob =
          fit_quad(tag_detector_, &quad_im, cluster, &quad_result,
                   min_tag_width_, normal_border_, reversed_border_);

      auto quad_iterator = std::find_if(fit_quads.begin(), fit_quads.end(),
                                        [&](const QuadCorners corner) {
                                          return (int)corner.blob_index == i;
                                        });

      ABSL_CHECK_EQ(quad_iterator != fit_quads.end(), valid_blob != 0)
          << ": Missmatch on quad " << i;

      if (!valid_blob) {
        continue;
      }

      // Apply the center adjustment algorithm to the ground truth so we compare
      // apples to apples.
      gpu_detector_.AdjustCenter(quad_result.p);

      QuadCorners cuda_corner = *quad_iterator;

      for (size_t point = 0; point < 4; ++point) {
        constexpr double kEpsilon = 1e-3;
        ABSL_CHECK_LE(quad_result.p[point][0],
                      cuda_corner.corners[point][0] + kEpsilon);
        ABSL_CHECK_GE(quad_result.p[point][0],
                      cuda_corner.corners[point][0] - kEpsilon);
        ABSL_CHECK_LE(quad_result.p[point][1],
                      cuda_corner.corners[point][1] + kEpsilon);
        ABSL_CHECK_GE(quad_result.p[point][1],
                      cuda_corner.corners[point][1] - kEpsilon);
      }
    }
  }

  static inline int DetectionCompareFunction(const void *_a, const void *_b) {
    apriltag_detection_t *a = *(apriltag_detection_t **)_a;
    apriltag_detection_t *b = *(apriltag_detection_t **)_b;

    if (a->id != b->id) {
      return a->id - b->id;
    } else if (a->hamming != b->hamming) {
      return a->hamming - b->hamming;
    } else {
      return b->decision_margin - a->decision_margin;
    }
  }

  void set_undistort(bool value) { undistort_ = value; }

  // Stage timing launches each stage on its own instead of through the CUDA
  // graph, so this picks which of the two runs.
  void set_stage_timing(bool value) { gpu_detector_.set_stage_timing(value); }
  void set_measure_gpu_time(bool value) {
    gpu_detector_.set_measure_gpu_time(value);
  }
  const std::vector<std::pair<std::string_view, float>> &StageTimesMs() const {
    return gpu_detector_.StageTimesMs();
  }
  float GpuTimeMs() const { return gpu_detector_.GpuTimeMs(); }

  // Checks that the GPU's sorted points, line fit points, and detections match
  // those of the last call with the same image, and saves them for the next.
  // The GPU finds points in a different order each time, and that must not
  // reach anything past the sort by angle.  The decode threads finish quads in
  // a different order each time too, and that must not reach the order of
  // Detections().
  void CheckSameAsLastDetect(size_t image_index = 0) {
    std::vector<DetectionValues> detections;
    const zarray_t *gpu_detections = gpu_detector_.Detections();
    for (int i = 0; i < zarray_size(gpu_detections); ++i) {
      apriltag_detection_t *det;
      zarray_get(const_cast<zarray_t *>(gpu_detections), i, &det);
      DetectionValues &values = detections.emplace_back(DetectionValues{
          .id = det->id,
          .hamming = det->hamming,
          .decision_margin = det->decision_margin,
      });
      std::copy_n(det->c, 2, values.c);
      std::copy_n(&det->p[0][0], 8, &values.p[0][0]);
    }
    // Detections() is sorted by id.
    for (size_t i = 1; i < detections.size(); ++i) {
      ABSL_CHECK_LE(detections[i - 1].id, detections[i].id) << ": at " << i;
    }

    LastDetect &last = last_detects_[image_index];
    if (!last.sorted_selected_blobs.empty()) {
      ABSL_CHECK_EQ(sorted_selected_blobs_cuda_.size(),
                    last.sorted_selected_blobs.size());
      ABSL_CHECK_EQ(line_fit_points_cuda_.size(), last.line_fit_points.size());
      for (size_t i = 0; i < sorted_selected_blobs_cuda_.size(); ++i) {
        ABSL_CHECK_EQ(sorted_selected_blobs_cuda_[i].key,
                      last.sorted_selected_blobs[i].key)
            << ": at " << i;
        const LineFitPoint &a = line_fit_points_cuda_[i];
        const LineFitPoint &b = last.line_fit_points[i];
        ABSL_CHECK(a.Mxx == b.Mxx && a.Myy == b.Myy && a.Mxy == b.Mxy &&
                   a.Mx == b.Mx && a.My == b.My && a.W == b.W &&
                   a.blob_index == b.blob_index)
            << ": at " << i;
      }
      ABSL_CHECK(detections == last.detections);
    }
    last.sorted_selected_blobs = sorted_selected_blobs_cuda_;
    last.line_fit_points = line_fit_points_cuda_;
    last.detections = std::move(detections);
  }

  void CheckDetections(zarray_t *aprilrobotics_detections,
                       const zarray_t *_gpu_detections) {
    zarray_t *gpu_detections = zarray_copy(_gpu_detections);
    zarray_sort(gpu_detections, DetectionCompareFunction);
    zarray_sort(aprilrobotics_detections, DetectionCompareFunction);

    ABSL_CHECK_EQ(zarray_size(aprilrobotics_detections),
                  zarray_size(gpu_detections));
    ABSL_LOG(INFO) << "Found " << zarray_size(gpu_detections) << " tags";

    for (int i = 0; i < zarray_size(aprilrobotics_detections); ++i) {
      const apriltag_detection_t *aprilrobotics_detection;
      const apriltag_detection_t *gpu_detection;

      zarray_get(aprilrobotics_detections, i, &aprilrobotics_detection);
      zarray_get(gpu_detections, i, &gpu_detection);

      bool valid = gpu_detection->decision_margin >
                   absl::GetFlag(FLAGS_min_decision_margin);

      ABSL_LOG(INFO) << "Found GPU " << (valid ? "valid" : "invalid")
                     << " tag number " << gpu_detection->id
                     << " hamming: " << gpu_detection->hamming
                     << " margin: " << gpu_detection->decision_margin;
      ABSL_LOG(INFO) << "Found CPU " << (valid ? "valid" : "invalid")
                     << " tag number " << aprilrobotics_detection->id
                     << " hamming: " << aprilrobotics_detection->hamming
                     << " margin: " << aprilrobotics_detection->decision_margin;
    }

    for (int i = 0; i < zarray_size(aprilrobotics_detections); ++i) {
      const apriltag_detection_t *aprilrobotics_detection;
      const apriltag_detection_t *gpu_detection;

      zarray_get(aprilrobotics_detections, i, &aprilrobotics_detection);
      zarray_get(gpu_detections, i, &gpu_detection);

      const bool valid = gpu_detection->decision_margin >
                         absl::GetFlag(FLAGS_min_decision_margin);

      // TODO(austin): Crank down the thresholds and figure out why these
      // deviate.  It should be the same function for both at this point.
      const double threshold = undistort_ ? 15.0 : (valid ? 2e-3 : 1e-1);

      ABSL_CHECK_EQ(aprilrobotics_detection->id, gpu_detection->id);
      ABSL_CHECK_EQ(aprilrobotics_detection->hamming, gpu_detection->hamming);
      EXPECT_NEAR(aprilrobotics_detection->c[0], gpu_detection->c[0],
                  threshold);
      EXPECT_NEAR(aprilrobotics_detection->c[1], gpu_detection->c[1],
                  threshold);

      for (int j = 0; j < 4; ++j) {
        for (int k = 0; k < 2; ++k) {
          EXPECT_NEAR(aprilrobotics_detection->p[j][k], gpu_detection->p[j][k],
                      threshold);
        }
      }

      ABSL_CHECK_EQ(aprilrobotics_detection->H->nrows, gpu_detection->H->nrows);
      ABSL_CHECK_EQ(aprilrobotics_detection->H->ncols, gpu_detection->H->ncols);

      for (size_t j = 0; j < gpu_detection->H->ncols; ++j) {
        for (size_t k = 0; k < gpu_detection->H->nrows; ++k) {
          EXPECT_NEAR(matd_get(gpu_detection->H, k, j),
                      matd_get(aprilrobotics_detection->H, k, j), threshold);
        }
      }
    }
  }

  // Checks that the GPU and CPU algorithms match.
  void Check(cv::Mat color_image) {
    cv::Mat gray_image = ToGray(color_image);

    image_u8_t gray_im = ToImageu8t(gray_image);
    if (image_format_ != vision::ImageFormat::MONO8) {
      CheckImage(gray_im, ToImageu8t(gray_cuda_), "gray_cuda");
    }

    image_u8_t *quad_im =
        image_u8_decimate(&gray_im, tag_detector_->quad_decimate);
    CheckImage(*quad_im, ToImageu8t(decimated_cuda_), "decimated_cuda");

    image_u8_t *thresholded_im = threshold(tag_detector_, quad_im);
    CheckImage(ToImageu8t(thresholded_cuda_), *thresholded_im,
               "threshold_cuda");

    unionfind_t *uf = connected_components(
        tag_detector_, thresholded_im, thresholded_im->width,
        thresholded_im->height, thresholded_im->stride);

    // Checks union finding.
    auto blob_sizes = CheckUnionfind(
        uf, union_markers_,
        reinterpret_cast<const uint32_t *>(union_markers_size_.data),
        thresholded_cuda_);

    // Now make sure our unfiltered and partially sorted lists of pairs are
    // plausible.
    const std::vector<QuadBoundaryPoint> expected_union_marker_pair =
        CheckUnionMarkerPairs(blob_sizes);
    const std::vector<QuadBoundaryPoint> expected_compressed_union_marker_pair =
        CheckCompressedUnionMarkerPairs(expected_union_marker_pair,
                                        compressed_union_marker_pair_);

    const std::vector<std::vector<QuadBoundaryPoint>> cuda_grouped_points =
        CudaGroupedPoints(sorted_union_marker_pair_);
    PrintCudaPoints(cuda_grouped_points, blob_sizes);

    const std::vector<std::vector<QuadBoundaryPoint>>
        slope_sorted_expected_grouped_points = FilterBlobs(CudaGroupedPoints(
            SlopeSortPoints(expected_compressed_union_marker_pair)));

    const std::vector<std::vector<uint64_t>> april_grouped_points =
        AprilRoboticsPoints(thresholded_im, uf);

    ABSL_LOG(INFO) << "Found " << april_grouped_points.size()
                   << " clusters with april robotics with "
                   << std::accumulate(april_grouped_points.begin(),
                                      april_grouped_points.end(), 0,
                                      [](int size, const auto &v) {
                                        return size + v.size();
                                      })
                   << " points.";
    ABSL_LOG(INFO) << "Found " << cuda_grouped_points.size()
                   << " clusters with cuda with "
                   << num_compressed_union_marker_pair_ << " points.";

    // Verify that both aprilrobotics and us group points the same.  Ignore
    // order.
    CheckAprilRoboticsAndCudaContainSamePoints(april_grouped_points,
                                               cuda_grouped_points);

    // Test that the extents are reasonable.
    size_t selected_quads;
    std::vector<IndexPoint> selected_blobs;
    std::tie(selected_quads, selected_blobs) =
        CheckCudaExtents(cuda_grouped_points, extents_cuda_);

    // And that the filtered list is reasonable.
    CheckFilteredCudaPoints(selected_blobs, selected_blobs_cuda_);

    // And that everything from there to the quad fits is exact.
    CheckQuadFitsExactly(selected_blobs);

    // And that they sorted right too.
    CheckSortedFilteredCudaPoints(slope_sorted_expected_grouped_points,
                                  selected_quads, selected_blobs,
                                  sorted_selected_blobs_cuda_);

    CheckCudaFilteredExtents(selected_extents_cuda_,
                             sorted_selected_blobs_cuda_);

    CheckErrors(sorted_selected_blobs_cuda_, line_fit_points_cuda_,
                errors_device_, filtered_errors_device_, peaks_device_);

    zarray_t *april_clusters =
        OrderAprilroboticsLikeCuda(thresholded_im, uf, cuda_grouped_points);

    if (!undistort_) {
      CheckQuads(april_clusters, sorted_selected_blobs_cuda_, fit_quads_);
    }

    const zarray_t *gpu_detections = gpu_detector_.Detections();
    CheckDetections(aprilrobotics_detections_, gpu_detections);

    ABSL_LOG(INFO) << "Found slope sorted count: "
                   << sorted_union_marker_pair_.size();

    for (int i = 0; i < zarray_size(april_clusters); i++) {
      zarray_t *cluster;
      zarray_get(april_clusters, i, &cluster);
      zarray_destroy(cluster);
    }

    zarray_destroy(april_clusters);
    unionfind_destroy(uf);
    image_u8_destroy(quad_im);
    image_u8_destroy(thresholded_im);
  }

  // Writes images out to /tmp for debugging.
  void WriteDebug(cv::Mat color_image) {
    cv::Mat bgr(color_image.size(), CV_8UC3);
    cv::cvtColor(color_image, bgr, cv::COLOR_YUV2BGR_YUYV);
    cv::imwrite("/tmp/debug_color_image.png", bgr);

    cv::imwrite("/tmp/debug_halide_grey_cuda.png", gray_cuda_);
    cv::imwrite("/tmp/debug_halide_grey_decimated.png", decimated_cuda_);
    cv::imwrite("/tmp/debug_cuda_thresholded.png", thresholded_cuda_);

    {
      image_u8_t thresholded_halide_im = ToImageu8t(thresholded_cuda_);

      unionfind_t *uf = connected_components(
          tag_detector_, &thresholded_halide_im, thresholded_halide_im.width,
          thresholded_halide_im.height, thresholded_halide_im.stride);

      std::map<uint32_t, uint32_t> april_to_cuda_id_remap;
      std::map<uint32_t, uint32_t> cuda_to_april_id_remap;

      std::map<uint32_t, cv::Vec3b> colors;

      // Seed the random number generator so we get the same images out each
      // time for easier comparison.
      srandom(0);

      // Write out the union find image.
      size_t color_count = 1;
      uint32_t max_color = 0;
      cv::Mat unionfind_image(union_markers_.size(), CV_8UC3);
      cv::Mat unionfind_image_common(union_markers_.size(), CV_8UC3);
      for (int y = 0; y < union_markers_.rows; ++y) {
        for (int x = 0; x < union_markers_.cols; ++x) {
          const uint32_t april_robotics_id =
              unionfind_get_representative(uf, y * width_ / 2 + x);
          const uint32_t index = union_markers_.ptr<uint32_t>(y)[x];

          bool one_to_one_blob_match = false;

          {
            auto it = cuda_to_april_id_remap.find(index);
            if (it == cuda_to_april_id_remap.end()) {
              // Now, check we don't have a match the other way.
              auto it_back = april_to_cuda_id_remap.find(april_robotics_id);
              if (it_back == april_to_cuda_id_remap.end()) {
                one_to_one_blob_match = true;
                cuda_to_april_id_remap.emplace(index, april_robotics_id);
                april_to_cuda_id_remap.emplace(april_robotics_id, index);
              } else {
                one_to_one_blob_match = false;
              }
            } else {
              auto it_back = april_to_cuda_id_remap.find(april_robotics_id);
              if (it_back == april_to_cuda_id_remap.end()) {
                one_to_one_blob_match = false;
              } else {
                if (it->second == april_robotics_id &&
                    it_back->second == index) {
                  one_to_one_blob_match = true;
                }
              }
            }
          }

          cv::Vec3b color;

          auto it = colors.find(index);
          if (it == colors.end()) {
            max_color = std::max(max_color, index);
            ++color_count;
            ABSL_VLOG(2) << "New color 0x" << std::hex << index;
            const int bias = 50;
            uint8_t r = bias + (random() % (200 - bias));
            uint8_t g = bias + (random() % (200 - bias));
            uint8_t b = bias + (random() % (200 - bias));

            color = cv::Vec3b(b, g, r);
            colors[index] = color;
          } else {
            color = it->second;
          }

          unionfind_image.at<cv::Vec3b>(y, x) = color;

          if (one_to_one_blob_match) {
            if (index == static_cast<uint32_t>(x + y * union_markers_.cols)) {
              color = cv::Vec3b(0, 0, 0);
            } else if (thresholded_cuda_.at<uint8_t>(y, x) == 0) {
              color = cv::Vec3b(0, 0, 0);
            } else {
              color = cv::Vec3b(255, 255, 255);
            }
          }

          ABSL_CHECK(one_to_one_blob_match);

          unionfind_image_common.at<cv::Vec3b>(y, x) = color;
        }
      }
      ABSL_LOG(INFO) << "Found " << color_count
                     << " colors with a max index of " << max_color;
      cv::imwrite("/tmp/debug_cuda_segmentation.png", unionfind_image);
      cv::imwrite("/tmp/debug_cuda_segmentation_common.png",
                  unionfind_image_common);

      unionfind_destroy(uf);
    }

    {
      // And write out the marker pairs image too.
      std::map<uint64_t, cv::Vec3b> colors;

      cv::Mat sorted_marker_pair(cv::Size((width_), (height_)), CV_8UC3);
      sorted_marker_pair.setTo(cv::Scalar(0, 0, 0));

      for (size_t i = 0; i < sorted_union_marker_pair_.size();) {
        size_t blob_size = 0;
        for (size_t j = i; j < sorted_union_marker_pair_.size(); ++j) {
          if (sorted_union_marker_pair_[i].rep01() !=
              sorted_union_marker_pair_[j].rep01()) {
            break;
          }
          ++blob_size;
        }
        for (size_t j = i; j < sorted_union_marker_pair_.size(); ++j) {
          if (sorted_union_marker_pair_[i].rep01() !=
              sorted_union_marker_pair_[j].rep01()) {
            break;
          }
          QuadBoundaryPoint pair = sorted_union_marker_pair_[j];

          const size_t x = pair.x();
          const size_t y = pair.y();

          auto it = colors.find(pair.rep01());
          cv::Vec3b color;
          if (it == colors.end()) {
            ABSL_VLOG(2) << "New color 0x" << std::hex << pair.rep01();
            const int bias = 50;
            uint8_t r = bias + (random() % (200 - bias));
            uint8_t g = bias + (random() % (200 - bias));
            uint8_t b = bias + (random() % (200 - bias));

            color = cv::Vec3b(b, g, r);
            colors[pair.rep01()] = color;
          } else {
            color = it->second;
          }
          sorted_marker_pair.at<cv::Vec3b>(y + 2, x + 2) = color;
        }
        i += blob_size;
      }
      cv::imwrite("/tmp/debug_cuda_marker_pairs.png", sorted_marker_pair);
    }
  }

  // Returns the gray version of an image in image_format_.
  cv::Mat ToGray(cv::Mat color_image) const {
    if (image_format_ == vision::ImageFormat::MONO8) {
      ABSL_CHECK_EQ(color_image.type(), CV_8UC1);
      return color_image;
    }
    ABSL_CHECK(image_format_ == vision::ImageFormat::YUYV422);
    cv::Mat gray_image(color_image.size(), CV_8UC1);
    cv::cvtColor(color_image, gray_image, cv::COLOR_YUV2GRAY_YUYV);
    return gray_image;
  }

  // Sets the camera constants for camera 24-04
  void SetCameraFourConstants() {
    gpu_detector_.SetCameraMatrix(
        CameraMatrix{642.80365, 718.017517, 642.83667, 555.022461});
    gpu_detector_.SetDistortionCoefficients(DistCoeffs{
        -0.239969, 0.055889, 0.000086, 0.000099, -0.005468, 0.0, 0.0, 0.0, 5});
  }

 private:
  const vision::ImageFormat image_format_;
  apriltag_family_t *tag_family_;
  apriltag_detector_t *tag_detector_;

  cv::Mat gray_cuda_;
  cv::Mat decimated_cuda_;
  cv::Mat thresholded_cuda_;

  cv::Mat union_markers_;
  cv::Mat union_markers_size_;

  std::vector<QuadBoundaryPoint> compressed_union_marker_pair_;
  std::vector<QuadBoundaryPoint> sorted_union_marker_pair_;
  std::vector<uint32_t> quad_length_;
  std::vector<MinMaxExtents> extents_cuda_;
  std::vector<MinMaxExtents> selected_extents_cuda_;
  std::vector<IndexPoint> selected_blobs_cuda_;
  std::vector<IndexPoint> sorted_selected_blobs_cuda_;
  std::vector<LineFitPoint> line_fit_points_cuda_;
  // What CheckSameAsLastDetect() compares.
  struct DetectionValues {
    int id;
    int hamming;
    float decision_margin;
    double c[2];
    double p[4][2];

    auto operator<=>(const DetectionValues &) const = default;
  };
  struct LastDetect {
    std::vector<IndexPoint> sorted_selected_blobs;
    std::vector<LineFitPoint> line_fit_points;
    std::vector<DetectionValues> detections;
  };
  // By image index.
  std::map<size_t, LastDetect> last_detects_;

  std::vector<double> errors_device_;
  std::vector<double> filtered_errors_device_;
  std::vector<Peak> peaks_device_;
  int num_compressed_union_marker_pair_ = 0;
  int num_quads_ = 0;
  std::vector<QuadCorners> fit_quads_;
  std::vector<FitQuad> fit_quads_cuda_;

  GpuDetector gpu_detector_;

  zarray_t *aprilrobotics_detections_ = nullptr;

  size_t width_;
  size_t height_;

  bool normal_border_ = false;
  bool reversed_border_ = false;

  bool undistort_ = false;
  int min_tag_width_ = 1000000;
};

class AprilDetectionTest : public ::testing::Test {
 public:
  AprilDetectionTest()
      : runfiles_(bazel::tools::cpp::runfiles::Runfiles::CreateForTest(
            BAZEL_CURRENT_REPOSITORY, nullptr)) {}

  aos::FlatbufferVector<frc::vision::CameraImage> ReadImage(
      std::string_view path) {
    return aos::FileToFlatbuffer<frc::vision::CameraImage>(
        runfiles_->Rlocation(std::string(path)));
  }

  cv::Mat ToMat(const frc::vision::CameraImage *image) {
    cv::Mat color_image(cv::Size(image->cols(), image->rows()), CV_8UC2,
                        (void *)image->data()->data());
    return color_image;
  }

  // A MONO8 copy of a YUYV test image in host memory registered with CUDA,
  // the way a CameraImage is, starting offset bytes past a page boundary.
  class RegisteredMono8 {
   public:
    RegisteredMono8(const frc::vision::CameraImage &image, size_t offset) {
      const cv::Mat color_image(cv::Size(image.cols(), image.rows()), CV_8UC2,
                                (void *)image.data()->data());
      cv::Mat gray_image;
      cv::cvtColor(color_image, gray_image, cv::COLOR_YUV2GRAY_YUYV);

      const size_t image_bytes = gray_image.total();
      const size_t page_size = sysconf(_SC_PAGESIZE);
      buffer_bytes_ =
          (offset + image_bytes + page_size - 1) / page_size * page_size;
      buffer_ = static_cast<uint8_t *>(aligned_alloc(page_size, buffer_bytes_));
      ABSL_CHECK(buffer_ != nullptr);
      uint8_t *image_host = buffer_ + offset;
      memcpy(image_host, gray_image.data, image_bytes);
      CHECK_CUDA(
          cudaHostRegister(buffer_, buffer_bytes_, cudaHostRegisterDefault));
      uint8_t *buffer_device = nullptr;
      CHECK_CUDA(cudaHostGetDevicePointer(
          reinterpret_cast<void **>(&buffer_device), buffer_, 0));
      image_device_ = buffer_device + offset;
      image_ = cv::Mat(gray_image.size(), CV_8UC1, image_host);
    }
    RegisteredMono8(const RegisteredMono8 &) = delete;
    RegisteredMono8 &operator=(const RegisteredMono8 &) = delete;

    ~RegisteredMono8() {
      CHECK_CUDA(cudaHostUnregister(buffer_));
      free(buffer_);
    }

    // The image in host memory.
    const cv::Mat &image() const { return image_; }
    // The device alias of image().
    const uint8_t *image_device() const { return image_device_; }

   private:
    uint8_t *buffer_;
    size_t buffer_bytes_;
    cv::Mat image_;
    const uint8_t *image_device_;
  };

  // Detects tags in a MONO8 copy of orin_capture_24_04 and checks the GPU
  // intermediates and detections against aprilrobotics.  The detector reads
  // the image through the device alias of host memory registered with CUDA,
  // as it reads a CameraImage, starting offset bytes past a page boundary.
  void DetectRegisteredMono8(size_t offset) {
    auto image = ReadImage("orin_capture_24_04/file/orin_capture_24_04.bfbs");
    const RegisteredMono8 mono(image.message(), offset);

    CudaAprilTagDetector cuda_detector(mono.image().cols, mono.image().rows,
                                       tag36h11_create(),
                                       vision::ImageFormat::MONO8);
    cuda_detector.set_undistort(true);
    cuda_detector.SetCameraFourConstants();

    cuda_detector.DetectGPU(mono.image(), mono.image_device());
    cuda_detector.DetectCPU(mono.image().clone());
    cuda_detector.Check(mono.image().clone());
  }

 private:
  std::unique_ptr<bazel::tools::cpp::runfiles::Runfiles> runfiles_;
};

TEST_F(AprilDetectionTest, ImageRepeat) {
  auto image = ReadImage("orin_image_apriltag/file/orin_image_apriltag.bfbs");

  ABSL_LOG(INFO) << "Image is: " << image.message().cols() << " x "
                 << image.message().rows();

  CudaAprilTagDetector cuda_detector(image.message().cols(),
                                     image.message().rows());

  const cv::Mat color_image = ToMat(&image.message());

  for (size_t i = 0; i < 4; ++i) {
    ABSL_LOG(INFO) << "Attempt " << i;
    // Alternate between the CUDA graph and launching each stage, which must
    // agree.
    cuda_detector.set_stage_timing(i % 2 == 1);
    cuda_detector.DetectGPU(color_image.clone());
    cuda_detector.CheckSameAsLastDetect();
    cuda_detector.DetectCPU(color_image.clone());
  }
  cuda_detector.Check(color_image.clone());
  if (absl::GetFlag(FLAGS_debug)) {
    cuda_detector.WriteDebug(color_image);
  }
}

// Returns whether two quad fits are the same.
bool SameFitQuad(const FitQuad &a, const FitQuad &b) {
  if (a.blob_index != b.blob_index ||
      !std::equal(std::begin(a.indices), std::end(a.indices),
                  std::begin(b.indices))) {
    return false;
  }
  for (int i = 0; i < 4; ++i) {
    const LineFitMoments &x = a.moments[i];
    const LineFitMoments &y = b.moments[i];
    if (x.Mx != y.Mx || x.My != y.My || x.W != y.W || x.Mxx != y.Mxx ||
        x.Myy != y.Myy || x.Mxy != y.Mxy || x.N != y.N) {
      return false;
    }
  }
  return true;
}

// Tests that writing the intermediates changes none of the quads, through the
// CUDA graph or launching each stage.  Without them, the quad fits keep small
// blobs' points in shared memory and write nothing else, so the frame needs
// blobs of each size the quad fits handle differently.
TEST_F(AprilDetectionTest, KeepIntermediatesSameQuads) {
  auto image =
      ReadImage("orin_large_image_apriltag/file/orin_large_gs_apriltag.bfbs");
  const cv::Mat color_image = ToMat(&image.message());
  apriltag_family_t *tag_family = tag16h5_create();
  apriltag_detector_t *tag_detector = MakeTagDetector(tag_family);

  std::optional<std::vector<FitQuad>> expected;
  for (const bool keep_intermediates : {true, false}) {
    GpuDetector gpu_detector(color_image.cols, color_image.rows, tag_detector,
                             create_camera_matrix(),
                             create_distortion_coefficients_five(),
                             vision::ImageFormat::YUYV422, keep_intermediates);
    for (const bool stage_timing : {false, true}) {
      SCOPED_TRACE(std::string(keep_intermediates ? "with" : "without") +
                   " intermediates, " +
                   (stage_timing ? "stage timing" : "graph"));
      gpu_detector.set_stage_timing(stage_timing);
      gpu_detector.Detect(color_image.data, nullptr);
      const std::vector<FitQuad> fit_quads = gpu_detector.CopyFitQuads();
      if (!expected.has_value()) {
        expected = fit_quads;
        // Tiny blobs get a kernel of their own, small ones another, which
        // keeps the smallest of them in shared memory, and bigger ones a third.
        size_t tiny = 0, shared = 0, global = 0, big = 0;
        for (const auto &extents : gpu_detector.CopySelectedExtents()) {
          const uint32_t count = extents.count;
          tiny += count > 0 && count <= kMaxTinyBlobPoints;
          shared += count > kMaxTinyBlobPoints && count <= kMaxSharedBlobPoints;
          global +=
              count > kMaxSharedBlobPoints && count <= kMaxSmallBlobPoints;
          big += count > kMaxSmallBlobPoints;
        }
        ABSL_LOG(INFO) << "Tiny blobs: " << tiny
                       << ", in shared memory: " << shared
                       << ", global: " << global << ", big: " << big
                       << ", quads: " << fit_quads.size();
        EXPECT_GT(tiny, 0u);
        EXPECT_GT(shared, 0u);
        EXPECT_GT(global, 0u);
        EXPECT_GT(big, 0u);
        EXPECT_FALSE(fit_quads.empty());
        continue;
      }
      ASSERT_EQ(fit_quads.size(), expected->size());
      for (size_t i = 0; i < fit_quads.size(); ++i) {
        EXPECT_TRUE(SameFitQuad(fit_quads[i], (*expected)[i]))
            << ": quad " << i << " of blob " << (*expected)[i].blob_index;
      }
    }
  }

  apriltag_detector_destroy(tag_detector);
  tag16h5_destroy(tag_family);
}

// Parameterized on the image, and on whether stage timing is on, which runs
// each stage on its own instead of through the CUDA graph.
class SingleAprilDetectionTest
    : public ::testing::WithParamInterface<std::tuple<std::string_view, bool>>,
      public AprilDetectionTest {};

// Tests a single image.
TEST_P(SingleAprilDetectionTest, Image) {
  const auto [path, stage_timing] = GetParam();
  auto image = ReadImage(path);

  ABSL_LOG(INFO) << "Testing " << path << " with dimensions "
                 << image.message().cols() << " x " << image.message().rows()
                 << (stage_timing ? " with" : " without") << " stage timing";

  CudaAprilTagDetector cuda_detector(image.message().cols(),
                                     image.message().rows());
  cuda_detector.set_stage_timing(stage_timing);

  const cv::Mat color_image = ToMat(&image.message());

  cuda_detector.DetectGPU(color_image.clone());
  cuda_detector.DetectCPU(color_image.clone());
  cuda_detector.Check(color_image.clone());
  if (absl::GetFlag(FLAGS_debug)) {
    cuda_detector.WriteDebug(color_image);
  }
}

// Tests that both algorithms agree on a bunch of pixels.
INSTANTIATE_TEST_SUITE_P(
    CapturedImages, SingleAprilDetectionTest,
    ::testing::Combine(
        ::testing::Values(
            "apriltag_test_bfbs_images/"
            "bfbs-capture-2013-01-18_08-54-16.869057537.bfbs",
            "orin_image_apriltag/file/orin_image_apriltag.bfbs",
            "orin_large_image_apriltag/file/orin_large_gs_apriltag.bfbs",
            "apriltag_test_bfbs_images/"
            "bfbs-capture-2013-01-18_08-54-09.501047728.bfbs",
            "apriltag_test_bfbs_images/"
            "bfbs-capture-2013-01-18_08-51-24.861065764.bfbs",
            "apriltag_test_bfbs_images/"
            "bfbs-capture-2013-01-18_08-52-01.846912552.bfbs",
            "apriltag_test_bfbs_images/"
            "bfbs-capture-2013-01-18_08-52-33.462848049.bfbs",
            "apriltag_test_bfbs_images/"
            "bfbs-capture-2013-01-18_08-54-24.931661979.bfbs",
            "apriltag_test_bfbs_images/"
            "bfbs-capture-2013-01-18_09-29-16.806073486.bfbs",
            "apriltag_test_bfbs_images/"
            "bfbs-capture-2013-01-18_09-33-00.993756514.bfbs",
            "apriltag_test_bfbs_images/"
            "bfbs-capture-2013-01-18_08-57-00.171120695.bfbs",
            "apriltag_test_bfbs_images/"
            "bfbs-capture-2013-01-18_08-57-17.858752817.bfbs",
            "apriltag_test_bfbs_images/"
            "bfbs-capture-2013-01-18_08-57-08.096597542.bfbs"),
        ::testing::Bool()));

// Tests that the filter coefficients produced by FilterCoefficients() match the
// implementation in AprilRobotics.
TEST(FilterTest, Matches) {
  constexpr double sigma = 1;  // was 3

  // cutoff = exp(-j*j/(2*sigma*sigma));
  // log(cutoff) = -j*j / (2*sigma*sigma)
  // log(cutoff)*2*sigma*sigma = -j*j;

  // how big a filter should we use? We make our kernel big
  // enough such that we represent any values larger than
  // 'cutoff'.

  // XXX Tunable (though not super useful to change)
  constexpr double cutoff = 0.05;
  int fsz = sqrt(-log(cutoff) * 2 * sigma * sigma) + 1;
  fsz = 2 * fsz + 1;

  // For default values of cutoff = 0.05, sigma = 3,
  // we have fsz = 17.
  std::vector<float> f;

  for (int i = 0; i < fsz; i++) {
    const int j = i - fsz / 2;
    f.emplace_back(exp(-j * j / (2 * sigma * sigma)));
  }

  constexpr std::array<float, 7> coefficients = FilterCoefficients();
  ASSERT_EQ(coefficients.size(), f.size());

  for (size_t i = 0; i < f.size(); ++i) {
    EXPECT_EQ(coefficients[i], f[i]);
  }
}

// Tests that Covariance() is exact for the most extreme moments a segment can
// have, where the products it subtracts are too big for an int64_t.
TEST(LineFitMomentsTest, CovarianceAtLimits) {
  constexpr int64_t kFar = kMaxImageDimension;
  std::mt19937 random(aos::testing::RandomSeed());
  bool past_int32 = false;
  bool past_int64 = false;
  for (int trial = 0; trial < 200; ++trial) {
    // The points are at both ends of the image's width and height, or all at
    // the far end, in different proportions.
    const uint32_t percent_far_x = trial == 0 ? 100 : random() % 101;
    const uint32_t percent_far_y = trial == 0 ? 100 : random() % 101;
    int64_t Mx = 0, My = 0, Mxx = 0, Mxy = 0, Myy = 0, W = 0;
    for (uint32_t i = 0; i < kMaxBlobPoints; ++i) {
      const int64_t w = kMaxPointW;
      const int64_t x = random() % 100 < percent_far_x ? kFar : 0;
      const int64_t y = random() % 100 < percent_far_y ? kFar : 0;
      Mx += w * x;
      My += w * y;
      Mxx += w * x * x;
      Mxy += w * x * y;
      Myy += w * y * y;
      W += w;
    }
    const LineFitMoments moments{
        .Mx = static_cast<uint32_t>(Mx),
        .My = static_cast<uint32_t>(My),
        .W = static_cast<int32_t>(W),
        .Mxx = Mxx,
        .Myy = Myy,
        .Mxy = Mxy,
        .N = static_cast<int>(kMaxBlobPoints),
    };
    ASSERT_EQ(moments.Mx, Mx);
    ASSERT_EQ(moments.My, My);
    past_int32 |= Mx > std::numeric_limits<int32_t>::max();
    past_int64 |=
        static_cast<__int128>(Mxx) * W > std::numeric_limits<int64_t>::max();

    const auto exact = [&](int64_t Mab, int64_t Ma, int64_t Mb) {
      return static_cast<__int128>(Mab) * W - static_cast<__int128>(Ma) * Mb;
    };
    const __int128 Cxx = exact(Mxx, Mx, Mx);
    const __int128 Cxy = exact(Mxy, Mx, My);
    const __int128 Cyy = exact(Myy, My, My);
    const LineFitCovariance covariance = Covariance(moments);
    EXPECT_TRUE(covariance.Cxx == Cxx);
    EXPECT_TRUE(covariance.Cxy == Cxy);
    EXPECT_TRUE(covariance.Cyy == Cyy);
    // What the line fits compute from them.
    EXPECT_TRUE(covariance.Cxx + covariance.Cyy == Cxx + Cyy);
    EXPECT_TRUE(covariance.Cxx - covariance.Cyy == Cxx - Cyy);
    EXPECT_TRUE(2 * covariance.Cxy == 2 * Cxy);
  }
  // Make sure this covers what it means to.
  EXPECT_TRUE(past_int32);
  EXPECT_TRUE(past_int64);
}

// Tests that Unrank returns the right value for each input.
TEST(FilterTest, Unrank) {
  const std::array<uint32_t, MaxRankedIndex()> packed = PackedUnrank();
  const int nmaxima = 10;
  int overall_count = 0;
  for (int m0 = 0; m0 < nmaxima - 3; m0++) {
    for (int m1 = m0 + 1; m1 < nmaxima - 2; m1++) {
      for (int m2 = m1 + 1; m2 < nmaxima - 1; m2++) {
        for (int m3 = m2 + 1; m3 < nmaxima; m3++) {
          const std::tuple<int, int, int, int> unranked = Unrank(overall_count);

          ABSL_VLOG(1) << overall_count << " -> [" << m0 << ", " << m1 << ", "
                       << m2 << ", " << m3 << "] -> [" << std::get<0>(unranked)
                       << ", " << std::get<1>(unranked) << ", "
                       << std::get<2>(unranked) << ", " << std::get<3>(unranked)
                       << "]";
          ASSERT_EQ(m0, std::get<0>(unranked));
          ASSERT_EQ(m1, std::get<1>(unranked));
          ASSERT_EQ(m2, std::get<2>(unranked));
          ASSERT_EQ(m3, std::get<3>(unranked));
          ASSERT_EQ(packed[overall_count],
                    static_cast<uint32_t>(m0 | m1 << 8 | m2 << 16 | m3 << 24));
          ++overall_count;
        }
      }
    }
  }
  EXPECT_EQ(overall_count, MaxRankedIndex());
}

// Sorts peaks by error with cub's radix sort.
struct PeakErrorDecomposer {
  __host__ __device__ ::cuda::std::tuple<float &> operator()(Peak &key) const {
    return {key.error};
  }
};

// Tests that PeakSortKey orders peaks the way a stable cub radix sort by error
// does, including how it breaks ties and orders signed zeros and NaNs.
TEST(FilterTest, PeakSortKey) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  const float denorm = std::numeric_limits<float>::denorm_min();
  const std::vector<float> errors = {
      0.0f,    -0.0f,  1.0f,  -1.0f, -0.0f,    0.0f,    -2.5f,   2.5f,
      -2.5f,   inf,    -inf,  nan,   -nan,     denorm,  -denorm, 1.0f,
      -1e-30f, 1e-30f, -1.0f, 0.0f,  -3.0e38f, 3.0e38f, -0.0f,   7.0f,
  };
  std::vector<Peak> peaks(errors.size());
  for (size_t i = 0; i < errors.size(); ++i) {
    peaks[i] = Peak{.error = errors[i],
                    .filtered_point_index = static_cast<uint32_t>(i)};
  }

  GpuMemory<Peak> peaks_device(peaks.size());
  GpuMemory<Peak> sorted_peaks_device(peaks.size());
  peaks_device.MemcpyFrom(peaks.data());
  size_t temp_storage_bytes = 0;
  CHECK_CUDA(cub::DeviceRadixSort::SortKeys(
      nullptr, temp_storage_bytes, peaks_device.get(),
      sorted_peaks_device.get(), peaks.size(), PeakErrorDecomposer{}));
  GpuMemory<uint8_t> temp_storage(temp_storage_bytes);
  CHECK_CUDA(cub::DeviceRadixSort::SortKeys(
      temp_storage.get(), temp_storage_bytes, peaks_device.get(),
      sorted_peaks_device.get(), peaks.size(), PeakErrorDecomposer{}));
  const std::vector<Peak> sorted_peaks = sorted_peaks_device.Copy();

  std::vector<uint32_t> expected_order(peaks.size());
  std::iota(expected_order.begin(), expected_order.end(), 0);
  std::sort(expected_order.begin(), expected_order.end(),
            [&](uint32_t a, uint32_t b) {
              return PeakSortKey(errors[a], a) < PeakSortKey(errors[b], b);
            });
  for (size_t i = 0; i < peaks.size(); ++i) {
    EXPECT_EQ(sorted_peaks[i].filtered_point_index, expected_order[i])
        << ": at " << i;
  }
}

// Tests that DoubleOrderKey orders doubles the way < does, with -0.0 equal to
// +0.0, which the quad fit relies on to pick its best quad with integer
// compares.
TEST(FilterTest, DoubleOrderKey) {
  const double denorm = std::numeric_limits<double>::denorm_min();
  const double min_normal = std::numeric_limits<double>::min();
  const double max = std::numeric_limits<double>::max();
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> values = {
      0.0,
      -0.0,
      denorm,
      -denorm,
      2 * denorm,
      -2 * denorm,
      std::nextafter(min_normal, 0.0),
      -std::nextafter(min_normal, 0.0),
      min_normal,
      -min_normal,
      1.0,
      -1.0,
      std::nextafter(1.0, 2.0),
      std::nextafter(1.0, 0.0),
      -std::nextafter(1.0, 2.0),
      -std::nextafter(1.0, 0.0),
      std::numeric_limits<float>::max(),
      -std::numeric_limits<float>::max(),
      std::nextafter(max, 0.0),
      max,
      -max,
      inf,
      -inf,
  };

  std::mt19937_64 random(aos::testing::RandomSeed());
  // Random bits cover every exponent and both signs.
  std::uniform_int_distribution<uint64_t> bits;
  while (values.size() < 500) {
    const double value = std::bit_cast<double>(bits(random));
    if (!std::isnan(value)) {
      values.push_back(value);
    }
  }
  // Quad fit errors are sums of floats, often close together.
  std::uniform_real_distribution<float> error(-10.0f, 10.0f);
  for (int i = 0; i < 100; ++i) {
    const double value = error(random);
    values.push_back(value);
    values.push_back(std::nextafter(value, inf));
    values.push_back(std::nextafter(value, -inf));
  }

  EXPECT_EQ(DoubleOrderKey(0.0), DoubleOrderKey(-0.0));
  for (const double a : values) {
    for (const double b : values) {
      ASSERT_EQ(DoubleOrderKey(a) < DoubleOrderKey(b), a < b)
          << ": " << std::hexfloat << a << " vs " << b;
      ASSERT_EQ(DoubleOrderKey(a) == DoubleOrderKey(b), a == b)
          << ": " << std::hexfloat << a << " vs " << b;
    }
  }
}

// Tests our Undistort is working properly
TEST_F(AprilDetectionTest, Undistort) {
  auto image = ReadImage("orin_capture_24_04/file/orin_capture_24_04.bfbs");

  ABSL_LOG(INFO) << "Image is: " << image.message().cols() << " x "
                 << image.message().rows();

  CudaAprilTagDetector cuda_detector(image.message().cols(),
                                     image.message().rows(), tag36h11_create());

  cuda_detector.set_undistort(true);

  const cv::Mat color_image = ToMat(&image.message());

  cuda_detector.SetCameraFourConstants();

  cuda_detector.DetectGPU(color_image.clone());
  cuda_detector.DetectCPU(color_image.clone());
  cuda_detector.Check(color_image.clone());
  if (absl::GetFlag(FLAGS_debug)) {
    cuda_detector.WriteDebug(color_image);
  }
}

// Tests our Undistort is working properly with a tag at the edge of the image
TEST_F(AprilDetectionTest, UndistortEdge) {
  auto image =
      ReadImage("orin_capture_24_04_side/file/orin_capture_24_04_side.bfbs");

  ABSL_LOG(INFO) << "Image is: " << image.message().cols() << " x "
                 << image.message().rows();

  CudaAprilTagDetector cuda_detector(image.message().cols(),
                                     image.message().rows(), tag36h11_create());

  cuda_detector.set_undistort(true);

  const cv::Mat color_image = ToMat(&image.message());

  cuda_detector.SetCameraFourConstants();

  cuda_detector.DetectGPU(color_image.clone());
  cuda_detector.DetectCPU(color_image.clone());
  cuda_detector.Check(color_image.clone());
  if (absl::GetFlag(FLAGS_debug)) {
    cuda_detector.WriteDebug(color_image);
  }
}

// GpuDetector::UnDistort's iteration, for RefineEdgesReference.
bool UnDistortReference(double *u, double *v, const CameraMatrix *camera_matrix,
                        const DistCoeffs *distortion_coefficients) {
  constexpr int kUndistortIterationThreshold = 100;
  constexpr double kUndistortConvergenceEpsilon = 1e-6;
  bool converged = true;
  const double k1 = distortion_coefficients->k1;
  const double k2 = distortion_coefficients->k2;
  const double p1 = distortion_coefficients->p1;
  const double p2 = distortion_coefficients->p2;
  const double k3 = distortion_coefficients->k3;
  const double k4 = distortion_coefficients->k4;
  const double k5 = distortion_coefficients->k5;
  const double k6 = distortion_coefficients->k6;

  const double fx = camera_matrix->fx;
  const double cx = camera_matrix->cx;
  const double fy = camera_matrix->fy;
  const double cy = camera_matrix->cy;

  const double xPP = (*u - cx) / fx;
  const double yPP = (*v - cy) / fy;

  double xP = xPP;
  double yP = yPP;

  double x0 = xP;
  double y0 = yP;

  double prev_x = 0, prev_y = 0;

  int iterations = 0;
  do {
    prev_x = xP;
    prev_y = yP;
    double rSq = xP * xP + yP * yP;

    double radial_distortion =
        (1 + (k1 * rSq) + (k2 * rSq * rSq) + (k3 * rSq * rSq * rSq)) /
        (1 + (k4 * rSq) + (k5 * rSq * rSq) + (k6 * rSq * rSq * rSq));

    double radial_distortion_inv = 1 / radial_distortion;

    double tangential_dx = 2 * p1 * xP * yP + p2 * (rSq + 2 * xP * xP);
    double tangential_dy = p1 * (rSq + 2 * yP * yP) + 2 * p2 * xP * yP;

    xP = (x0 - tangential_dx) * radial_distortion_inv;
    yP = (y0 - tangential_dy) * radial_distortion_inv;

    if (iterations > kUndistortIterationThreshold) {
      converged = false;
      break;
    }

    iterations++;
  } while (std::abs(xP - prev_x) > kUndistortConvergenceEpsilon ||
           std::abs(yP - prev_y) > kUndistortConvergenceEpsilon);

  *u = xP * fx + cx;
  *v = yP * fy + cy;

  return converged;
}

// aprilrobotics' refine_edges with the dewarp, written the plain way: one
// sample and one step at a time, and each sample undistorted on its own.
// If linearization isn't null, each pixel is mapped through it first.
// GpuDetector::RefineEdges must match it bit for bit.
void RefineEdgesReference(
    const apriltag_detector_t *td, const image_u8_t *im_orig, struct quad *quad,
    const CameraMatrix *camera_matrix,
    const DistCoeffs *distortion_coefficients,
    const GpuDetector::EdgeLinearizationTable *linearization = nullptr) {
  double lines[4][4];  // for each line, [Ex Ey nx ny]

  for (int edge = 0; edge < 4; edge++) {
    int a = edge, b = (edge + 1) & 3;  // indices of the end points.

    // compute the normal to the current line estimate
    float nx = quad->p[b][1] - quad->p[a][1];
    float ny = -quad->p[b][0] + quad->p[a][0];
    float mag = sqrtf(nx * nx + ny * ny);
    nx /= mag;
    ny /= mag;

    if (quad->reversed_border) {
      nx = -nx;
      ny = -ny;
    }

    int nsamples = std::max<int>(16, mag / 8);

    double Mx = 0, My = 0, Mxx = 0, Mxy = 0, Myy = 0, N = 0;

    for (int s = 0; s < nsamples; s++) {
      double alpha = (1.0 + s) / (nsamples + 1);
      double x0 = alpha * quad->p[a][0] + (1 - alpha) * quad->p[b][0];
      double y0 = alpha * quad->p[a][1] + (1 - alpha) * quad->p[b][1];

      double Mn = 0;
      double Mcount = 0;

      double range = td->quad_decimate + 1;

      for (double n = -range; n <= range; n += 0.25) {
        double grange = 1;
        int x1 = x0 + (n + grange) * nx;
        int y1 = y0 + (n + grange) * ny;
        if (x1 < 0 || x1 >= im_orig->width || y1 < 0 || y1 >= im_orig->height)
          continue;

        int x2 = x0 + (n - grange) * nx;
        int y2 = y0 + (n - grange) * ny;
        if (x2 < 0 || x2 >= im_orig->width || y2 < 0 || y2 >= im_orig->height)
          continue;

        const int p1 = im_orig->buf[y1 * im_orig->stride + x1];
        const int p2 = im_orig->buf[y2 * im_orig->stride + x2];
        const double g1 = linearization ? (*linearization)[p1] : p1;
        const double g2 = linearization ? (*linearization)[p2] : p2;

        if (g1 < g2) continue;

        double weight = (g2 - g1) * (g2 - g1);

        Mn += weight * n;
        Mcount += weight;
      }

      if (Mcount == 0) continue;

      double n0 = Mn / Mcount;

      double bestx = x0 + n0 * nx;
      double besty = y0 + n0 * ny;

      UnDistortReference(&bestx, &besty, camera_matrix,
                         distortion_coefficients);

      Mx += bestx;
      My += besty;
      Mxx += bestx * bestx;
      Mxy += bestx * besty;
      Myy += besty * besty;
      N++;
    }

    double Ex = Mx / N, Ey = My / N;
    double Cxx = Mxx / N - Ex * Ex;
    double Cxy = Mxy / N - Ex * Ey;
    double Cyy = Myy / N - Ey * Ey;

    double normal_theta = .5 * atan2f(-2 * Cxy, (Cyy - Cxx));
    nx = cosf(normal_theta);
    ny = sinf(normal_theta);
    lines[edge][0] = Ex;
    lines[edge][1] = Ey;
    lines[edge][2] = nx;
    lines[edge][3] = ny;
  }

  for (int i = 0; i < 4; i++) {
    double A00 = lines[i][3], A01 = -lines[(i + 1) & 3][3];
    double A10 = -lines[i][2], A11 = lines[(i + 1) & 3][2];
    double B0 = -lines[i][0] + lines[(i + 1) & 3][0];
    double B1 = -lines[i][1] + lines[(i + 1) & 3][1];

    double det = A00 * A11 - A10 * A01;

    if (fabs(det) > 0.001) {
      double W00 = A11 / det, W01 = -A01 / det;

      double L0 = W00 * B0 + W01 * B1;

      double px = lines[i][0] + L0 * A00;
      double py = lines[i][1] + L0 * A10;

      GpuDetector::ReDistort(&px, &py, camera_matrix, distortion_coefficients);
      quad->p[(i + 1) & 3][0] = px;
      quad->p[(i + 1) & 3][1] = py;
    }
  }
}

// Tests that RefineEdges matches RefineEdgesReference bit for bit on a real
// image: on the quads the GPU fits in it, on those quads moved and reshaped a
// little, and on random quads, some of them hanging off the image and some
// with edges long enough to sample in several chunks.  Each runs
// without distortion, with the benchmark's fallback calibration, which fails
// to converge for much of the image, and with a real 8 parameter calibration.
TEST_F(AprilDetectionTest, RefineEdgesMatchesReference) {
  auto image = ReadImage("orin_capture_24_04/file/orin_capture_24_04.bfbs");
  const int width = image.message().cols();
  const int height = image.message().rows();
  cv::Mat gray_image;
  cv::cvtColor(ToMat(&image.message()), gray_image, cv::COLOR_YUV2GRAY_YUYV);
  const image_u8_t image_u8{
      .width = width,
      .height = height,
      .stride = width,
      .buf = gray_image.data,
  };

  apriltag_family_t *tag_family = tag36h11_create();
  apriltag_detector_t *tag_detector = MakeTagDetector(tag_family);
  ASSERT_EQ(tag_detector->quad_decimate, 2);

  std::vector<struct quad> quads;
  const auto add_quad = [&](const float corners[4][2], bool reversed_border) {
    struct quad quad = {};
    std::memcpy(quad.p, corners, sizeof(quad.p));
    quad.reversed_border = reversed_border;
    quads.push_back(quad);
  };

  std::vector<QuadCorners> fit_quads;
  {
    GpuDetector gpu_detector(
        width, height, tag_detector, create_camera_matrix(),
        create_distortion_coefficients_five(), vision::ImageFormat::YUYV422);
    gpu_detector.Detect(image.message().data()->data(), nullptr);
    fit_quads = gpu_detector.FitQuads();
  }
  ASSERT_GE(fit_quads.size(), 5u);

  std::mt19937 random(aos::testing::RandomSeed());
  std::uniform_real_distribution<float> jitter(-3, 3);
  for (const QuadCorners &fit_quad : fit_quads) {
    add_quad(fit_quad.corners, fit_quad.reversed_border);
    add_quad(fit_quad.corners, !fit_quad.reversed_border);
    for (int i = 0; i < 4; ++i) {
      float corners[4][2];
      for (int j = 0; j < 4; ++j) {
        corners[j][0] = fit_quad.corners[j][0] + jitter(random);
        corners[j][1] = fit_quad.corners[j][1] + jitter(random);
      }
      add_quad(corners, fit_quad.reversed_border);
    }
  }

  // Squares with a random center, size, and rotation, reshaped a little.  The
  // centers reach past the image so that some searches read outside it.
  std::uniform_real_distribution<float> center_x(-40, width + 40);
  std::uniform_real_distribution<float> center_y(-40, height + 40);
  std::uniform_real_distribution<float> half_size(8, 300);
  std::uniform_real_distribution<float> angle(0, 2 * numbers::pi_v<float>);
  std::bernoulli_distribution reversed_border;
  for (int i = 0; i < 1000; ++i) {
    const float x = center_x(random);
    const float y = center_y(random);
    const float size = half_size(random);
    const float theta = angle(random);
    float corners[4][2];
    for (int j = 0; j < 4; ++j) {
      const float corner_angle = theta + j * numbers::pi_v<float> / 2;
      corners[j][0] = x + size * std::cos(corner_angle) + jitter(random);
      corners[j][1] = y + size * std::sin(corner_angle) + jitter(random);
    }
    add_quad(corners, reversed_border(random));
  }

  // RefineEdges samples an edge in chunks of 64, and only edges over about
  // 520 px have more than one.  Squares of up to 1130 px sides, centered on the
  // image, reach three chunks with a partial last one.
  std::uniform_real_distribution<float> large_center_x(width * 0.3f,
                                                       width * 0.7f);
  std::uniform_real_distribution<float> large_center_y(height * 0.3f,
                                                       height * 0.7f);
  std::uniform_real_distribution<float> large_half_size(380, 800);
  size_t multi_chunk_edges = 0;
  for (int i = 0; i < 200; ++i) {
    const float x = large_center_x(random);
    const float y = large_center_y(random);
    const float size = large_half_size(random);
    const float theta = angle(random);
    float corners[4][2];
    for (int j = 0; j < 4; ++j) {
      const float corner_angle = theta + j * numbers::pi_v<float> / 2;
      corners[j][0] = x + size * std::cos(corner_angle) + jitter(random);
      corners[j][1] = y + size * std::sin(corner_angle) + jitter(random);
    }
    for (int j = 0; j < 4; ++j) {
      const float dx = corners[(j + 1) & 3][0] - corners[j][0];
      const float dy = corners[(j + 1) & 3][1] - corners[j][1];
      if (std::sqrt(dx * dx + dy * dy) / 8 > 64) {
        ++multi_chunk_edges;
      }
    }
    add_quad(corners, reversed_border(random));
  }
  EXPECT_GT(multi_chunk_edges, 400u);

  const CameraMatrix camera_matrix{
      .fx = 1000, .cx = width / 2.0, .fy = 1000, .cy = height / 2.0};
  const CameraMatrix fallback_camera_matrix{
      .fx = 893.7595, .cx = 645.47076, .fy = 893.22235, .cy = 388.15027};
  const DistCoeffs fallback_distortion{.k1 = -0.44902,
                                       .k2 = 0.248409,
                                       .p1 = -0.000537,
                                       .p2 = -0.000112,
                                       .k3 = -0.076989,
                                       .k4 = 0,
                                       .k5 = 0,
                                       .k6 = 0,
                                       .num_params = 5};
  const CameraMatrix real_camera_matrix{
      .fx = 957.48346, .cx = 778.72394, .fy = 957.3993, .cy = 628.59955};
  const DistCoeffs real_distortion{.k1 = 14.946887,
                                   .k2 = 21.288757,
                                   .p1 = 0.00048430284,
                                   .p2 = 0.00064143946,
                                   .k3 = 19.788067,
                                   .k4 = 14.776229,
                                   .k5 = 18.951693,
                                   .k6 = 20.182613,
                                   .num_params = 8};
  const std::tuple<std::string_view, CameraMatrix, DistCoeffs> calibrations[] =
      {
          {"no distortion", camera_matrix, DistCoeffs{.num_params = 5}},
          {"fallback", fallback_camera_matrix, fallback_distortion},
          {"real", real_camera_matrix, real_distortion},
      };

  // The fallback calibration covers UnDistort giving up, which it does at the
  // far corner of this image.
  {
    double u = width - 1, v = height - 1;
    EXPECT_FALSE(GpuDetector::UnDistort(&u, &v, &fallback_camera_matrix,
                                        &fallback_distortion));
  }

  // Check this with and without undoing the sRGB curve.
  const GpuDetector::EdgeLinearizationTable srgb =
      GpuDetector::SrgbEdgeLinearization();
  for (const auto &[name, calibration_matrix, distortion] : calibrations) {
    for (const GpuDetector::EdgeLinearizationTable *linearization :
         {static_cast<const GpuDetector::EdgeLinearizationTable *>(nullptr),
          &srgb}) {
      const std::string label =
          absl::StrCat(name, linearization ? ", linearized" : "");
      size_t moved = 0;
      for (const struct quad &input : quads) {
        struct quad expected = input;
        RefineEdgesReference(tag_detector, &image_u8, &expected,
                             &calibration_matrix, &distortion, linearization);
        struct quad actual = input;
        GpuDetector::RefineEdges(tag_detector, &image_u8, &actual,
                                 &calibration_matrix, &distortion,
                                 linearization);
        EXPECT_EQ(std::memcmp(expected.p, actual.p, sizeof(expected.p)), 0)
            << label << ": expected " << expected.p[0][0] << ", "
            << expected.p[0][1] << " ... got " << actual.p[0][0] << ", "
            << actual.p[0][1];
        if (std::memcmp(expected.p, input.p, sizeof(input.p)) != 0) {
          ++moved;
        }
      }
      // Most quads have enough gradient along every edge to move.
      EXPECT_GT(moved, quads.size() / 2) << label;
    }
  }

  apriltag_detector_destroy(tag_detector);
  tag36h11_destroy(tag_family);
}

// Tests that undoing the sRGB curve removes the bias from refined edges.
//
// The image is a dark square on a bright background, blurred by a pixel in
// linear light, and then sRGB encoded.  Without linearization, every side is
// found about half a pixel inside of the square.  With it, the sides are found
// on the square.
TEST(RefineEdgesLinearizationTest, UndoesTheSrgbBias) {
  constexpr int kSize = 200;
  constexpr double kSigma = 1.0;
  constexpr double kDark = 0.02;
  constexpr double kBright = 0.6;
  // The square's corners, clockwise in the image, where y is down.  In this
  // order, the search along each edge's normal goes from the dark inside to the
  // outside.
  double truth[4][2];
  const double angle = 0.17;
  for (int j = 0; j < 4; ++j) {
    const double corner_angle = angle + (j - 1.5) * numbers::pi / 2;
    truth[j][0] = 100.3 + 40 * numbers::sqrt2 * std::cos(corner_angle);
    truth[j][1] = 99.6 + 40 * numbers::sqrt2 * std::sin(corner_angle);
  }
  // Returns the signed distance from the square's edges, which is positive
  // outside.  This isn't exact near the corners, but edge refinement doesn't
  // sample there.
  const auto distance = [&](double x, double y) {
    double outside = -std::numeric_limits<double>::infinity();
    for (int j = 0; j < 4; ++j) {
      const double *a = truth[j];
      const double *b = truth[(j + 1) & 3];
      const double length = std::hypot(b[0] - a[0], b[1] - a[1]);
      // The outward normal, computed the same way as RefineEdges does.
      const double nx = (b[1] - a[1]) / length;
      const double ny = -(b[0] - a[0]) / length;
      outside = std::max(outside, (x - a[0]) * nx + (y - a[1]) * ny);
    }
    return outside;
  };
  // Draw the image.  Pixel (i, j) covers [i, i + 1) x [j, j + 1).  Its value is
  // the mean of 4x4 samples of the blurred light, sRGB encoded.
  std::vector<uint8_t> pixels(kSize * kSize);
  for (int j = 0; j < kSize; ++j) {
    for (int i = 0; i < kSize; ++i) {
      double light = 0;
      for (int sj = 0; sj < 4; ++sj) {
        for (int si = 0; si < 4; ++si) {
          const double d = distance(i + (si + 0.5) / 4, j + (sj + 0.5) / 4);
          light += kDark + (kBright - kDark) * 0.5 *
                               (1 + std::erf(d / (kSigma * numbers::sqrt2)));
        }
      }
      light /= 16;
      const double encoded = light <= 0.0031308
                                 ? 12.92 * light
                                 : 1.055 * std::pow(light, 1 / 2.4) - 0.055;
      pixels[j * kSize + i] = std::lround(255 * encoded);
    }
  }
  const image_u8_t image{
      .width = kSize, .height = kSize, .stride = kSize, .buf = pixels.data()};

  apriltag_family_t *tag_family = tag36h11_create();
  apriltag_detector_t *tag_detector = MakeTagDetector(tag_family);
  const CameraMatrix camera_matrix{
      .fx = 1000, .cx = kSize / 2.0, .fy = 1000, .cy = kSize / 2.0};
  const DistCoeffs distortion{.num_params = 5};
  const GpuDetector::EdgeLinearizationTable srgb =
      GpuDetector::SrgbEdgeLinearization();

  // Refines a quad which starts a little off from the square.  Returns the mean
  // distance between its corners and the square's, in pixels.
  const auto corner_error =
      [&](const GpuDetector::EdgeLinearizationTable *linearization) {
        struct quad quad = {};
        for (int j = 0; j < 4; ++j) {
          quad.p[j][0] = truth[j][0] + (j & 1 ? 0.6 : -0.5);
          quad.p[j][1] = truth[j][1] + (j & 2 ? -0.4 : 0.7);
        }
        GpuDetector::RefineEdges(tag_detector, &image, &quad, &camera_matrix,
                                 &distortion, linearization);
        double error = 0;
        for (int j = 0; j < 4; ++j) {
          error += std::hypot(quad.p[j][0] - truth[j][0],
                              quad.p[j][1] - truth[j][1]);
        }
        return error / 4;
      };
  const double gamma_error = corner_error(nullptr);
  const double linear_error = corner_error(&srgb);
  ABSL_LOG(INFO) << "Corners are off by " << gamma_error
                 << " px as encoded and " << linear_error << " px linearized";
  EXPECT_GT(gamma_error, 0.4);
  EXPECT_LT(linear_error, 0.1);

  apriltag_detector_destroy(tag_detector);
  tag36h11_destroy(tag_family);
}

// Runs a GpuDetector on synthetic YUYV images the size of the robot's cameras.
class SyntheticImageTest : public ::testing::Test {
 public:
  static constexpr size_t kWidth = 1600;
  static constexpr size_t kHeight = 1304;

  SyntheticImageTest()
      : tag_family_(tag16h5_create()),
        tag_detector_(MakeTagDetector(tag_family_)),
        gpu_detector_(kWidth, kHeight, tag_detector_, create_camera_matrix(),
                      create_distortion_coefficients_five(),
                      vision::ImageFormat::YUYV422) {}

  ~SyntheticImageTest() override {
    apriltag_detector_destroy(tag_detector_);
    free(tag_family_);
  }

  // Returns a YUYV image with every luma sample set to `y` and neutral chroma.
  static std::vector<uint8_t> UniformImage(uint8_t y) {
    std::vector<uint8_t> image(kWidth * kHeight * 2, 128);
    for (size_t i = 0; i < kWidth * kHeight; ++i) {
      image[2 * i] = y;
    }
    return image;
  }

  // Returns a white YUYV image with up to max_squares black squares of side
  // `square` every `pitch` pixels.  Every square is its own blob next to the
  // white one.
  static std::vector<uint8_t> GridImage(size_t square, size_t pitch,
                                        size_t max_squares = SIZE_MAX) {
    std::vector<uint8_t> image = UniformImage(255);
    const size_t offset = pitch / 4;
    size_t squares = 0;
    for (size_t y0 = offset; y0 + square <= kHeight; y0 += pitch) {
      for (size_t x0 = offset; x0 + square <= kWidth && squares < max_squares;
           x0 += pitch, ++squares) {
        for (size_t y = y0; y < y0 + square; ++y) {
          for (size_t x = x0; x < x0 + square; ++x) {
            image[2 * (y * kWidth + x)] = 0;
          }
        }
      }
    }
    return image;
  }

  // Runs one frame and checks CUDA has no error pending afterwards.
  void Detect(const std::vector<uint8_t> &image) {
    ASSERT_EQ(image.size(), kWidth * kHeight * 2);
    gpu_detector_.Detect(image.data(), nullptr);
    EXPECT_EQ(cudaDeviceSynchronize(), cudaSuccess);
    EXPECT_EQ(cudaPeekAtLastError(), cudaSuccess);
  }

 protected:
  apriltag_family_t *tag_family_;
  apriltag_detector_t *tag_detector_;
  GpuDetector gpu_detector_;
};

// Tests that a frame with nothing in it runs every stage with zero counts.
TEST_F(SyntheticImageTest, Blank) {
  for (int i = 0; i < 2; ++i) {
    Detect(UniformImage(128));
    EXPECT_EQ(gpu_detector_.NumBoundaryPoints(), 0);
    EXPECT_EQ(gpu_detector_.NumQuads(), 0);
    EXPECT_EQ(gpu_detector_.NumSelectedPairs(), 0);
    EXPECT_EQ(gpu_detector_.NumFitQuads(), 0);
    EXPECT_EQ(zarray_size(gpu_detector_.Detections()), 0);
    EXPECT_FALSE(gpu_detector_.last_frame_overflowed());
  }
}

// Tests that a frame with more blob pairs than kMaxBlobs is dropped rather than
// overrunning the per-blob buffers.
TEST_F(SyntheticImageTest, TooManyBlobs) {
  // 12 pixel squares on a 24 pixel pitch give 66 x 54 = 3564 black blobs, each
  // paired with the white background.  Past kMaxBlobs, the GPU stops counting
  // some of them.
  Detect(GridImage(12, 24));
  EXPECT_GT(static_cast<size_t>(gpu_detector_.NumQuads()),
            GpuDetector::kMaxBlobs);
  EXPECT_TRUE(gpu_detector_.last_frame_overflowed());
  EXPECT_EQ(gpu_detector_.NumSelectedPairs(), 0);
  EXPECT_EQ(gpu_detector_.NumFitQuads(), 0);
  EXPECT_EQ(zarray_size(gpu_detector_.Detections()), 0);

  // The next frame starts clean.
  Detect(UniformImage(128));
  EXPECT_FALSE(gpu_detector_.last_frame_overflowed());
  EXPECT_EQ(gpu_detector_.NumQuads(), 0);

  // kMaxBlobs pairs still fit, and one more is dropped.
  Detect(GridImage(12, 24, GpuDetector::kMaxBlobs));
  EXPECT_EQ(static_cast<size_t>(gpu_detector_.NumQuads()),
            GpuDetector::kMaxBlobs);
  EXPECT_FALSE(gpu_detector_.last_frame_overflowed());
  EXPECT_GT(gpu_detector_.NumFitQuads(), 0);

  Detect(GridImage(12, 24, GpuDetector::kMaxBlobs + 1));
  EXPECT_EQ(static_cast<size_t>(gpu_detector_.NumQuads()),
            GpuDetector::kMaxBlobs + 1);
  EXPECT_TRUE(gpu_detector_.last_frame_overflowed());
  EXPECT_EQ(gpu_detector_.NumFitQuads(), 0);
  EXPECT_EQ(zarray_size(gpu_detector_.Detections()), 0);

  // 10 pixel squares on a 16 pixel pitch give 100 x 81 = 8100 blob pairs, more
  // than the GPU's table of pairs holds.
  Detect(GridImage(10, 16));
  EXPECT_GT(static_cast<size_t>(gpu_detector_.NumQuads()),
            GpuDetector::kMaxBlobs);
  EXPECT_TRUE(gpu_detector_.last_frame_overflowed());
  EXPECT_EQ(gpu_detector_.NumFitQuads(), 0);
  EXPECT_EQ(zarray_size(gpu_detector_.Detections()), 0);

  // The table is empty again for the next frame.
  Detect(GridImage(12, 24, GpuDetector::kMaxBlobs));
  EXPECT_EQ(static_cast<size_t>(gpu_detector_.NumQuads()),
            GpuDetector::kMaxBlobs);
  EXPECT_FALSE(gpu_detector_.last_frame_overflowed());
  EXPECT_GT(gpu_detector_.NumFitQuads(), 0);
}

// Tests that selected_extents is empty past each frame's blob pairs, whether
// the frame before had more pairs, fewer, or overflowed.  BlobPairExtents only
// rewrites the entries either frame could have used.
TEST_F(SyntheticImageTest, SelectedExtentsEmptyPastPairs) {
  for (size_t squares :
       {size_t{10}, GpuDetector::kMaxBlobs, size_t{10}, size_t{1500},
        GpuDetector::kMaxBlobs + 1, size_t{700}, size_t{0}}) {
    Detect(GridImage(12, 24, squares));
    ASSERT_EQ(static_cast<size_t>(gpu_detector_.NumQuads()), squares);
    const size_t num_pairs =
        gpu_detector_.last_frame_overflowed() ? 0 : squares;
    const std::vector<MinMaxExtents> selected =
        gpu_detector_.CopyAllSelectedExtents();
    ASSERT_EQ(selected.size(), GpuDetector::kMaxBlobs);
    size_t selected_blobs = 0;
    for (size_t i = 0; i < selected.size(); ++i) {
      const MinMaxExtents &extents = selected[i];
      if (i < num_pairs) {
        selected_blobs += extents.count > 0;
        continue;
      }
      EXPECT_EQ(extents.min_x, 0) << " for extent " << i;
      EXPECT_EQ(extents.min_y, 0) << " for extent " << i;
      EXPECT_EQ(extents.max_x, 0) << " for extent " << i;
      EXPECT_EQ(extents.max_y, 0) << " for extent " << i;
      EXPECT_EQ(extents.starting_offset, 0u) << " for extent " << i;
      EXPECT_EQ(extents.count, 0u) << " for extent " << i;
      EXPECT_EQ(extents.gx_sum, 0) << " for extent " << i;
      EXPECT_EQ(extents.gy_sum, 0) << " for extent " << i;
      EXPECT_EQ(extents.pxgx_plus_pygy_sum, 0) << " for extent " << i;
    }
    // Every square is big enough to select.
    EXPECT_EQ(selected_blobs, num_pairs);
  }
}

// Tests that Detections() comes out in the same order every time, including
// among tags with the same id, although the decode threads finish the quads in
// a different order each time.
TEST_F(SyntheticImageTest, DetectionOrderRepeats) {
  constexpr size_t kScale = 12;
  constexpr size_t kPitch = 160;
  constexpr int kIds[] = {0, 1, 0, 2};
  std::vector<uint8_t> image = UniformImage(255);
  size_t num_tags = 0;
  for (size_t y0 = kPitch / 4; y0 + kPitch <= kHeight; y0 += kPitch) {
    for (size_t x0 = kPitch / 4; x0 + kPitch <= kWidth; x0 += kPitch) {
      image_u8_t *tag =
          apriltag_to_image(tag_family_, kIds[num_tags % std::size(kIds)]);
      for (size_t y = 0; y < tag->height * kScale; ++y) {
        for (size_t x = 0; x < tag->width * kScale; ++x) {
          image[2 * ((y0 + y) * kWidth + x0 + x)] =
              tag->buf[y / kScale * tag->stride + x / kScale];
        }
      }
      image_u8_destroy(tag);
      ++num_tags;
    }
  }

  std::vector<std::tuple<int, double, double>> first;
  for (int i = 0; i < 5; ++i) {
    Detect(image);
    const zarray_t *detections = gpu_detector_.Detections();
    std::vector<std::tuple<int, double, double>> order;
    for (int j = 0; j < zarray_size(detections); ++j) {
      apriltag_detection_t *det;
      zarray_get(const_cast<zarray_t *>(detections), j, &det);
      order.emplace_back(det->id, det->c[0], det->c[1]);
    }
    ASSERT_EQ(order.size(), num_tags);
    EXPECT_TRUE(std::is_sorted(order.begin(), order.end(),
                               [](const auto &a, const auto &b) {
                                 return std::get<0>(a) < std::get<0>(b);
                               }));
    if (i == 0) {
      first = std::move(order);
    } else {
      EXPECT_EQ(order, first) << ": detect " << i;
    }
  }
}

// Tests a 1920x1200 frame, a common global shutter camera size, where a blob
// can have more boundary points than the big-blob quad fit holds.  The frame
// has a tag and a black rectangle with a slot cut into it, whose outline has
// more than kMaxBlobPoints points but no more than 2 * (width + height).  The
// rectangle must be rejected as too big to be a tag, and the tag still found.
TEST(LargeImageTest, Detect1920x1200) {
  constexpr size_t kWidth = 1920;
  constexpr size_t kHeight = 1200;
  static_assert(2 * (kWidth + kHeight) > kMaxBlobPoints);
  absl::FlagSaver flag_saver;
  absl::SetFlag(&FLAGS_use_neon, false);

  apriltag_family_t *tag_family = tag16h5_create();
  apriltag_detector_t *tag_detector = MakeTagDetector(tag_family);

  std::vector<uint8_t> image(kWidth * kHeight, 255);
  constexpr int kId = 3;
  constexpr size_t kScale = 32;
  constexpr size_t kTagX = 64;
  constexpr size_t kTagY = 64;
  image_u8_t *tag = apriltag_to_image(tag_family, kId);
  const double tag_center_x = kTagX + tag->width * kScale / 2.0;
  const double tag_center_y = kTagY + tag->height * kScale / 2.0;
  for (size_t y = 0; y < tag->height * kScale; ++y) {
    for (size_t x = 0; x < tag->width * kScale; ++x) {
      image[(kTagY + y) * kWidth + kTagX + x] =
          tag->buf[y / kScale * tag->stride + x / kScale];
    }
  }
  image_u8_destroy(tag);
  // A 1408x1072 rectangle is 4960 pixels around, and the slot's sides add
  // 1232 more.
  constexpr size_t kRectX0 = 448, kRectX1 = 1856;
  constexpr size_t kRectY0 = 64, kRectY1 = 1136;
  constexpr size_t kSlotX0 = 1120, kSlotX1 = 1184;
  constexpr size_t kSlotY0 = kRectY1 - 616;
  for (size_t y = kRectY0; y < kRectY1; ++y) {
    for (size_t x = kRectX0; x < kRectX1; ++x) {
      if (y < kSlotY0 || x < kSlotX0 || x >= kSlotX1) {
        image[y * kWidth + x] = 0;
      }
    }
  }

  GpuDetector gpu_detector(
      kWidth, kHeight, tag_detector, create_camera_matrix(),
      create_distortion_coefficients_five(), vision::ImageFormat::MONO8);
  for (const bool stage_timing : {false, true}) {
    SCOPED_TRACE(stage_timing ? "stage timing" : "graph");
    gpu_detector.set_stage_timing(stage_timing);
    gpu_detector.Detect(image.data(), nullptr);
    EXPECT_EQ(cudaDeviceSynchronize(), cudaSuccess);
    EXPECT_EQ(cudaPeekAtLastError(), cudaSuccess);
    ASSERT_FALSE(gpu_detector.last_frame_overflowed());

    uint32_t max_count = 0;
    for (const MinMaxExtents &extents : gpu_detector.CopyExtents()) {
      max_count = std::max(max_count, extents.count);
    }
    EXPECT_GT(max_count, kMaxBlobPoints);
    EXPECT_LE(max_count, 2 * (kWidth + kHeight));
    for (const auto &selected : gpu_detector.CopySelectedExtents()) {
      EXPECT_LE(selected.count, kMaxBlobPoints);
    }

    const zarray_t *detections = gpu_detector.Detections();
    ASSERT_EQ(zarray_size(detections), 1);
    apriltag_detection_t *det;
    zarray_get(const_cast<zarray_t *>(detections), 0, &det);
    EXPECT_EQ(det->id, kId);
    EXPECT_EQ(det->hamming, 0);
    EXPECT_NEAR(det->c[0], tag_center_x, 1.0);
    EXPECT_NEAR(det->c[1], tag_center_y, 1.0);
  }

  apriltag_detector_destroy(tag_detector);
  tag16h5_destroy(tag_family);
}

// Tests the quad fits exactly on points with the same angle, which real frames
// have few of, and fewer where FixAngleTies() hands one warp's or chunk's
// points to the next.  Each black bar has a white slot cut into it from its
// left end, and the slot's top edge is the middle row of the bar's outline.
// Far from the bar's center, the points along that edge are so nearly in line
// with it that they share angles in runs, which mix diagonal and straight
// neighbours out of the order the GPU finds them in.  The bars' widths put
// their runs at various positions in their sorted points.
TEST(AngleTieTest, MatchesReference) {
  constexpr int kWidth = 1600;
  constexpr int kHeight = 1304;
  cv::Mat image(kHeight, kWidth, CV_8UC2, cv::Scalar(255, 128));
  // Sets the luma of decimated pixels [x0, x1) x [y0, y1).
  const auto fill = [&image](int x0, int x1, int y0, int y1, uint8_t luma) {
    for (int y = 2 * y0; y < 2 * y1; ++y) {
      for (int x = 2 * x0; x < 2 * x1; ++x) {
        image.at<cv::Vec2b>(y, x)[0] = luma;
      }
    }
  };
  constexpr int kBarHeight = 30;
  constexpr int kBars = 13;
  for (int bar = 0; bar < kBars; ++bar) {
    const int width = 260 + 36 * bar;
    constexpr int x0 = 50;
    const int y0 = 6 + 50 * bar;
    fill(x0, x0 + width, y0, y0 + kBarHeight, 0);
    fill(x0, x0 + width / 2 - 50, y0 + kBarHeight / 2, y0 + kBarHeight / 2 + 2,
         255);
  }

  CudaAprilTagDetector cuda_detector(kWidth, kHeight);
  for (const bool stage_timing : {false, true}) {
    SCOPED_TRACE(stage_timing ? "stage timing" : "graph");
    cuda_detector.set_stage_timing(stage_timing);
    cuda_detector.DetectGPU(image);
    const AngleTies ties = cuda_detector.CheckQuadFitsExactly();
    EXPECT_GT(ties.radix_sorted, 0u);
    EXPECT_GT(ties.warp_starts, 0u);
    EXPECT_GT(ties.chunk_starts, 0u);
  }
}

// The labels LabelImage gives a thresholded image, and the size at each label.
struct ReferenceLabels {
  std::vector<uint32_t> labels;
  std::map<uint32_t, uint32_t> sizes;
};

// Labels a thresholded image on the CPU from the definition rather than the
// GPU's algorithm.  255 pixels are 8 way connected, 0 pixels 4 way, and each
// component is labeled with the smallest node index of its pixels.  The node of
// a 255 pixel is its 2x2 block's top left pixel, of a 0 pixel in the left
// column the bottom left pixel, and of a 0 pixel in the right column the bottom
// right pixel.  A 127 pixel is labeled with its own index in a block of only
// 127s, and with 0 otherwise.
ReferenceLabels ReferenceLabelImage(const std::vector<uint8_t> &image,
                                    size_t rows, size_t cols) {
  std::vector<uint32_t> parent(rows * cols);
  std::iota(parent.begin(), parent.end(), 0);
  auto find = [&](uint32_t n) {
    while (parent[n] != n) {
      parent[n] = parent[parent[n]];
      n = parent[n];
    }
    return n;
  };
  auto join = [&](uint32_t a, uint32_t b) {
    a = find(a);
    b = find(b);
    parent[std::max(a, b)] = std::min(a, b);
  };
  for (size_t y = 0; y < rows; ++y) {
    for (size_t x = 0; x < cols; ++x) {
      const uint8_t v = image[y * cols + x];
      if (v != 0 && v != 255) {
        continue;
      }
      const uint32_t i = y * cols + x;
      if (x > 0 && image[i - 1] == v) {
        join(i, i - 1);
      }
      if (y > 0 && image[i - cols] == v) {
        join(i, i - cols);
      }
      if (v == 255 && y > 0) {
        if (x > 0 && image[i - cols - 1] == v) {
          join(i, i - cols - 1);
        }
        if (x + 1 < cols && image[i - cols + 1] == v) {
          join(i, i - cols + 1);
        }
      }
    }
  }

  auto node = [&](size_t x, size_t y) -> uint32_t {
    const size_t block_x = x & ~size_t{1};
    const size_t block_y = y & ~size_t{1};
    if (image[y * cols + x] == 255) {
      return block_y * cols + block_x;
    }
    return (block_y + 1) * cols + x;
  };
  std::map<uint32_t, uint32_t> smallest_node;
  for (size_t y = 0; y < rows; ++y) {
    for (size_t x = 0; x < cols; ++x) {
      const uint8_t v = image[y * cols + x];
      if (v == 0 || v == 255) {
        auto [it, inserted] =
            smallest_node.emplace(find(y * cols + x), node(x, y));
        it->second = std::min(it->second, node(x, y));
      }
    }
  }

  ReferenceLabels result;
  result.labels.resize(rows * cols);
  for (size_t y = 0; y < rows; ++y) {
    for (size_t x = 0; x < cols; ++x) {
      const uint8_t v = image[y * cols + x];
      uint32_t label;
      if (v == 0 || v == 255) {
        label = smallest_node[find(y * cols + x)];
        ++result.sizes[label];
      } else {
        const size_t block_x = x & ~size_t{1};
        const size_t block_y = y & ~size_t{1};
        bool all_127 = true;
        for (size_t j = 0; j < 2; ++j) {
          for (size_t i = 0; i < 2; ++i) {
            const uint8_t w = image[(block_y + j) * cols + block_x + i];
            all_127 = all_127 && w != 0 && w != 255;
          }
        }
        label = all_127 ? y * cols + x : 0;
        result.sizes.emplace(label, 0);
      }
      result.labels[y * cols + x] = label;
    }
  }
  return result;
}

// Thresholded images which stress the connectivity rules, the tile edges, and
// the image edges.
std::vector<std::vector<uint8_t>> LabelTestImages(size_t rows, size_t cols) {
  std::vector<std::vector<uint8_t>> result;
  std::mt19937 random(aos::testing::RandomSeed());
  auto uniform = [&](uint8_t v) {
    return std::vector<uint8_t>(rows * cols, v);
  };
  for (uint8_t v : {0, 127, 255}) {
    result.push_back(uniform(v));
  }
  // Noise, with and without 127s mixed in.
  for (int percent_255 : {5, 50, 95}) {
    for (bool with_127 : {false, true}) {
      std::vector<uint8_t> image = uniform(0);
      for (uint8_t &p : image) {
        p = static_cast<int>(random() % 100) < percent_255 ? 255 : 0;
        if (with_127 && random() % 5 == 0) {
          p = 127;
        }
      }
      result.push_back(std::move(image));
    }
  }
  // Checkerboards, including squares which line up with the 32 pixel tiles
  // and ones which don't.
  for (size_t square : {1, 2, 3, 16, 31, 32, 33}) {
    std::vector<uint8_t> image = uniform(0);
    for (size_t y = 0; y < rows; ++y) {
      for (size_t x = 0; x < cols; ++x) {
        image[y * cols + x] = ((x / square + y / square) % 2) ? 255 : 0;
      }
    }
    result.push_back(std::move(image));
  }
  // 1 pixel lines of each color: diagonals both ways, and straight lines on
  // either side of the tile edges.
  for (uint8_t line : {0, 255}) {
    std::vector<uint8_t> image = uniform(255 - line);
    for (size_t y = 0; y < rows; ++y) {
      for (size_t x = 0; x < cols; ++x) {
        if ((x + y) % 7 == 0 || (x + 3 * cols - y) % 9 == 0 || x % 32 == 31 ||
            y % 32 == 0) {
          image[y * cols + x] = line;
        }
      }
    }
    result.push_back(std::move(image));
  }
  // A 1 pixel wall spiralling in, so one component winds through many tiles
  // and rows.
  for (uint8_t wall : {0, 255}) {
    std::vector<uint8_t> image = uniform(255 - wall);
    size_t x0 = 0, y0 = 0, x1 = cols - 1, y1 = rows - 1;
    while (x0 + 2 <= x1 && y0 + 2 <= y1) {
      for (size_t x = x0; x <= x1; ++x) {
        image[y0 * cols + x] = wall;
        image[y1 * cols + x] = wall;
      }
      for (size_t y = y0; y <= y1; ++y) {
        image[y * cols + x1] = wall;
        if (y >= y0 + 2) {
          image[y * cols + x0] = wall;
        }
      }
      x0 += 2;
      y0 += 2;
      x1 -= 2;
      y1 -= 2;
      if (x0 <= x1 && y0 <= y1) {
        image[(y0 - 1) * cols + x0] = wall;
      }
    }
    result.push_back(std::move(image));
  }
  // Diagonal-only 255s with 127 between, and each kind of top left block.
  {
    std::vector<uint8_t> image = uniform(127);
    for (size_t y = 0; y < rows; ++y) {
      for (size_t x = 0; x < cols; ++x) {
        if ((x + y) % 2 == 0) {
          image[y * cols + x] = random() % 2 ? 255 : 0;
        }
      }
    }
    result.push_back(std::move(image));
  }
  for (uint8_t top_left : {0, 127, 255}) {
    std::vector<uint8_t> image = uniform(127);
    for (uint8_t &p : image) {
      p = std::array<uint8_t, 3>{0, 127, 255}[random() % 3];
    }
    image[0] = top_left;
    image[1] = 127;
    image[cols] = 127;
    image[cols + 1] = 127;
    result.push_back(std::move(image));
  }
  return result;
}

// The points LabelImage finds between the blobs of a thresholded image with
// the reference labels, as sorted keys.  Each pixel off the image's edge has a
// point with each of the pixel right of it and the 3 below it which has the
// other color, when both of their blobs have kMinBlobPixels or more, except
// the one across to the pixel below and left when the pixel on the left has a
// point at the same place between the same blobs.
std::vector<uint64_t> ReferenceBoundaryPoints(const std::vector<uint8_t> &image,
                                              const ReferenceLabels &reference,
                                              size_t rows, size_t cols) {
  auto value = [&](size_t x, size_t y) { return image[y * cols + x]; };
  auto label = [&](size_t x, size_t y) {
    return reference.labels[y * cols + x];
  };
  auto big = [&](size_t x, size_t y) {
    return reference.sizes.at(label(x, y)) >= kMinBlobPixels;
  };
  std::vector<uint64_t> result;
  for (size_t y = 1; y + 1 < rows; ++y) {
    for (size_t x = 1; x + 1 < cols; ++x) {
      const uint8_t v0 = value(x, y);
      if (v0 == 127 || !big(x, y)) {
        continue;
      }
      const std::array<std::pair<size_t, size_t>, 4> neighbors{
          {{x + 1, y}, {x + 1, y + 1}, {x, y + 1}, {x - 1, y + 1}}};
      for (size_t i = 0; i < neighbors.size(); ++i) {
        const auto [x1, y1] = neighbors[i];
        const uint8_t v1 = value(x1, y1);
        if (v0 + v1 != 255 || !big(x1, y1)) {
          continue;
        }
        // The left pixel's point with the pixel below this one.
        if (i == 3 && x != 1 && value(x - 1, y) != 127 &&
            value(x, y + 1) != 127 && value(x - 1, y) != value(x, y + 1) &&
            big(x - 1, y) && big(x, y + 1)) {
          continue;
        }
        QuadBoundaryPoint point;
        point.set_rep0(std::min(label(x, y), label(x1, y1)));
        point.set_rep1(std::max(label(x, y), label(x1, y1)));
        point.set_base_xy(x, y);
        point.set_dxy(i);
        point.set_black_to_white(v1 > v0);
        result.push_back(point.key);
      }
    }
  }
  std::sort(result.begin(), result.end());
  return result;
}

// Tests that LabelImage matches the reference labels, the reference sizes at
// every label, and the reference points, on images of several sizes, with and
// without writing the labels.  The sizes include partial tiles, down to a
// single block wide or tall, so the pixels around a tile cross the image's
// edge every way they can.  The scratch and output memory starts as garbage
// and carries over between images, like it does between frames, so a call
// which left a root listed would break the next.
TEST(LabelImageTest, MatchesReference) {
  CudaStream stream;
  std::mt19937 random(aos::testing::RandomSeed());
  for (auto [rows, cols] : std::vector<std::pair<size_t, size_t>>{{652, 800},
                                                                  {70, 100},
                                                                  {32, 32},
                                                                  {2, 66},
                                                                  {36, 2},
                                                                  {4, 4},
                                                                  {34, 34},
                                                                  {64, 96},
                                                                  {70, 30},
                                                                  {30, 70}}) {
    const size_t blocks = rows / 2 * cols / 2;
    GpuMemory<uint8_t> input(rows * cols);
    GpuMemory<uint32_t> labels(rows * cols);
    GpuMemory<uint32_t> sizes(rows * cols);
    GpuMemory<uint32_t> tile_roots(blocks);
    GpuMemory<uint32_t> forest(rows * cols);
    GpuMemory<uint32_t> roots(3 * blocks);
    GpuMemory<uint32_t> num_roots(1);
    GpuMemory<uint64_t> points(
        std::max<size_t>(1, (rows - 2) * (cols - 2) * 4));
    GpuMemory<uint32_t> num_points(1);
    std::vector<uint32_t> garbage(rows * cols);
    for (uint32_t &g : garbage) {
      g = random();
    }
    labels.MemcpyFrom(garbage.data());
    sizes.MemcpyFrom(garbage.data());
    forest.MemcpyFrom(garbage.data());
    tile_roots.MemcpyFrom(garbage.data());
    roots.MemcpyFrom(garbage.data());
    const uint32_t zero = 0;
    num_roots.MemcpyFrom(&zero);
    const LabelScratch scratch{
        .tile_roots = tile_roots.get(),
        .forest = forest.get(),
        .roots = roots.get(),
        .num_roots = num_roots.get(),
    };

    int image_index = 0;
    for (const std::vector<uint8_t> &image : LabelTestImages(rows, cols)) {
      const ReferenceLabels expected = ReferenceLabelImage(image, rows, cols);
      const std::vector<uint64_t> expected_points =
          ReferenceBoundaryPoints(image, expected, rows, cols);
      input.MemcpyFrom(image.data());
      for (const bool write_labels : {false, true}) {
        SCOPED_TRACE(::testing::Message()
                     << cols << "x" << rows << " image " << image_index
                     << (write_labels ? " with" : " without") << " labels");
        num_points.MemcpyFrom(&zero);
        LabelImage(GpuImage<uint8_t>{input.get(), rows, cols, cols},
                   GpuImage<uint32_t>{sizes.get(), rows, cols, cols},
                   write_labels ? labels.get() : nullptr, scratch, points.get(),
                   num_points.get(), stream.get());
        ASSERT_EQ(cudaStreamSynchronize(stream.get()), cudaSuccess);

        size_t mismatches = 0;
        if (write_labels) {
          const std::vector<uint32_t> gpu_labels = labels.Copy();
          for (size_t i = 0; i < rows * cols && mismatches < 10; ++i) {
            if (gpu_labels[i] != expected.labels[i]) {
              ADD_FAILURE()
                  << "Label at (" << i % cols << ", " << i / cols << "), pixel "
                  << static_cast<int>(image[i]) << ", is " << gpu_labels[i]
                  << ", expected " << expected.labels[i];
              ++mismatches;
            }
          }
        }
        const std::vector<uint32_t> gpu_sizes = sizes.Copy();
        for (const auto &[label, size] : expected.sizes) {
          if (gpu_sizes[label] != size && mismatches < 10) {
            ADD_FAILURE() << "Size at " << label << " is " << gpu_sizes[label]
                          << ", expected " << size;
            ++mismatches;
          }
        }
        ASSERT_EQ(mismatches, 0u);

        const uint32_t num_gpu_points = num_points.Copy()[0];
        ASSERT_LE(num_gpu_points, points.size());
        std::vector<uint64_t> gpu_points = points.Copy(num_gpu_points);
        std::sort(gpu_points.begin(), gpu_points.end());
        ASSERT_EQ(gpu_points.size(), expected_points.size());
        for (size_t i = 0; i < gpu_points.size(); ++i) {
          ASSERT_EQ(gpu_points[i], expected_points[i])
              << ": point " << i << " of " << gpu_points.size();
        }
      }
      ++image_index;
    }
  }
}

#if defined(__aarch64__)
// Tests the production path: a MONO8 image thresholded on the CPU with NEON,
// read from host memory registered with CUDA.  fatal_neon_threshold.cc is all
// other platforms get, so this only runs on arm64.
TEST_F(AprilDetectionTest, NeonMono8) {
  absl::FlagSaver flag_saver;
  absl::SetFlag(&FLAGS_use_neon, true);
  DetectRegisteredMono8(0);
}
#endif

// Tests a MONO8 image thresholded on the GPU, read from host memory registered
// with CUDA.  A flatbuffer only aligns the image to 4 bytes, so the image also
// starts 4 bytes past an 8 byte boundary.
TEST_F(AprilDetectionTest, GpuMono8) {
  absl::FlagSaver flag_saver;
  absl::SetFlag(&FLAGS_use_neon, false);
  for (size_t offset : {0, 4}) {
    SCOPED_TRACE("offset " + std::to_string(offset));
    DetectRegisteredMono8(offset);
  }
}

// Tests the GPU MONO8 threshold in the CUDA graph, which reads the image
// address Detect() writes before each launch.  Two images alternate, so the
// address changes between launches, and each goes through the graph and
// through launching each stage.  Both must agree with each other and with
// aprilrobotics.
TEST_F(AprilDetectionTest, GpuMono8GraphAlternatesImages) {
  absl::FlagSaver flag_saver;
  absl::SetFlag(&FLAGS_use_neon, false);
  auto front = ReadImage("orin_capture_24_04/file/orin_capture_24_04.bfbs");
  auto side =
      ReadImage("orin_capture_24_04_side/file/orin_capture_24_04_side.bfbs");
  const RegisteredMono8 images[2] = {{front.message(), 0}, {side.message(), 0}};
  ASSERT_EQ(images[0].image().size(), images[1].image().size());

  CudaAprilTagDetector cuda_detector(images[0].image().cols,
                                     images[0].image().rows, tag36h11_create(),
                                     vision::ImageFormat::MONO8);
  cuda_detector.set_undistort(true);
  cuda_detector.SetCameraFourConstants();

  for (size_t i = 0; i < 8; ++i) {
    const size_t image_index = i % 2;
    const bool stage_timing = (i / 2) % 2 == 1;
    SCOPED_TRACE("detect " + std::to_string(i) + ", image " +
                 std::to_string(image_index) +
                 (stage_timing ? ", stage timing" : ", graph"));
    const RegisteredMono8 &image = images[image_index];
    cuda_detector.set_stage_timing(stage_timing);
    cuda_detector.DetectGPU(image.image(), image.image_device());
    cuda_detector.CheckSameAsLastDetect(image_index);

    // measure_gpu_time is off, but stage timing still records the start of
    // the "Memcpy" stage.
    EXPECT_TRUE(std::isnan(cuda_detector.GpuTimeMs()));
    if (stage_timing) {
      const auto &stages = cuda_detector.StageTimesMs();
      auto memcpy_stage = std::find_if(
          stages.begin(), stages.end(),
          [](const auto &stage) { return stage.first == "Memcpy"; });
      ASSERT_NE(memcpy_stage, stages.end());
      EXPECT_GE(memcpy_stage->second, 0.0f);
    }

    cuda_detector.DetectCPU(image.image().clone());
    cuda_detector.Check(image.image().clone());
  }

  cuda_detector.set_measure_gpu_time(true);
  cuda_detector.set_stage_timing(false);
  cuda_detector.DetectGPU(images[0].image(), images[0].image_device());
  EXPECT_GT(cuda_detector.GpuTimeMs(), 0.0f);
}

}  // namespace frc::apriltag::testing
