#ifndef FRC_ORIN_LINE_FIT_FILTER_H_
#define FRC_ORIN_LINE_FIT_FILTER_H_

#include <array>
#include <bit>
#include <cmath>

#include "cuda_runtime.h"
#include "device_launch_parameters.h"
#include "frc/orin/cuda.h"
#include "frc/orin/points.h"

namespace frc::apriltag {

// Class to hold the extents of a blob of points.
struct MinMaxExtents {
  // Min and max coordinates (in non-decimated coordinates)
  uint16_t min_x;
  uint16_t min_y;
  uint16_t max_x;
  uint16_t max_y;

  // The starting offset of this blob of points in the vector holding all the
  // points.
  uint32_t starting_offset;

  // The number of points in the blob.
  uint32_t count;

  // The dot product is:
  //  dot = sum( (px - cx) * gx) + (py - cy) * gy )
  //
  // We can split this up into:
  //  dot = sum(px * gx + py * gy) - cx * sum(gx) - cy * sum(gy)
  //
  // Which can be calculated without knowing the center.
  //
  // Since p and g are all integers, we can sum them into integers too so we
  // don't lose precision.
  int32_t gx_sum;
  int32_t gy_sum;

  int64_t pxgx_plus_pygy_sum;

  // Center location of the blob using the aprilrobotics algorithm.
  __host__ __device__ float cx() const {
    return (min_x + max_x) * 0.5f + 0.05118f;
  }
  __host__ __device__ float cy() const {
    return (min_y + max_y) * 0.5f + -0.028581f;
  }

  __host__ __device__ float dot() const {
    return static_cast<float>(pxgx_plus_pygy_sum * 2 -
                              (min_x + max_x) * gx_sum -
                              (min_y + max_y) * gy_sum) *
               0.5f -
           0.05118f * static_cast<float>(gx_sum) +
           0.028581f * static_cast<float>(gy_sum);
  }
};

// The largest image width and height the detector takes, which keeps the line
// fit moments from overflowing.
constexpr uint32_t kMaxImageDimension = 1936;
// The most points a blob can have, since each is sorted in one block's shared
// memory.
constexpr uint32_t kMaxBlobPoints = 6144;
// A point's weight is its gradient's magnitude + 1, rounded down, which is at
// most hypot(255, 255) + 1.
constexpr uint64_t kMaxPointW = 361;

// The largest Mx or My a blob can have fits in a uint32_t.  This also keeps
// Covariance() from overflowing.
static_assert(kMaxPointW * kMaxBlobPoints * kMaxImageDimension <
              (uint64_t{1} << 32));
// 8 W^2 fits in an int64_t for a whole blob.
static_assert(8 * (kMaxPointW * kMaxBlobPoints) *
                  (kMaxPointW * kMaxBlobPoints) <
              (uint64_t{1} << 63));
// One point's Mxx, Mxy and Myy fit in the int32_t they are computed in.
static_assert(kMaxPointW * kMaxImageDimension * kMaxImageDimension <
              (uint64_t{1} << 31));
// Points hold their decimated coordinates in 10 bits.
static_assert(kMaxImageDimension / 2 <= 1024);

struct LineFitPoint {
  // TODO(austin): How much precision do we actually need?  The less, the
  // faster...  The less memory too, the faster.
  //
  // Is it the double's or the memory which makes us slow?  Could probably bit
  // pack ints in here...
  int64_t Mxx;
  int64_t Myy;
  int64_t Mxy;
  // The sums of W * (x + 1) and W * (y + 1), which fit because of
  // kMaxImageDimension.
  uint32_t Mx;
  uint32_t My;
  int32_t W;
  uint32_t blob_index;
};

// Aligning the struct to 16 bytes would pad it to 48 bytes and add 20% to
// every buffer and read.
static_assert(sizeof(LineFitPoint) == 40);
static_assert(alignof(LineFitPoint) == 8);

struct LineFitMoments {
  // See LineFitPoint for more info.
  uint32_t Mx;
  uint32_t My;
  int32_t W;
  int64_t Mxx;
  int64_t Myy;
  int64_t Mxy;
  int N;  // how many points are included in the set?
};

// The covariance of some points' positions, times W^2.
struct LineFitCovariance {
  int64_t Cxx;
  int64_t Cxy;
  int64_t Cyy;
};

// Returns the covariance of the points in moments.
//
// The products can be over 2^63, so they are unsigned, which makes them wrap
// instead of being undefined.  The differences are still exact, because they
// fit.  Positions within a range of kMaxImageDimension have a variance of at
// most kMaxImageDimension^2 / 4, so Cxx + Cyy is at most
// (W * kMaxImageDimension)^2 / 2.  W * kMaxImageDimension is under 2^32 (see
// the static_assert above), so that is under 2^63.  Cxx - Cyy and 2 * Cxy are
// never further from 0 than Cxx + Cyy, so callers can compute those too.
__host__ __device__ inline LineFitCovariance Covariance(
    const LineFitMoments &moments) {
  const uint64_t Mx = moments.Mx;
  const uint64_t My = moments.My;
  const uint64_t W = moments.W;
  return LineFitCovariance{
      .Cxx = static_cast<int64_t>(static_cast<uint64_t>(moments.Mxx) * W -
                                  Mx * Mx),
      .Cxy = static_cast<int64_t>(static_cast<uint64_t>(moments.Mxy) * W -
                                  Mx * My),
      .Cyy = static_cast<int64_t>(static_cast<uint64_t>(moments.Myy) * W -
                                  My * My),
  };
}

// Fits a line to the points in moments, the way aprilrobotics' fit_line() does.
// lineparam01, if not null, gets the points' middle, and lineparam23, if not
// null, the line's unit normal.  err gets the sum of the squared errors, and
// mse their mean.
__host__ __device__ inline void FitLine(const LineFitMoments &moments,
                                        double *lineparam01,
                                        double *lineparam23, double *err,
                                        double *mse) {
  const auto [Cxx, Cxy, Cyy] = Covariance(moments);

  // Pose it as an eigenvalue problem.
  //
  // TODO(austin): Are floats good enough?  Hard to tell what the "right answer"
  // actually is...
  const float hypot_cached = std::hypotf((Cxx - Cyy), 2 * Cxy);
  // 8 W^2 is an exact int64_t (see kMaxPointW), so converting it to float
  // rounds it once.
  const float eight_w_squared = static_cast<float>(
      static_cast<int64_t>(moments.W) * static_cast<int64_t>(moments.W) * 8);
  const float eig_small = (Cxx + Cyy - hypot_cached) / eight_w_squared;

  if (lineparam01) {
    lineparam01[0] =
        static_cast<float>(moments.Mx) / static_cast<float>(moments.W * 2);
    lineparam01[1] =
        static_cast<float>(moments.My) / static_cast<float>(moments.W * 2);
  }
  if (lineparam23) {
    // These don't match the originals at all, but the math should come out
    // right.  n{xy}{12} end up being multiplied by 8 W^2, and we compare the
    // square but use hypot on nx, ny directly.  (and let the W^2 term come out
    // as common to both the hypot and nxy terms.)
    const float nx1 = static_cast<float>(Cxx - Cyy) - hypot_cached;
    const float ny1 = 2 * Cxy;
    const float M1 = nx1 * nx1 + ny1 * ny1;
    const float nx2 = 2 * Cxy;
    const float ny2 = static_cast<float>(Cyy - Cxx) - hypot_cached;
    const float M2 = nx2 * nx2 + ny2 * ny2;

    float nx, ny;
    if (M1 > M2) {
      nx = nx1;
      ny = ny1;
    } else {
      nx = nx2;
      ny = ny2;
    }

    float length = std::hypotf(nx, ny);
    lineparam23[0] = nx / length;
    lineparam23[1] = ny / length;
  }

  // sum of squared errors
  *err = moments.N * eig_small;

  // mean squared error
  *mse = eig_small;
}

std::ostream &operator<<(std::ostream &os,
                         const frc::apriltag::LineFitMoments &moments);

struct Peak {
  static constexpr uint16_t kNoPeak() { return 0xffff; }
  float error;
  // Point index.
  uint32_t filtered_point_index;
  // 0xffff if this isn't a peak, otherwise the blob index.
  uint16_t blob_index;
};

constexpr std::array<float, 7> FilterCoefficients() {
  return std::array<float, 7>{
      0.01110899634659290314, 0.13533528149127960205, 0.60653066635131835938,
      1.00000000000000000000, 0.60653066635131835938, 0.13533528149127960205,
      0.01110899634659290314,
  };
}

struct FitQuad {
  uint16_t blob_index;
  bool valid;
  uint16_t indices[4];
  LineFitMoments moments[4];
};

// The selected blobs with points, split by which kernel fits their quads, each
// list in blob order.
struct BlobWorkList {
  uint32_t num_tiny_blobs;
  uint32_t num_small_blobs;
  uint32_t num_big_blobs;
  uint16_t tiny_blobs[IndexPoint::kMaxBlobs];
  uint16_t small_blobs[IndexPoint::kMaxBlobs];
  uint16_t big_blobs[IndexPoint::kMaxBlobs];
};

// One block fits each selected blob's quad.  Blobs with up to
// kMaxTinyBlobPoints points get a FitTinyBlobQuads block each, those with up to
// kMaxSmallBlobPoints a FitSmallBlobQuads block each, and the few bigger ones
// share the FitBigBlobQuads blocks.  Most blobs are tiny, and a block with a
// thread for each of their points leaves room for twice as many blocks as a
// small blob's.
constexpr uint32_t kMaxTinyBlobPoints = 128;
constexpr uint32_t kMaxSmallBlobPoints = 2048;
// FitSmallBlobQuads keeps the sorted points, line fit points, and errors of
// blobs with up to this many points in shared memory from the sort to the quad
// fit, and bigger ones use BlobQuadFitArgs' buffers.  4 blocks still fit in an
// Orin SM's shared memory, and bigger limits measured no faster.
constexpr uint32_t kMaxSharedBlobPoints = 256;

// What the blob quad fits read, and where they write.
struct BlobQuadFitArgs {
  // ListBlobs() writes it, and the quad fits read it.
  BlobWorkList *work_list;
  // The selected blobs' points, each blob's in the range its entry of
  // selected_extents gives, and the extents, one per blob.
  const IndexPoint *selected_blobs;
  const MinMaxExtents *selected_extents;
  // The decimated image, for each point's weight.
  const uint8_t *decimated_image;
  int decimated_width;
  int decimated_height;

  // Each point's sorted point, line fit point, error, filtered error, and
  // peak, in selected_blobs' order.  Blobs with too many points to keep in
  // shared memory use the first four as scratch.  With keep_intermediates,
  // every blob writes all five, for the debug methods.  Without it, nothing
  // writes peaks, which may be null.
  IndexPoint *sorted_points;
  LineFitPoint *line_fit_points;
  double *errs;
  double *filtered_errs;
  Peak *peaks;
  bool keep_intermediates;

  // No blob has more points than this, which is at most kMaxBlobPoints.
  uint32_t max_blob_points;
  // The quad fit's parameters, as in apriltag_quad_thresh.  nmaxima must be
  // 10, which the kernels are compiled for.
  int nmaxima;
  float max_line_fit_mse;
  double cos_critical_rad;

  // Each blob's quad fit, in its own slot, and whether it is valid.
  FitQuad *fit_quads;
  bool *fit_quad_valid;
};

// Lists the selected blobs with points in work_list, and marks every other
// blob's quad fit invalid.  The quad fits read the list, so this goes first.
void ListBlobs(const BlobQuadFitArgs &args, CudaStream *stream);

// Fits a quad to each blob on the work list, the way aprilrobotics' fit_quad
// does: sorts its points by angle around it, fits a line around each point,
// filters the fits' errors, and fits the quad from the best nmaxima peaks of
// the filtered errors.  FitTinyBlobQuads() covers the tiny blobs and
// FitSmallBlobQuads() the small ones, with a block for each, and
// FitBigBlobQuads() the few big ones.  The three write different blobs, so they
// can run in parallel.
void FitTinyBlobQuads(const BlobQuadFitArgs &args, CudaStream *stream);
void FitSmallBlobQuads(const BlobQuadFitArgs &args, CudaStream *stream);
void FitBigBlobQuads(const BlobQuadFitArgs &args, CudaStream *stream);

// Returns the priority of each FitBigBlobQuads() launch in graph.
std::vector<int> BigBlobQuadFitPriorities(const CudaGraph &graph);

// Returns a key which orders peaks the way a stable cub radix sort by error
// does: by error, then by index.  cub compares floats by their bits, with -0.0
// equal to +0.0.
__host__ __device__ inline uint64_t PeakSortKey(float error, uint32_t index) {
  uint32_t bits = std::bit_cast<uint32_t>(error);
  if (bits == 0x80000000u) {
    bits = 0;
  }
  // Negative floats order backwards by their bits, and below positive ones.
  bits ^= (bits & 0x80000000u) ? 0xffffffffu : 0x80000000u;
  return (static_cast<uint64_t>(bits) << 32) | index;
}

// Returns a key which orders doubles the way < does, with -0.0 equal to +0.0,
// so comparing keys as integers picks the same minimum as comparing the
// doubles.  NaNs get keys too, but < doesn't order them.
__host__ __device__ inline uint64_t DoubleOrderKey(double d) {
  uint64_t bits = std::bit_cast<uint64_t>(d);
  if (bits == 0x8000000000000000ull) {
    bits = 0;
  }
  // Negative doubles order backwards by their bits, and below positive ones.
  bits ^= (bits & 0x8000000000000000ull) ? 0xffffffffffffffffull
                                         : 0x8000000000000000ull;
  return bits;
}

// Returns the m0, m1, m2, m3 indices for the provided index.  The index is the
// inner loop number when you process the 4 for loops in order and count.  See
// FilterTest.Unrank for an example.
//
// This lets us distribute work amoung the cuda threads and get back the index.
__host__ __device__ std::tuple<uint, uint, uint, uint> Unrank(uint i);
// The max number of work elements for a max maxes of 10.
constexpr size_t MaxRankedIndex() { return 210; }

// Returns Unrank(i) for every i, packed as m0 | m1 << 8 | m2 << 16 | m3 << 24,
// the table the quad fit's threads look their combination up in.
std::array<uint32_t, MaxRankedIndex()> PackedUnrank();

}  // namespace frc::apriltag

#endif  // FRC_ORIN_LINE_FIT_FILTER_H_
