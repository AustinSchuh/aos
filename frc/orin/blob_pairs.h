#ifndef FRC_ORIN_BLOB_PAIRS_H_
#define FRC_ORIN_BLOB_PAIRS_H_

#include <algorithm>
#include <cstdint>

#include "frc/orin/apriltag_types.h"
#include "frc/orin/cuda.h"
#include "frc/orin/line_fit_filter.h"
#include "frc/orin/points.h"

// Groups the points between blobs by the pair of blobs they are between, for
// fitting a quad to each pair.  The comment at the top of blob_pairs.cc says
// how.
namespace frc::apriltag {

// The pairs of blobs with points between them, in an open addressing hash
// table keyed by rep01(), and the order the kernels after BinBlobPairs put
// them in.  Between frames, every slot is empty and every count is zero.
// The comment at the top of blob_pairs.cc describes how they use it.
struct BlobPairTable {
  // Twice as many as fit downstream, so a frame which fits always has room.
  static constexpr uint32_t kSlotBits = 12;
  static constexpr uint32_t kSlots = 1 << kSlotBits;
  static_assert(kSlots == 2 * IndexPoint::kMaxBlobs);

  // The fields of a slot are in separate arrays, rather than an array of
  // structs, because that is faster.  Many warps add to the same big blob's
  // slot at once, and with its sums next to each other in a struct,
  // BinBlobPairs took 40% longer on an Orin.
  //
  // Each slot's rep01(), or 0 when it is empty.  No pair has a rep01() of 0,
  // since rep1 is bigger than rep0.
  unsigned long long keys[kSlots];
  // The same sums of each pair's points as MinMaxExtents holds.
  unsigned long long pxgx_plus_pygy_sums[kSlots];
  uint32_t counts[kSlots];
  uint32_t min_xs[kSlots];
  uint32_t max_xs[kSlots];
  uint32_t min_ys[kSlots];
  uint32_t max_ys[kSlots];
  int32_t gx_sums[kSlots];
  int32_t gy_sums[kSlots];

  // The first kMaxBlobs pairs, in the order BinBlobPairs claimed their slots,
  // as rep01() << kSlotBits | slot.
  uint64_t pairs[IndexPoint::kMaxBlobs];
  // Each pair's rank by rep01(), which is its blob index, by slot.
  uint16_t slot_ranks[kSlots];
  // How many of each blob's selected points have been placed.
  uint32_t cursors[IndexPoint::kMaxBlobs];

  // The number of pairs BinBlobPairs found, and of points LabelImage found.
  uint32_t num_pairs;
  uint32_t num_points;
  // Nonzero if BinBlobPairs could not fit every pair.
  uint32_t overflow;
  // The frame's point count and whether it overflowed, for the kernels after
  // BlobPairExtents, which zeros the counts above for the next frame.
  uint32_t frame_num_points;
  uint32_t frame_overflowed;
  // How many of selected_extents' leading entries may hold a blob.  The rest
  // are empty, so BlobPairExtents skips them.
  uint32_t num_nonempty_selected_extents;
};

// Selects blobs which are big enough, not too big, and have the right color in
// the middle.
class SelectBlobs {
 public:
  SelectBlobs(apriltag_size_t tag_width, bool reversed_border,
              bool normal_border, apriltag_size_t min_cluster_pixels,
              apriltag_size_t max_cluster_pixels)
      : tag_width_(tag_width),
        reversed_border_(reversed_border),
        normal_border_(normal_border),
        min_cluster_pixels_(std::max<apriltag_size_t>(24u, min_cluster_pixels)),
        max_cluster_pixels_(max_cluster_pixels) {}

  // Returns true if the blob passes the size and dot product checks and is
  // worth further consideration.
  __host__ __device__ __forceinline__ bool operator()(
      MinMaxExtents extents) const {
    if (extents.count < min_cluster_pixels_) {
      return false;
    }
    if (extents.count > max_cluster_pixels_) {
      return false;
    }

    // Area must also be reasonable.
    if (static_cast<apriltag_size_t>(extents.max_x - extents.min_x) *
            static_cast<apriltag_size_t>(extents.max_y - extents.min_y) <
        tag_width_) {
      return false;
    }

    // And the right side must be inside.
    const bool quad_reversed_border = extents.dot() < 0.0f;
    if (!reversed_border_ && quad_reversed_border) {
      return false;
    }
    if (!normal_border_ && !quad_reversed_border) {
      return false;
    }

    return true;
  }

  apriltag_size_t tag_width_;

  bool reversed_border_;
  bool normal_border_;
  apriltag_size_t min_cluster_pixels_;
  apriltag_size_t max_cluster_pixels_;
};

// Each of these launches the kernel for one step on stream, in this order.

// Sums up the points between blobs by blob pair in pairs, and replaces each
// point's key with its pair's slot << 32 | its point_bits().
void BinBlobPairs(BlobPairTable *pairs, uint64_t *points, CudaStream *stream);

// Numbers the blob pairs in the order sorting their points by pair would put
// them in, and moves their sums to extents in that order.
void RankBlobPairs(BlobPairTable *pairs, MinMaxExtents *extents,
                   CudaStream *stream);

// Picks the blobs worth fitting quads to with select_blobs, and works out where
// their points go.  Fills in extents' starting offsets, writes
// selected_extents, and reports on the frame in the last 4 pointers.
void BlobPairExtents(BlobPairTable *pairs, const SelectBlobs &select_blobs,
                     MinMaxExtents *extents, MinMaxExtents *selected_extents,
                     int *num_selected_points, uint32_t *overflow,
                     uint32_t *num_blob_pairs, uint32_t *num_boundary_points,
                     CudaStream *stream);

// Copies the selected blobs' points, with their angles, to each blob's range of
// selected_points.
void ScatterSelectedPoints(const uint64_t *points, BlobPairTable *pairs,
                           const MinMaxExtents *extents,
                           const MinMaxExtents *selected_extents,
                           IndexPoint *selected_points, CudaStream *stream);

}  // namespace frc::apriltag

#endif  // FRC_ORIN_BLOB_PAIRS_H_
