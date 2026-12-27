#include "frc/orin/blob_pairs.h"

#include <cub/block/block_scan.cuh>
#include <cuda/atomic>
#include <numbers>

namespace frc::apriltag {
namespace {

// How the points between blobs get grouped by blob pair:
//
// Fitting quads needs the points between each pair of touching blobs together,
// in order around the pair.  LabelImage finds the points in no particular
// order.  A frame has around 200k points but at most kMaxBlobs pairs, so
// instead of sorting the points by pair, this sorts the pairs, works out where
// each one's points go, and moves each point straight there.
//
// A point is 64 bits the whole way.  The low 24 are its point_bits(), which say
// where it is and which way the color changes, and never change.  The high 40
// say which pair it is from:
//
//   Written by             Array                  High 40 bits
//   LabelImage             boundary_points        the blobs' labels, rep01()
//   BinBlobPairs           boundary_points        the pair's BlobPairTable slot
//   ScatterSelectedPoints  selected_blobs         the pair's blob index, and
//                                                 the angle around the pair
//   The quad fits          the sorted points      the same
//
// The steps, and the order the points are in after each:
//
//   1. LabelImage appends each point it finds to boundary_points.  There are no
//      gaps between points, but the pairs are all mixed together.
//   2. BinBlobPairs sums the points into a hash table with a slot per pair, and
//      replaces the labels in each point with the pair's slot.  The points
//      don't move.
//   3. RankBlobPairs numbers each pair by how many pairs have a smaller
//      rep01().  They all differ, so every pair gets its own number, which is
//      its blob index from here on.  It moves the sums to extents[blob index],
//      and empties the table.  The points aren't touched.
//   4. BlobPairExtents picks the pairs which could be tags, and prefix sums
//      their counts to give each one a range of selected_blobs, in blob index
//      order.  The points aren't touched.
//   5. ScatterSelectedPoints looks up each point's blob index by its slot, and
//      copies the points of the selected pairs into their ranges.  This is
//      where each pair's points become contiguous, but they are in no
//      particular order within the pair.  The other pairs' points are dropped.
//   6. The quad fit kernels in line_fit_filter.cc each take one pair at a time,
//      and start by sorting its range by angle.
//
// That is the points' final state: each pair's in order around it.  The sorted
// points of most pairs only exist in the shared memory of the block fitting the
// pair.  Those of pairs too big for that, or of every pair with
// keep_intermediates, are in the same range of sorted_selected_blobs.  Pair i's
// range is the selected_extents[i].count points from
// selected_extents[i].starting_offset on, and the ranges are in blob index
// order with no gaps.
//
// Steps 1 and 5 claim places with atomics, so the order they leave points in
// changes from run to run.  Step 6 breaks ties in angle with AngleTieKey(),
// which no two of a pair's points share, so the final order doesn't.
//
// No launch is sized by the number of points or pairs, so the host doesn't wait
// for them.  A frame with more than kMaxBlobs pairs has every pair filtered out
// in step 4, which also empties the table for the next frame.

// Returns the slot a blob pair's search starts at in a BlobPairTable.
__device__ __forceinline__ uint32_t BlobPairHash(uint64_t rep01) {
  return (rep01 * 0x9e3779b97f4a7c15ull) >> (64 - BlobPairTable::kSlotBits);
}

// Swaps key from 0 to rep01 if it is 0, and returns what it was.  atomicCAS is
// sequentially consistent at system scope under clang, which fences all of
// memory every time, and nothing here needs more than a relaxed swap.
__device__ __forceinline__ unsigned long long SwapIfEmpty(
    unsigned long long &key, unsigned long long rep01) {
  unsigned long long old_key = 0;
  cuda::atomic_ref<unsigned long long, cuda::thread_scope_device>(key)
      .compare_exchange_strong(old_key, rep01, cuda::memory_order_relaxed);
  return old_key;
}

// Returns the slot holding rep01 in pairs, claiming an empty one if none does,
// or -1 if the frame overflows first.
__device__ int FindBlobPair(BlobPairTable *pairs, uint64_t rep01) {
  uint32_t slot = BlobPairHash(rep01);
  for (uint32_t probe = 0; probe < BlobPairTable::kSlots; ++probe) {
    const unsigned long long key = SwapIfEmpty(pairs->keys[slot], rep01);
    if (key == rep01) {
      return slot;
    }
    if (key == 0) {
      const uint32_t index = atomicAdd(&pairs->num_pairs, 1);
      if (index < IndexPoint::kMaxBlobs) {
        pairs->pairs[index] = (rep01 << BlobPairTable::kSlotBits) | slot;
      } else {
        atomicOr(&pairs->overflow, 1);
      }
      return slot;
    }
    // Nothing reads the table of a frame which overflows, so stop rather than
    // search through a full table.
    if (probe % 8 == 7 &&
        *static_cast<volatile uint32_t *>(&pairs->overflow) != 0) {
      return -1;
    }
    slot = (slot + 1) % BlobPairTable::kSlots;
  }
  atomicOr(&pairs->overflow, 1);
  return -1;
}

// Adds some of a blob pair's points to its slot in pairs.
__device__ __forceinline__ void AddToBlobPair(BlobPairTable *pairs,
                                              uint32_t slot, uint32_t count,
                                              uint32_t min_x, uint32_t max_x,
                                              uint32_t min_y, uint32_t max_y,
                                              int32_t gx_sum, int32_t gy_sum,
                                              int32_t pxgx_plus_pygy_sum) {
  atomicAdd(&pairs->counts[slot], count);
  atomicMin(&pairs->min_xs[slot], min_x);
  atomicMax(&pairs->max_xs[slot], max_x);
  atomicMin(&pairs->min_ys[slot], min_y);
  atomicMax(&pairs->max_ys[slot], max_y);
  if (gx_sum != 0) {
    atomicAdd(&pairs->gx_sums[slot], gx_sum);
  }
  if (gy_sum != 0) {
    atomicAdd(&pairs->gy_sums[slot], gy_sum);
  }
  if (pxgx_plus_pygy_sum != 0) {
    // Adding the sign extended sum unsigned is the same as adding it signed.
    atomicAdd(&pairs->pxgx_plus_pygy_sums[slot],
              static_cast<unsigned long long>(
                  static_cast<int64_t>(pxgx_plus_pygy_sum)));
  }
}

// Returns the sum, minimum, and maximum of value over the warp.
__device__ __forceinline__ uint32_t WarpSum(uint32_t value) {
#if __CUDA_ARCH__ >= 800
  return __reduce_add_sync(0xffffffffu, value);
#else
  for (int i = 16; i > 0; i /= 2) {
    value += __shfl_xor_sync(0xffffffffu, value, i);
  }
  return value;
#endif
}
__device__ __forceinline__ uint32_t WarpMin(uint32_t value) {
#if __CUDA_ARCH__ >= 800
  return __reduce_min_sync(0xffffffffu, value);
#else
  for (int i = 16; i > 0; i /= 2) {
    value = min(value, __shfl_xor_sync(0xffffffffu, value, i));
  }
  return value;
#endif
}
__device__ __forceinline__ uint32_t WarpMax(uint32_t value) {
#if __CUDA_ARCH__ >= 800
  return __reduce_max_sync(0xffffffffu, value);
#else
  for (int i = 16; i > 0; i /= 2) {
    value = max(value, __shfl_xor_sync(0xffffffffu, value, i));
  }
  return value;
#endif
}

// The sums of some of a blob pair's points, as in MinMaxExtents.
struct BlobPairSums {
  uint32_t count;
  uint32_t min_x;
  uint32_t max_x;
  uint32_t min_y;
  uint32_t max_y;
  int32_t gx_sum;
  int32_t gy_sum;
  // A warp's points sum to well under 2^31.
  int32_t pxgx_plus_pygy_sum;
};

constexpr int kBinThreads = 256;

// Sums up the points between blobs by blob pair in pairs, and replaces each
// point's key with its pair's slot << 32 | its point_bits().  Each warp takes
// 32 points at a time, and the first lane with points from each pair sums them
// up and adds them to the pair's slot.
//
// This is its own kernel so LabelAndDiff keeps few enough registers to hide
// its loads behind other blocks.
__global__ void __launch_bounds__(kBinThreads)
    BinBlobPairsKernel(BlobPairTable *pairs, uint64_t *points) {
  const uint32_t num_points = pairs->num_points;
  const uint32_t lane = threadIdx.x % 32;
  // Whole warps go around together.
  for (uint32_t i = blockIdx.x * kBinThreads + threadIdx.x;
       i - lane < num_points; i += gridDim.x * kBinThreads) {
    QuadBoundaryPoint point;
    if (i < num_points) {
      point.key = points[i];
    }
    // No point has a rep01() of 0.
    const uint64_t key = point.rep01();
    const uint32_t x = point.x();
    const uint32_t y = point.y();
    const int32_t gx = point.gx();
    const int32_t gy = point.gy();

    BlobPairSums first_sums{};
    bool first = false;
    uint32_t first_lane = lane;
    uint32_t pending = __ballot_sync(0xffffffffu, key != 0);
    while (pending != 0) {
      const uint32_t leader = __ffs(pending) - 1;
      const bool member = key == __shfl_sync(0xffffffffu, key, leader);
      const uint32_t members = __ballot_sync(0xffffffffu, member);
      pending &= ~members;
      const BlobPairSums sums{
          .count = static_cast<uint32_t>(__popc(members)),
          .min_x = WarpMin(member ? x : 0xffffffffu),
          .max_x = WarpMax(member ? x : 0),
          .min_y = WarpMin(member ? y : 0xffffffffu),
          .max_y = WarpMax(member ? y : 0),
          .gx_sum = static_cast<int32_t>(
              WarpSum(member ? static_cast<uint32_t>(gx) : 0)),
          .gy_sum = static_cast<int32_t>(
              WarpSum(member ? static_cast<uint32_t>(gy) : 0)),
          .pxgx_plus_pygy_sum = static_cast<int32_t>(WarpSum(
              member ? static_cast<uint32_t>(static_cast<int32_t>(x) * gx +
                                             static_cast<int32_t>(y) * gy)
                     : 0)),
      };
      if (lane == leader) {
        first_sums = sums;
        first = true;
      }
      if (member) {
        first_lane = leader;
      }
    }
    // Every pair's first lane adds its sums at once, so the warp waits on the
    // table once.
    int slot = 0;
    if (first) {
      slot = FindBlobPair(pairs, key);
      if (slot >= 0) {
        AddToBlobPair(pairs, slot, first_sums.count, first_sums.min_x,
                      first_sums.max_x, first_sums.min_y, first_sums.max_y,
                      first_sums.gx_sum, first_sums.gy_sum,
                      first_sums.pxgx_plus_pygy_sum);
      }
    }
    slot = __shfl_sync(0xffffffffu, max(slot, 0), first_lane);
    if (key != 0) {
      points[i] = (static_cast<uint64_t>(slot) << 32) | point.point_bits();
    }
  }
}

// Returns a point with its angle around its blob's center.
__device__ __forceinline__ IndexPoint AddTheta(IndexPoint a,
                                               const MinMaxExtents &extents) {
  float theta =
      (atan2f(a.y() - extents.cy(), a.x() - extents.cx()) + std::numbers::pi) *
      8e6;
  long long int theta_int = llrintf(theta);

  a.set_theta(std::max<long long int>(0, theta_int));
  return a;
}

// Empties a slot of pairs.
__device__ __forceinline__ void EmptyBlobPair(BlobPairTable *pairs,
                                              uint32_t slot) {
  pairs->keys[slot] = 0;
  pairs->pxgx_plus_pygy_sums[slot] = 0;
  pairs->counts[slot] = 0;
  pairs->min_xs[slot] = 0xffffffffu;
  pairs->max_xs[slot] = 0;
  pairs->min_ys[slot] = 0xffffffffu;
  pairs->max_ys[slot] = 0;
  pairs->gx_sums[slot] = 0;
  pairs->gy_sums[slot] = 0;
}

constexpr int kRankThreads = 256;
// The blob pairs each RankBlobPairs block ranks, one per lane.
constexpr int kRankPairsPerBlock = 32;

// Ranks the blob pairs by rep01(), which puts them in the order sorting their
// points by it would, records each pair's rank, and moves its sums from the
// table to its extents, leaving the table empty for the next frame.  Each warp
// counts the smaller pairs among its share of them.
//
// This compares every pair to every other, which is fine for so few.  Even with
// kMaxBlobs pairs, each thread only makes 256 comparisons, all in shared
// memory. On typical frames, the whole kernel takes about 0.016 ms on an Orin.
__global__ void __launch_bounds__(kRankThreads)
    RankBlobPairsKernel(BlobPairTable *pairs, MinMaxExtents *extents) {
  __shared__ uint64_t keys[IndexPoint::kMaxBlobs];
  __shared__ uint32_t ranks[kRankPairsPerBlock];
  const uint32_t num_pairs = pairs->num_pairs;
  // Nothing reads the ranks of a frame which overflows.
  if (num_pairs > IndexPoint::kMaxBlobs || pairs->overflow != 0 ||
      blockIdx.x * kRankPairsPerBlock >= num_pairs) {
    return;
  }
  for (uint32_t i = threadIdx.x; i < num_pairs; i += kRankThreads) {
    keys[i] = pairs->pairs[i];
  }
  if (threadIdx.x < kRankPairsPerBlock) {
    ranks[threadIdx.x] = 0;
  }
  __syncthreads();

  // The rep01()s are in the high bits and all differ, so the keys sort by them.
  const uint32_t lane = threadIdx.x % kRankPairsPerBlock;
  const uint32_t pair = blockIdx.x * kRankPairsPerBlock + lane;
  const uint64_t key = pair < num_pairs ? keys[pair] : 0;
  uint32_t rank = 0;
  for (uint32_t i = threadIdx.x / kRankPairsPerBlock; i < num_pairs;
       i += kRankThreads / kRankPairsPerBlock) {
    rank += keys[i] < key;
  }
  atomicAdd(&ranks[lane], rank);
  __syncthreads();

  if (threadIdx.x < kRankPairsPerBlock && pair < num_pairs) {
    const uint32_t slot = key & (BlobPairTable::kSlots - 1);
    const uint32_t rank = ranks[lane];
    pairs->slot_ranks[slot] = rank;
    // BlobPairExtents fills in the starting offset.
    extents[rank] = MinMaxExtents{
        .min_x = static_cast<uint16_t>(pairs->min_xs[slot]),
        .min_y = static_cast<uint16_t>(pairs->min_ys[slot]),
        .max_x = static_cast<uint16_t>(pairs->max_xs[slot]),
        .max_y = static_cast<uint16_t>(pairs->max_ys[slot]),
        .starting_offset = 0,
        .count = pairs->counts[slot],
        .gx_sum = pairs->gx_sums[slot],
        .gy_sum = pairs->gy_sums[slot],
        .pxgx_plus_pygy_sum =
            static_cast<int64_t>(pairs->pxgx_plus_pygy_sums[slot]),
    };
    EmptyBlobPair(pairs, slot);
  }
}

constexpr int kExtentsThreads = 1024;
constexpr int kExtentsPerThread = IndexPoint::kMaxBlobs / kExtentsThreads;
static_assert(kExtentsPerThread * kExtentsThreads == IndexPoint::kMaxBlobs);
// Each thread zeros its cursors with one uint2 store.
static_assert(kExtentsPerThread == 2);
static_assert(offsetof(BlobPairTable, cursors) % sizeof(uint2) == 0);

static_assert(sizeof(MinMaxExtents) % sizeof(uint4) == 0);

// Stores value with one 16 byte store.  Clang copies a uint4 as two 8 byte
// halves, so this builds a new one from its fields.
__device__ __forceinline__ void StoreUint4(uint4 value, uint4 *destination) {
  *destination = make_uint4(value.x, value.y, value.z, value.w);
}

// Stores kBytes of source to a 16 byte aligned destination as uint4s.  The
// structs here are only 8 byte aligned, so the compiler stores them 8 bytes at
// a time.
template <size_t kBytes>
__device__ __forceinline__ void StoreAsUint4s(const void *source,
                                              void *destination) {
  static_assert(kBytes % sizeof(uint4) == 0);
  uint4 words[kBytes / sizeof(uint4)];
  memcpy(words, source, kBytes);
#pragma unroll
  for (size_t i = 0; i < kBytes / sizeof(uint4); ++i) {
    StoreUint4(words[i], reinterpret_cast<uint4 *>(destination) + i);
  }
}

// Fills in each blob pair's starting offset in extents, where sorting the
// points by pair would put it, and writes the extents of the selected blobs,
// with their offsets once the rest are left out.  selected_extents covers all
// kMaxBlobs blobs, and those past the last pair are zero.  Then reports on
// the frame and zeros the table's counts for the next one.
__global__ void __launch_bounds__(kExtentsThreads)
    BlobPairExtentsKernel(BlobPairTable *pairs, SelectBlobs select_blobs,
                          MinMaxExtents *extents,
                          MinMaxExtents *selected_extents,
                          int *num_selected_points, uint32_t *overflow,
                          uint32_t *num_blob_pairs,
                          uint32_t *num_boundary_points) {
  typedef cub::BlockScan<unsigned long long, kExtentsThreads> BlockScan;
  __shared__ typename BlockScan::TempStorage scan_storage;

  const uint32_t num_pairs = pairs->num_pairs;
  const uint32_t num_points = pairs->num_points;
  // selected_extents and the other per-blob buffers only hold kMaxBlobs blobs,
  // and there is no good way to pick which to keep, so a frame with more has
  // every blob filtered out.
  const bool overflowed =
      num_pairs > IndexPoint::kMaxBlobs || pairs->overflow != 0;

  MinMaxExtents blob[kExtentsPerThread] = {};
  // Each blob's number of points in the low 32 bits, and its number of
  // selected points in the high 32.
  unsigned long long counts[kExtentsPerThread];
#pragma unroll
  for (int i = 0; i < kExtentsPerThread; ++i) {
    const uint32_t rank = threadIdx.x * kExtentsPerThread + i;
    counts[i] = 0;
    if (!overflowed && rank < num_pairs) {
      blob[i] = extents[rank];
      counts[i] =
          blob[i].count | (static_cast<unsigned long long>(
                               select_blobs(blob[i]) ? blob[i].count : 0)
                           << 32);
    }
  }
  unsigned long long offsets[kExtentsPerThread];
  unsigned long long total;
  BlockScan(scan_storage).ExclusiveSum(counts, offsets, total);

  // Entries past both this frame's pairs and the last frame's are still
  // empty.
  const uint32_t num_selected_extents = std::min<uint32_t>(
      IndexPoint::kMaxBlobs,
      std::max(num_pairs, pairs->num_nonempty_selected_extents));
#pragma unroll
  for (int i = 0; i < kExtentsPerThread; ++i) {
    const uint32_t rank = threadIdx.x * kExtentsPerThread + i;
    if (!overflowed && rank < num_pairs) {
      blob[i].starting_offset = offsets[i] & 0xffffffffu;
      StoreAsUint4s<sizeof(MinMaxExtents)>(&blob[i], &extents[rank]);
    }
    if (rank < num_selected_extents) {
      // Past the pairs, every field is zero, the same every frame.
      MinMaxExtents selected{};
      selected.min_x = blob[i].min_x;
      selected.min_y = blob[i].min_y;
      selected.max_x = blob[i].max_x;
      selected.max_y = blob[i].max_y;
      selected.count = counts[i] >> 32;
      selected.starting_offset = rank < num_pairs ? offsets[i] >> 32 : 0;
      StoreAsUint4s<sizeof(MinMaxExtents)>(&selected, &selected_extents[rank]);
    }
  }
  reinterpret_cast<uint2 *>(pairs->cursors)[threadIdx.x] = make_uint2(0, 0);

  // RankBlobPairs emptied every slot of a frame which fits.  One which
  // overflows may have taken slots it could not list.
  if (overflowed) {
    for (uint32_t slot = threadIdx.x; slot < BlobPairTable::kSlots;
         slot += kExtentsThreads) {
      EmptyBlobPair(pairs, slot);
    }
  }
  // Every thread has read the counts.
  __syncthreads();
  if (threadIdx.x == 0) {
    *num_selected_points = overflowed ? 0 : total >> 32;
    *overflow = overflowed;
    *num_blob_pairs = num_pairs;
    *num_boundary_points = num_points;
    pairs->frame_num_points = num_points;
    pairs->frame_overflowed = overflowed;
    pairs->num_nonempty_selected_extents = overflowed ? 0 : num_pairs;
    pairs->num_pairs = 0;
    pairs->num_points = 0;
    pairs->overflow = 0;
  }
}

constexpr int kScatterThreads = 256;

// Writes each selected blob's points, with their angles, to its range of
// selected_points, in no particular order within the blob.
__global__ void __launch_bounds__(kScatterThreads)
    ScatterSelectedPointsKernel(const uint64_t *points, BlobPairTable *pairs,
                                const MinMaxExtents *extents,
                                const MinMaxExtents *selected_extents,
                                IndexPoint *selected_points) {
  if (pairs->frame_overflowed) {
    return;
  }
  const uint32_t num_points = pairs->frame_num_points;
  const uint32_t lane = threadIdx.x % 32;
  const uint32_t lanes_below = (1u << lane) - 1;
  constexpr uint32_t kNoBlob = 0xffffffffu;
  // Whole warps go around together, for __match_any_sync.
  for (uint32_t i = blockIdx.x * kScatterThreads + threadIdx.x;
       i - lane < num_points; i += gridDim.x * kScatterThreads) {
    uint32_t blob_index = kNoBlob;
    uint32_t starting_offset = 0;
    IndexPoint point;
    if (i < num_points) {
      const uint64_t boundary_point = points[i];
      const uint32_t index = pairs->slot_ranks[boundary_point >> 32];
      const MinMaxExtents selected = selected_extents[index];
      if (selected.count > 0) {
        blob_index = index;
        starting_offset = selected.starting_offset;
        point = AddTheta(IndexPoint(index, boundary_point & 0xffffff),
                         extents[index]);
      }
    }
    // The first lane with points from a blob claims space for all of them.
    const uint32_t peers = __match_any_sync(0xffffffffu, blob_index);
    uint32_t position = 0;
    if (blob_index != kNoBlob && (peers & lanes_below) == 0) {
      position = atomicAdd(&pairs->cursors[blob_index], __popc(peers));
    }
    position = __shfl_sync(0xffffffffu, position, __ffs(peers) - 1) +
               __popc(peers & lanes_below);
    if (blob_index != kNoBlob) {
      selected_points[starting_offset + position] = point;
    }
  }
}

}  // namespace

void BinBlobPairs(BlobPairTable *pairs, uint64_t *points, CudaStream *stream) {
  // Only the GPU knows the number of points, so the grid fills the GPU once and
  // loops over them.
  static const int kBlocks = ResidentBlocks(BinBlobPairsKernel, kBinThreads);
  BinBlobPairsKernel<<<kBlocks, kBinThreads, 0, stream->get()>>>(pairs, points);
}

void RankBlobPairs(BlobPairTable *pairs, MinMaxExtents *extents,
                   CudaStream *stream) {
  RankBlobPairsKernel<<<IndexPoint::kMaxBlobs / kRankPairsPerBlock,
                        kRankThreads, 0, stream->get()>>>(pairs, extents);
}

void BlobPairExtents(BlobPairTable *pairs, const SelectBlobs &select_blobs,
                     MinMaxExtents *extents, MinMaxExtents *selected_extents,
                     int *num_selected_points, uint32_t *overflow,
                     uint32_t *num_blob_pairs, uint32_t *num_boundary_points,
                     CudaStream *stream) {
  BlobPairExtentsKernel<<<1, kExtentsThreads, 0, stream->get()>>>(
      pairs, select_blobs, extents, selected_extents, num_selected_points,
      overflow, num_blob_pairs, num_boundary_points);
}

void ScatterSelectedPoints(const uint64_t *points, BlobPairTable *pairs,
                           const MinMaxExtents *extents,
                           const MinMaxExtents *selected_extents,
                           IndexPoint *selected_points, CudaStream *stream) {
  // Only the GPU knows the number of points, so the grid fills the GPU once and
  // loops over them.
  static const int kBlocks =
      ResidentBlocks(ScatterSelectedPointsKernel, kScatterThreads);
  ScatterSelectedPointsKernel<<<kBlocks, kScatterThreads, 0, stream->get()>>>(
      points, pairs, extents, selected_extents, selected_points);
}

}  // namespace frc::apriltag
