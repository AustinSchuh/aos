// Copyright (c) 2020, the YACCLAB contributors, as
// shown by the AUTHORS file. All rights reserved.
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file.
//
// See
// https://iris.unimore.it/bitstream/11380/1179616/1/2018_TPDS_Optimized_Block_Based_Algorithms_to_Label_Connected_Components_on_GPUs.pdf
// for more details.
//
// This file was started from the YACCLAB implementation, but is now quite
// different to match what the april tag detection algorithm wants.  The notable
// changes are:
//  * 4 way connectivity on the background at the same time as the foreground.
//  * 0 and 255 are the only colors considered.  127 pixels aren't in any
//    component.
//  * Blob size is also computed in parallel to aid blob size filtering.
//  * Each 32x32 pixel tile is labeled in shared memory first, and only the
//    links between tiles go through global memory.
//  * The last pass labels each tile and finds the points between its blobs
//    from shared memory.
//

#include "frc/orin/labeling_allegretti_2019_BKE.h"

#include <cub/warp/warp_scan.cuh>

#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"

#include "cuda_runtime.h"
#include "device_launch_parameters.h"
#include "frc/orin/cuda.h"
#include "frc/orin/points.h"

namespace {

using frc::apriltag::QuadBoundaryPoint;

//         This is a block-based algorithm.
// Blocks are 2x2 sized, with internal pixels named as:
//                       +---+
//                       |a b|
//                       |c d|
//                       +---+
//
//       Neighbour blocks of block X are named as:
//                      +-+-+-+
//                      |P|Q|R|
//                      +-+-+-+
//                      |S|X|
//                      +-+-+
//
// Each block has up to three nodes: the foreground node, for its 255 pixels,
// at a's index, the left background node, for a and c when they are 0, at c's
// index, and the right background node, for b and d when they are 0, at d's
// index.  The foreground is 8 way connected, so its node links to those of P,
// Q, R and S.  The background is 4 way connected, so its nodes link to the same
// node of Q, and to the background node on their left, which for the left node
// is S's right one.  Every component is labeled with the smallest index of its
// nodes, so the labels don't depend on the order anything runs in.
//
// Labeling takes 4 kernels:
//  1) TileLabel labels each tile on its own.
//  2) BorderMerge joins the tiles' components across the tile edges.
//  3) Resolve points each tile's roots at their components' roots, and adds up
//     the sizes.
//  4) LabelAndDiff labels the pixels, and then does the diff: it compares each
//     pixel to its neighbors, and appends a point to a list wherever two blobs
//     touch.  Those points are all the later kernels use.
//
// Most links join nodes which other links already join, and unions are what
// takes the time, so TileLabel and BorderMerge skip the links they can tell are
// covered.  Both use the same rules, which come from the square 4 blocks make:
//
//       P --- Q
//       |     |
//       S --- X
//
//  * A side is covered when the other three sides are all links.
//  * A diagonal is covered when both sides of either path around the square
//    are links.  R and X are a diagonal of the square to the right, which is
//    this one mirrored.
//  * The background has no diagonals, and needs one side less.  When two
//    neighboring nodes in a row both link up, the 0 pixels above them touch, so
//    the nodes above are linked too.  The left and right nodes in a block are
//    neighbors in the same way as those in blocks next to each other.
//
// A covering link can be skipped itself, but never in a circle, so its nodes
// always end up joined.  Links along a row inside a tile are never skipped.
// Skipping a Q link only depends on those and on Q links further left. Skipping
// an S link across a tile's left edge only depends on links inside the tiles
// and on S links further up that edge.  Skipping a diagonal only depends on Q
// and S links, and nothing depends on a diagonal.

// A tile is kTileBlocks x kTileBlocks blocks, labeled by one thread per block.
constexpr uint32_t kTileBlocks = 16;
constexpr uint32_t kTilePixels = 2 * kTileBlocks;
constexpr uint32_t kTileThreads = kTileBlocks * kTileBlocks;
// Nodes in a tile are numbered y * kTilePixels + x, which orders them the same
// way as their image indices.
constexpr uint32_t kTileNodes = kTilePixels * kTilePixels;
constexpr uint32_t kLocalBits = 10;
constexpr uint32_t kLocalMask = kTileNodes - 1;
static_assert(kTileNodes == 1u << kLocalBits);

// The node kinds, and their shift into a tile_roots entry.
constexpr uint32_t kForeground = 0;
constexpr uint32_t kLeftBackground = 1;
constexpr uint32_t kRightBackground = 2;

// Returns the index in the whole image, y * step + x, of a node of tile
// (tile_x, tile_y).  The labels, union-find parents and sizes are all indexed
// by it.  local is the node's index in its tile, y * kTilePixels + x, and step
// is how many elements apart those arrays' rows are.
__device__ __forceinline__ uint32_t ImageNode(uint32_t tile_x, uint32_t tile_y,
                                              uint32_t local, uint32_t step) {
  return (tile_y * kTilePixels + local / kTilePixels) * step +
         tile_x * kTilePixels + local % kTilePixels;
}

// Returns the root of n in a union-find forest in shared memory, pointing each
// node on the way at its grandparent (path splitting).  Other threads' unions
// run at the same time, so the reads are volatile to see their links, and the
// shortcuts are atomicMins so a parent only ever decreases.
//
// A shortcut can overwrite a link another thread just made.  Say this read that
// n's parent is p and p's is gp.  A SharedUnion which found n while it was
// still a root then links it to m, with gp < m < p, and the shortcut replaces m
// with gp.  No join is lost, but only because that SharedUnion's atomicMin
// returned p instead of n.  That tells it n already had a parent, so it carries
// on and joins p to m, and n is still in p's tree through gp.
__device__ __forceinline__ uint32_t SharedFind(uint32_t *parent, uint32_t n) {
  const volatile uint32_t *links = parent;
  uint32_t p = links[n];
  while (p != n) {
    const uint32_t gp = links[p];
    if (gp != p) {
      atomicMin(parent + n, gp);
    }
    n = p;
    p = gp;
  }
  return n;
}

// Merges the trees of a and b in shared memory, linking the larger root under
// the smaller.  When another thread linked the larger one first, this carries
// on with its old parent, so that link isn't lost.
__device__ __forceinline__ void SharedUnion(uint32_t *parent, uint32_t a,
                                            uint32_t b) {
  bool done;
  do {
    a = SharedFind(parent, a);
    b = SharedFind(parent, b);
    if (a < b) {
      const uint32_t old = atomicMin(parent + b, a);
      done = (old == b);
      b = old;
    } else if (b < a) {
      const uint32_t old = atomicMin(parent + a, b);
      done = (old == a);
      a = old;
    } else {
      done = true;
    }
  } while (!done);
}

// Returns the root of n in a union-find forest in global memory.
__device__ __forceinline__ uint32_t GlobalFind(const uint32_t *forest,
                                               uint32_t n) {
  uint32_t p = forest[n];
  while (p != n) {
    n = p;
    p = forest[n];
  }
  return n;
}

// Merges the trees of a and b in global memory, linking the larger root under
// the smaller, and points a and b straight at the root.
__device__ void GlobalUnion(uint32_t *forest, uint32_t a, uint32_t b) {
  const uint32_t a_start = a;
  const uint32_t b_start = b;
  bool done;
  do {
    // The two walks are independent, so they step together.
    uint32_t a_next = forest[a];
    uint32_t b_next = forest[b];
    while (a_next != a || b_next != b) {
      if (a_next != a) {
        a = a_next;
        a_next = forest[a];
      }
      if (b_next != b) {
        b = b_next;
        b_next = forest[b];
      }
    }
    if (a < b) {
      const uint32_t old = atomicMin(forest + b, a);
      done = (old == b);
      b = old;
    } else if (b < a) {
      const uint32_t old = atomicMin(forest + a, b);
      done = (old == a);
      a = old;
    } else {
      done = true;
    }
  } while (!done);
  // Pointing a node at an ancestor keeps it in the same tree.  These stores can
  // overwrite a link a concurrent union just made from the node.  That is only
  // safe because the node wasn't a root by then, so the union's atomicMin
  // returned a different old parent, and the loop above carries on to join that
  // parent with the other tree.  Labels break if it ever stops there instead.
  const uint32_t root = min(a, b);
  if (a_start != root && forest[a_start] != root) {
    forest[a_start] = root;
  }
  if (b_start != root && forest[b_start] != root) {
    forest[b_start] = root;
  }
}

// Spreads the low 16 bits of x to the even bits.
__device__ __forceinline__ uint32_t SpreadBits(uint32_t x) {
  x = (x | (x << 8)) & 0x00ff00ffu;
  x = (x | (x << 4)) & 0x0f0f0f0fu;
  x = (x | (x << 2)) & 0x33333333u;
  x = (x | (x << 1)) & 0x55555555u;
  return x;
}

// Returns the first bit of the run containing bit i, where bit k of left_links
// is set when k is linked to k - 1.  Bit 0 must be clear.
__device__ __forceinline__ uint32_t RunStart(uint32_t left_links, uint32_t i) {
  return 31 - __clz(~left_links & ((2u << i) - 1u));
}

__device__ __forceinline__ bool Bit(uint32_t mask, uint32_t i) {
  return (mask >> i) & 1u;
}

// Returns whether the other three sides of a square of links already join the
// nodes at the ends of a side.  See the top of the file.
__device__ __forceinline__ bool SideCovered(bool side1, bool side2,
                                            bool side3) {
  return side1 && side2 && side3;
}

// Returns whether either path of two sides around a square of links already
// joins the nodes at the ends of a diagonal.
__device__ __forceinline__ bool DiagonalCovered(bool path1_side1,
                                                bool path1_side2,
                                                bool path2_side1,
                                                bool path2_side2) {
  return (path1_side1 && path1_side2) || (path2_side1 && path2_side2);
}

// SideCovered for the background, where the links up from two neighboring nodes
// mean that the nodes above them are linked.  For a link up, the sides are the
// link to the neighbor on the left and that neighbor's link up.  For a link
// between neighbors, they are the two nodes' links up.
__device__ __forceinline__ bool BackgroundSideCovered(bool side1, bool side2) {
  return side1 && side2;
}

// The pixels of a block, and which are foreground (255) and background (0).
struct BlockPixels {
  // a and b, and c and d, with the left pixel in the low byte.
  uint16_t top;
  uint16_t bottom;

  bool a_fg, b_fg, c_fg, d_fg;
  bool a_bg, b_bg, c_bg, d_bg;

  // The number of pixels in each of the block's nodes.
  __device__ __forceinline__ uint32_t ForegroundCount() const {
    return a_fg + b_fg + c_fg + d_fg;
  }
  __device__ __forceinline__ uint32_t LeftBackgroundCount() const {
    return a_bg + c_bg;
  }
  __device__ __forceinline__ uint32_t RightBackgroundCount() const {
    return b_bg + d_bg;
  }
};

// Loads the block with its top left pixel at (col, row).  Pixels off the image
// are 127, which links to nothing.
__device__ __forceinline__ BlockPixels LoadBlock(const GpuImage<uint8_t> &image,
                                                 uint32_t col, uint32_t row,
                                                 bool in_image) {
  BlockPixels block;
  block.top = 0x7f7f;
  block.bottom = 0x7f7f;
  if (in_image) {
    block.top = *reinterpret_cast<const uint16_t *>(image.data +
                                                    row * image.step + col);
    block.bottom = *reinterpret_cast<const uint16_t *>(
        image.data + (row + 1) * image.step + col);
  }
  block.a_fg = (block.top & 0xff) == 255u;
  block.b_fg = (block.top >> 8) == 255u;
  block.c_fg = (block.bottom & 0xff) == 255u;
  block.d_fg = (block.bottom >> 8) == 255u;
  block.a_bg = (block.top & 0xff) == 0u;
  block.b_bg = (block.top >> 8) == 0u;
  block.c_bg = (block.bottom & 0xff) == 0u;
  block.d_bg = (block.bottom >> 8) == 0u;
  return block;
}

// The links from a block to the blocks around it in its tile, named for the
// kind of node and the block they go to.
struct BlockLinks {
  bool fg_p, fg_q, fg_r, fg_s;
  // The left background node's links.  The one to S is to its right node.
  bool bgl_q, bgl_s;
  // The right background node's link.
  bool bgr_q;
  // The link between the block's own left and right background nodes.
  bool bg_across;
};

// Finds the links from the block at (tx, ty) in the tile.
__device__ __forceinline__ BlockLinks
FindLinks(const uint8_t (&pixels)[kTilePixels][kTilePixels],
          const BlockPixels &block, uint32_t tx, uint32_t ty) {
  const uint32_t lx = 2 * tx;
  const uint32_t ly = 2 * ty;
  const bool up = ty > 0;
  const bool left = tx > 0;
  const bool right = tx + 1 < kTileBlocks;
  BlockLinks links;
  links.fg_p = block.a_fg && up && left && pixels[ly - 1][lx - 1] == 255u;
  links.fg_q = (block.a_fg || block.b_fg) && up &&
               (pixels[ly - 1][lx] == 255u || pixels[ly - 1][lx + 1] == 255u);
  links.fg_r = block.b_fg && up && right && pixels[ly - 1][lx + 2] == 255u;
  links.fg_s = (block.a_fg || block.c_fg) && left &&
               (pixels[ly][lx - 1] == 255u || pixels[ly + 1][lx - 1] == 255u);
  links.bgl_q = block.a_bg && up && pixels[ly - 1][lx] == 0u;
  links.bgl_s = left && ((block.a_bg && pixels[ly][lx - 1] == 0u) ||
                         (block.c_bg && pixels[ly + 1][lx - 1] == 0u));
  links.bgr_q = block.b_bg && up && pixels[ly - 1][lx + 1] == 0u;
  links.bg_across = (block.a_bg && block.b_bg) || (block.c_bg && block.d_bg);
  return links;
}

// Which nodes in a row of a tile's blocks have links.  Foreground bit i is
// block i's node.  Background bit 2i is block i's left node and 2i + 1 its
// right node.
struct RowLinks {
  // Links to the node to the left.
  uint32_t fg_left, bg_left;
  // Links to the same node of the block above, Q.
  uint32_t fg_up, bg_up;
};

// Gathers the links of the calling thread's row of blocks.  Every thread in the
// warp has to call this together.
__device__ __forceinline__ RowLinks GatherRowLinks(const BlockLinks &links,
                                                   uint32_t ty) {
  // Each half warp is one block row.
  const uint32_t half = 16 * (ty & 1);
  auto row_ballot = [half](bool value) {
    return (__ballot_sync(~0u, value) >> half) & 0xffffu;
  };
  RowLinks result;
  result.fg_left = row_ballot(links.fg_s);
  result.fg_up = row_ballot(links.fg_q);
  result.bg_left = SpreadBits(row_ballot(links.bgl_s)) |
                   (SpreadBits(row_ballot(links.bg_across)) << 1);
  result.bg_up = SpreadBits(row_ballot(links.bgl_q)) |
                 (SpreadBits(row_ballot(links.bgr_q)) << 1);
  return result;
}

// The tile-local index of a node of each kind.
struct BlockNodes {
  uint32_t fg, bgl, bgr;
};

// The links up from a block, in the order their unions are done.
enum UpLink : uint32_t { kFgQ, kFgP, kFgR, kBglQ, kBgrQ };

// The unions a block has to do for its links up.  This has a field per link
// because looping over an array of them made TileLabel 25% slower on an Orin.
struct UpUnions {
  // Bit k is set when UpLink k still needs its union.
  uint32_t pending = 0;
  // The start of the run above which each link goes to.
  uint32_t fg_q = 0, fg_p = 0, fg_r = 0, bgl_q = 0, bgr_q = 0;

  __device__ __forceinline__ void Add(UpLink link) { pending |= 1u << link; }

  // Removes and returns the next link.
  __device__ __forceinline__ UpLink Pop() {
    const uint32_t link = __ffs(pending) - 1;
    pending &= pending - 1;
    return static_cast<UpLink>(link);
  }

  // Returns the run a link goes to.
  __device__ __forceinline__ uint32_t To(UpLink link) const {
    return link == kFgQ    ? fg_q
           : link == kFgP  ? fg_p
           : link == kFgR  ? fg_r
           : link == kBglQ ? bgl_q
                           : bgr_q;
  }
};

// Returns the run in the block which a link comes from.
__device__ __forceinline__ uint32_t From(const BlockNodes &run_starts,
                                         UpLink link) {
  return link <= kFgR    ? run_starts.fg
         : link == kBglQ ? run_starts.bgl
                         : run_starts.bgr;
}

// Returns the unions which join the runs with nodes in the block at (tx, ty) to
// the runs above, without the covered ones.  row is the block's row's links,
// and the masks above are the links to the left in the row above.  ty can't be
// 0.
__device__ __forceinline__ UpUnions ChooseUpUnions(const BlockLinks &links,
                                                   const RowLinks &row,
                                                   uint32_t fg_left_above,
                                                   uint32_t bg_left_above,
                                                   uint32_t tx, uint32_t ty) {
  UpUnions unions;
  const uint32_t lx = 2 * tx;
  // The first foreground and background nodes of the row above.
  const uint32_t fg_above = (2 * ty - 2) * kTilePixels;
  const uint32_t bg_above = fg_above + kTilePixels;

  // The sides of the squares X makes with P, Q and S, and with Q, R and the
  // block on the right.  There are no links to the left of bit 0, and bit
  // kTileBlocks is never set.
  const bool q = links.fg_q;
  const bool q_left = tx > 0 && Bit(row.fg_up, tx - 1);
  const bool q_right = Bit(row.fg_up, tx + 1);
  const bool s = Bit(row.fg_left, tx);
  const bool s_right = Bit(row.fg_left, tx + 1);
  const bool s_above = Bit(fg_left_above, tx);
  const bool s_above_right = Bit(fg_left_above, tx + 1);
  if (q && !SideCovered(s, q_left, s_above)) {
    unions.Add(kFgQ);
    unions.fg_q = fg_above + 2 * RunStart(fg_left_above, tx);
  }
  if (links.fg_p && !DiagonalCovered(s, q_left, q, s_above)) {
    unions.Add(kFgP);
    unions.fg_p = fg_above + 2 * RunStart(fg_left_above, tx - 1);
  }
  if (links.fg_r && !DiagonalCovered(s_right, q_right, q, s_above_right)) {
    unions.Add(kFgR);
    unions.fg_r = fg_above + 2 * RunStart(fg_left_above, tx + 1);
  }

  const bool bgr_q_left = tx > 0 && Bit(row.bg_up, lx - 1);
  if (links.bgl_q && !BackgroundSideCovered(links.bgl_s, bgr_q_left)) {
    unions.Add(kBglQ);
    unions.bgl_q = bg_above + RunStart(bg_left_above, lx);
  }
  if (links.bgr_q && !BackgroundSideCovered(links.bg_across, links.bgl_q)) {
    unions.Add(kBgrQ);
    unions.bgr_q = bg_above + RunStart(bg_left_above, lx + 1);
  }
  return unions;
}

// Writes the root of each of the block's nodes which starts a run to run_root.
// The three walks are independent, so they step together.
__device__ __forceinline__ void FindRunRoots(const uint32_t *parent,
                                             const BlockNodes &nodes,
                                             const BlockNodes &run_starts,
                                             uint32_t *run_root) {
  const bool fg_starts = run_starts.fg == nodes.fg;
  const bool bgl_starts = run_starts.bgl == nodes.bgl;
  const bool bgr_starts = run_starts.bgr == nodes.bgr;
  uint32_t f = nodes.fg, l = nodes.bgl, r = nodes.bgr;
  uint32_t f_next = fg_starts ? parent[f] : f;
  uint32_t l_next = bgl_starts ? parent[l] : l;
  uint32_t r_next = bgr_starts ? parent[r] : r;
  while (f_next != f || l_next != l || r_next != r) {
    if (f_next != f) {
      f = f_next;
      f_next = parent[f];
    }
    if (l_next != l) {
      l = l_next;
      l_next = parent[l];
    }
    if (r_next != r) {
      r = r_next;
      r_next = parent[r];
    }
  }
  if (fg_starts) {
    run_root[nodes.fg] = f;
  }
  if (bgl_starts) {
    run_root[nodes.bgl] = l;
  }
  if (bgr_starts) {
    run_root[nodes.bgr] = r;
  }
}

// Adds the block's pixels to the sizes of its nodes' tile-local roots.
__device__ __forceinline__ void CountPixels(const BlockPixels &block,
                                            const BlockNodes &roots,
                                            uint32_t *local_size) {
  const uint32_t fg_count = block.ForegroundCount();
  const uint32_t bgl_count = block.LeftBackgroundCount();
  const uint32_t bgr_count = block.RightBackgroundCount();
  if (fg_count) {
    atomicAdd(&local_size[roots.fg], fg_count);
  }
  if (bgl_count && bgr_count && roots.bgl == roots.bgr) {
    atomicAdd(&local_size[roots.bgl], bgl_count + bgr_count);
  } else {
    if (bgl_count) {
      atomicAdd(&local_size[roots.bgl], bgl_count);
    }
    if (bgr_count) {
      atomicAdd(&local_size[roots.bgr], bgr_count);
    }
  }
}

// Labels each tile on its own, one thread per block.  Writes each block's three
// tile-local roots to tile_roots, and for each tile-local root, its own index
// to forest and its pixel count to sizes, and appends its index to roots.
// Zeros the sizes an all 127 block's pixels are labeled with.
//
// Nodes linked to their left neighbor form runs along each block row.  A run
// stands for all its nodes in the union-find, which only has to join the runs
// to the runs above.  The steps, with a barrier between each, are:
//  1) Load the tile's pixels.
//  2) Find the links between the tile's blocks, and the runs they make.
//  3) Join the runs to the runs above, skipping covered links.
//  4) Find the root of each run.
//  5) Count the pixels of each root.
//  6) List the roots, and write them and their sizes to global memory.
__global__ void __launch_bounds__(kTileThreads, 6)
    TileLabel(const GpuImage<uint8_t> image, uint32_t label_step,
              uint32_t *tile_roots, uint32_t *forest, uint32_t *sizes,
              uint32_t *roots, uint32_t *num_roots) {
  __shared__ uint8_t pixels[kTilePixels][kTilePixels];
  // The union-find forest.  Only the entries of nodes which start a run are
  // used.
  __shared__ uint32_t parent[kTileNodes];
  // The root of each run start, once the unions are done.  This is separate so
  // that finding the roots only reads parent.
  __shared__ uint32_t run_root[kTileNodes];
  __shared__ uint32_t local_size[kTileNodes];
  // Each block row's RowLinks::fg_left and bg_left, for the row below.
  __shared__ uint32_t fg_left_links[kTileBlocks];
  __shared__ uint32_t bg_left_links[kTileBlocks];

  const uint32_t tx = threadIdx.x;
  const uint32_t ty = threadIdx.y;
  const uint32_t bx = blockIdx.x * kTileBlocks + tx;
  const uint32_t by = blockIdx.y * kTileBlocks + ty;
  const uint32_t col = 2 * bx;
  const uint32_t row = 2 * by;
  const bool in_image = row < image.rows && col < image.cols;
  const uint32_t lx = 2 * tx;
  const uint32_t ly = 2 * ty;

  // 1) Load the tile's pixels.
  const BlockPixels block = LoadBlock(image, col, row, in_image);
  *reinterpret_cast<uint16_t *>(&pixels[ly][lx]) = block.top;
  *reinterpret_cast<uint16_t *>(&pixels[ly + 1][lx]) = block.bottom;

  BlockNodes nodes;
  nodes.fg = ly * kTilePixels + lx;
  nodes.bgl = nodes.fg + kTilePixels;
  nodes.bgr = nodes.bgl + 1;
  local_size[nodes.fg] = 0;
  local_size[nodes.bgl] = 0;
  local_size[nodes.bgr] = 0;
  __syncthreads();

  // 2) Find the links and the runs.  The start of a run is its smallest node.
  const BlockLinks links = FindLinks(pixels, block, tx, ty);
  const RowLinks row_links = GatherRowLinks(links, ty);
  if (tx == 0) {
    fg_left_links[ty] = row_links.fg_left;
    bg_left_links[ty] = row_links.bg_left;
  }
  BlockNodes run_starts;
  run_starts.fg = ly * kTilePixels + 2 * RunStart(row_links.fg_left, tx);
  run_starts.bgl = (ly + 1) * kTilePixels + RunStart(row_links.bg_left, lx);
  run_starts.bgr = (ly + 1) * kTilePixels + RunStart(row_links.bg_left, lx + 1);
  if (run_starts.fg == nodes.fg) {
    parent[nodes.fg] = nodes.fg;
  }
  if (run_starts.bgl == nodes.bgl) {
    parent[nodes.bgl] = nodes.bgl;
  }
  if (run_starts.bgr == nodes.bgr) {
    parent[nodes.bgr] = nodes.bgr;
  }
  __syncthreads();

  // 3) Join the runs to the runs above.  One loop for all the kinds keeps the
  // warp together.
  if (ty > 0) {
    UpUnions unions = ChooseUpUnions(links, row_links, fg_left_links[ty - 1],
                                     bg_left_links[ty - 1], tx, ty);
    while (unions.pending) {
      const UpLink link = unions.Pop();
      SharedUnion(parent, From(run_starts, link), unions.To(link));
    }
  }
  __syncthreads();

  // 4) Find the root of each run.
  FindRunRoots(parent, nodes, run_starts, run_root);
  __syncthreads();

  // 5) Count the pixels of each root.
  BlockNodes node_roots;
  node_roots.fg = run_root[run_starts.fg];
  node_roots.bgl = run_root[run_starts.bgl];
  node_roots.bgr = run_root[run_starts.bgr];
  CountPixels(block, node_roots, local_size);
  __syncthreads();

  // 6) List the roots, and write them and their sizes to global memory.
  const uint32_t fg_count = block.ForegroundCount();
  const uint32_t bgl_count = block.LeftBackgroundCount();
  const uint32_t bgr_count = block.RightBackgroundCount();
  const bool fg_is_root = in_image && fg_count && node_roots.fg == nodes.fg;
  const bool bgl_is_root = in_image && bgl_count && node_roots.bgl == nodes.bgl;
  const bool bgr_is_root = in_image && bgr_count && node_roots.bgr == nodes.bgr;
  {
    // Each warp claims as many entries of the list as it has roots with one
    // atomic, so the list has no gaps.  Its foreground roots go first, then its
    // left background ones, then its right, and each lane's go after those of
    // the lanes below it.
    const uint32_t fg_roots = __ballot_sync(~0u, fg_is_root);
    const uint32_t bgl_roots = __ballot_sync(~0u, bgl_is_root);
    const uint32_t bgr_roots = __ballot_sync(~0u, bgr_is_root);
    const uint32_t lane = 16 * (ty & 1) + tx;
    const uint32_t lanes_below = (1u << lane) - 1;
    const uint32_t bgl_offset = __popc(fg_roots);
    const uint32_t bgr_offset = bgl_offset + __popc(bgl_roots);
    const uint32_t num_warp_roots = bgr_offset + __popc(bgr_roots);
    uint32_t start = 0;
    if (lane == 0 && num_warp_roots > 0) {
      start = atomicAdd(num_roots, num_warp_roots);
    }
    start = __shfl_sync(~0u, start, 0);
    if (fg_is_root) {
      roots[start + __popc(fg_roots & lanes_below)] =
          ImageNode(blockIdx.x, blockIdx.y, nodes.fg, label_step);
    }
    if (bgl_is_root) {
      roots[start + bgl_offset + __popc(bgl_roots & lanes_below)] =
          ImageNode(blockIdx.x, blockIdx.y, nodes.bgl, label_step);
    }
    if (bgr_is_root) {
      roots[start + bgr_offset + __popc(bgr_roots & lanes_below)] =
          ImageNode(blockIdx.x, blockIdx.y, nodes.bgr, label_step);
    }
  }

  if (!in_image) {
    return;
  }

  tile_roots[by * (image.cols / 2) + bx] =
      node_roots.fg | (node_roots.bgl << (kLocalBits * kLeftBackground)) |
      (node_roots.bgr << (kLocalBits * kRightBackground));

  auto write_root = [&](uint32_t local) {
    const uint32_t node = ImageNode(blockIdx.x, blockIdx.y, local, label_step);
    forest[node] = node;
    sizes[node] = local_size[local];
  };
  if (fg_is_root) {
    write_root(nodes.fg);
  }
  if (bgl_is_root) {
    write_root(nodes.bgl);
  }
  if (bgr_is_root) {
    write_root(nodes.bgr);
  }
  if (fg_count + bgl_count + bgr_count == 0) {
    // LabelAndDiff labels each pixel of an all 127 block with its own index.
    *reinterpret_cast<uint64_t *>(sizes + row * label_step + col) = 0;
    *reinterpret_cast<uint64_t *>(sizes + (row + 1) * label_step + col) = 0;
  } else if (bx == 0 && by == 0 && fg_count == 0) {
    // And the 127 pixels of other blocks with 0, which is otherwise only the
    // top left block's foreground node.
    sizes[0] = 0;
  }
}

// Returns the image index of the tile-local root of block (bx, by)'s node of
// kind `kind`.
__device__ __forceinline__ uint32_t LocalRoot(const uint32_t *tile_roots,
                                              uint32_t block_cols,
                                              uint32_t label_step, uint32_t bx,
                                              uint32_t by, uint32_t kind) {
  const uint32_t local =
      (tile_roots[by * block_cols + bx] >> (kLocalBits * kind)) & kLocalMask;
  return ImageNode(bx / kTileBlocks, by / kTileBlocks, local, label_step);
}

// Joins the tile-local components across tile edges.  One thread per block on
// a tile's top row or left column.  Each makes the links across the tile edges
// from its block which TileLabel left out, and the left column's also make the
// R links into it from the tile on the left.
//
// Covered links are skipped, with the rules at the top of the file.  A link
// along the edge into another tile doesn't count as covering anything.  Where
// four tiles meet, all four sides of the square cross tile edges, and could
// otherwise all be skipped because of each other.
__global__ void BorderMerge(const GpuImage<uint8_t> image, uint32_t label_step,
                            const uint32_t *tile_roots, uint32_t *forest) {
  const uint32_t block_cols = image.cols / 2;
  const uint32_t block_rows = image.rows / 2;
  const uint32_t tiles_x = (block_cols + kTileBlocks - 1) / kTileBlocks;
  const uint32_t tiles_y = (block_rows + kTileBlocks - 1) / kTileBlocks;
  const uint32_t num_horizontal = (tiles_y - 1) * block_cols;
  const uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
  uint32_t bx;
  uint32_t by;
  if (i < num_horizontal) {
    by = (i / block_cols + 1) * kTileBlocks;
    bx = i % block_cols;
  } else {
    const uint32_t j = i - num_horizontal;
    if (j >= (tiles_x - 1) * block_rows) {
      return;
    }
    by = j % block_rows;
    bx = (j / block_rows + 1) * kTileBlocks;
    if (by % kTileBlocks == 0 && by > 0) {
      // The top row thread has this block.
      return;
    }
  }
  const bool top = by % kTileBlocks == 0 && by > 0;
  const bool left_edge = bx % kTileBlocks == 0 && bx > 0;

  // The pixels from 2 left of the block to 2 right of it, and 2 above it to
  // its bottom, all loaded at once.  Pixels off the image are 127, which links
  // to nothing.
  const int col = 2 * bx;
  const int row = 2 * by;
  uint16_t window[4][3];
#pragma unroll
  for (int y = 0; y < 4; ++y) {
#pragma unroll
    for (int x = 0; x < 3; ++x) {
      const int image_x = col - 2 + 2 * x;
      const int image_y = row - 2 + y;
      window[y][x] = image_x >= 0 && image_y >= 0 &&
                             image_x < static_cast<int>(image.cols) &&
                             image_y < static_cast<int>(image.rows)
                         ? *reinterpret_cast<const uint16_t *>(
                               image.data + image_y * image.step + image_x)
                         : 0x7f7f;
    }
  }
  // The pixel at (col + dx, row + dy).
  auto pixel = [&](int dx, int dy) -> uint32_t {
    return (window[dy + 2][(dx + 2) / 2] >> (8 * ((dx + 2) % 2))) & 0xff;
  };
  auto fg = [&](int dx, int dy) { return pixel(dx, dy) == 255u; };
  auto bg = [&](int dx, int dy) { return pixel(dx, dy) == 0u; };
  // The foreground Q and S links of the block dx blocks right and dy down.
  auto fg_q = [&](int dx) {
    return (fg(2 * dx, 0) || fg(2 * dx + 1, 0)) &&
           (fg(2 * dx, -1) || fg(2 * dx + 1, -1));
  };
  auto fg_s = [&](int dx, int dy) {
    return (fg(2 * dx, 2 * dy) || fg(2 * dx, 2 * dy + 1)) &&
           (fg(2 * dx - 1, 2 * dy) || fg(2 * dx - 1, 2 * dy + 1));
  };
  auto root = [&](uint32_t x, uint32_t y, uint32_t kind) {
    return LocalRoot(tile_roots, block_cols, label_step, x, y, kind);
  };

  if (top) {
    // Whether the links to the blocks on either side are inside a tile.
    const bool left_inside = bx % kTileBlocks != 0;
    const bool right_inside = bx % kTileBlocks != kTileBlocks - 1;
    const bool q = fg_q(0);
    const bool q_left = left_inside && fg_q(-1);
    const bool q_right = right_inside && fg_q(1);
    const bool s = left_inside && fg_s(0, 0);
    const bool s_right = right_inside && fg_s(1, 0);
    const bool s_above = left_inside && fg_s(0, -1);
    const bool s_above_right = right_inside && fg_s(1, -1);
    if (fg(0, 0) && fg(-1, -1) && !DiagonalCovered(s, q_left, q, s_above)) {
      GlobalUnion(forest, root(bx, by, kForeground),
                  root(bx - 1, by - 1, kForeground));
    }
    if (q && !SideCovered(s, q_left, s_above)) {
      GlobalUnion(forest, root(bx, by, kForeground),
                  root(bx, by - 1, kForeground));
    }
    if (fg(1, 0) && fg(2, -1) &&
        !DiagonalCovered(s_right, q_right, q, s_above_right)) {
      GlobalUnion(forest, root(bx, by, kForeground),
                  root(bx + 1, by - 1, kForeground));
    }
    const bool bgl_q = bg(0, 0) && bg(0, -1);
    const bool bgr_q = bg(1, 0) && bg(1, -1);
    const bool bgl_s =
        left_inside && ((bg(0, 0) && bg(-1, 0)) || (bg(0, 1) && bg(-1, 1)));
    const bool bgr_q_left = left_inside && bg(-1, 0) && bg(-1, -1);
    const bool bg_across = (bg(0, 0) && bg(1, 0)) || (bg(0, 1) && bg(1, 1));
    if (bgl_q && !BackgroundSideCovered(bgl_s, bgr_q_left)) {
      GlobalUnion(forest, root(bx, by, kLeftBackground),
                  root(bx, by - 1, kLeftBackground));
    }
    if (bgr_q && !BackgroundSideCovered(bg_across, bgl_q)) {
      GlobalUnion(forest, root(bx, by, kRightBackground),
                  root(bx, by - 1, kRightBackground));
    }
  }

  if (left_edge) {
    // Whether the links to the blocks above are inside a tile.
    const bool up_inside = by % kTileBlocks != 0;
    const bool s = fg_s(0, 0);
    const bool q = up_inside && fg_q(0);
    const bool q_left = up_inside && fg_q(-1);
    const bool s_above = up_inside && fg_s(0, -1);
    if (!top && by > 0) {
      if (fg(0, 0) && fg(-1, -1) && !DiagonalCovered(s, q_left, q, s_above)) {
        GlobalUnion(forest, root(bx, by, kForeground),
                    root(bx - 1, by - 1, kForeground));
      }
      // The left block's R link, into this tile.
      if (fg(-1, 0) && fg(0, -1) && !DiagonalCovered(s, q, q_left, s_above)) {
        GlobalUnion(forest, root(bx - 1, by, kForeground),
                    root(bx, by - 1, kForeground));
      }
    }
    if (s && !SideCovered(q, s_above, q_left)) {
      GlobalUnion(forest, root(bx, by, kForeground),
                  root(bx - 1, by, kForeground));
    }
    const bool bgl_s = (bg(0, 0) && bg(-1, 0)) || (bg(0, 1) && bg(-1, 1));
    const bool bgl_q = up_inside && bg(0, 0) && bg(0, -1);
    const bool bgr_q_left = up_inside && bg(-1, 0) && bg(-1, -1);
    if (bgl_s && !BackgroundSideCovered(bgl_q, bgr_q_left)) {
      GlobalUnion(forest, root(bx, by, kLeftBackground),
                  root(bx - 1, by, kRightBackground));
    }
  }
}

constexpr uint32_t kResolveThreads = 256;

// Points each tile-local root TileLabel listed straight at its component's
// root, and adds its size into the root's, so every size at a root is final.
// Other threads point nodes on the way at the root at the same time, which
// only shortens the walk, and nothing adds to a node which isn't a root.
__global__ void __launch_bounds__(kResolveThreads)
    Resolve(const uint32_t *roots, const uint32_t *num_roots, uint32_t *forest,
            uint32_t *sizes) {
  const uint32_t count = *num_roots;
  for (uint32_t i = blockIdx.x * kResolveThreads + threadIdx.x; i < count;
       i += gridDim.x * kResolveThreads) {
    const uint32_t node = roots[i];
    const uint32_t parent = forest[node];
    if (parent != node) {
      const uint32_t root = GlobalFind(forest, parent);
      atomicAdd(sizes + root, sizes[node]);
      if (root != parent) {
        forest[node] = root;
      }
    }
  }
}

// The bit LabelAndDiff sets on a label in shared memory when its blob has
// kMinBlobPixels or more.  Labels are under 2^20.
constexpr uint32_t kBigBlob = 1u << 31;
constexpr uint32_t kTileWarps = kTileThreads / 32;

// Labels each pixel of a tile with its component's root, and then does the
// diff, which finds the points between the tile's blobs of kMinBlobPixels or
// more.  One thread per block, a tile per thread block.
//
// The steps, with a barrier after 2 and 3, are:
//
//  Label:
//  1) Load the tile's pixels.
//  2) Load the pixels around the tile, and look up their labels.  Look up the
//     labels of the tile's tile-local roots.  Resolve pointed every tile-local
//     root straight at its root and finished the sizes, so this takes one
//     lookup each.
//  3) Label the tile's pixels.
//
//  Diff, which only reads the pixels and labels 1 to 3 left in shared memory:
//  4) Compare each pixel to its neighbors, and queue the ones on a boundary.
//     Only a few are.
//  5) Make the queued pixels' points, and append them to points.
//
// A pixel has a point with each of these 4 neighbors of the other color, when
// both are in big blobs.  Each point's key is its two blobs' labels, the
// pixel, the neighbor it is with, and which way the color changes.
//      ________
//      | x | 0 |
//  -------------
//  | 3 | 2 | 1 |
//  -------------
//
// The pixels along the image's edges have no points of their own.
//
// Most pixels have no points, but points has no gaps.  That takes packing
// twice:
//
//  * Step 4 packs the pixels.  Each warp checks 32 pixels at a time, one per
//    lane, and __ballot_sync tells every lane which lanes' pixels are on a
//    boundary.  Each of those lanes counts the ones below it to find its
//    pixel's place in the warp's queue.
//  * Step 5 packs the points.  Each lane takes a pixel from the queue and makes
//    up to 4 points.  The warp adds up how many its lanes made, and claims that
//    many entries of points by adding the total to num_points with one atomic.
//    Each lane writes its points after those of the lanes below it.  If
//    num_points was 100, and only the first 5 lanes had pixels:
//
//      lane                  0        1        2        3        4
//      points made           2        0        1        3        0
//      points below it       0        2        2        3        6
//      entries written    100-101              102   103-105
//
//    The total is 6, so num_points is now 106, where the next warp to claim
//    some starts.
//
// Warps claim in whatever order they get there, so the order of the points
// changes from run to run.
template <bool kWriteLabels>
__global__ void __launch_bounds__(kTileThreads)
    LabelAndDiff(const GpuImage<uint8_t> image, uint32_t label_step,
                 const uint32_t *tile_roots, const uint32_t *forest,
                 const uint32_t *sizes, uint32_t *labels, uint32_t *num_roots,
                 uint64_t *points, uint32_t *num_points) {
  // The tile's pixels, and those next to it which its points need: the column
  // on either side and the row below.  [r][c] is the pixel c - 1 right of the
  // tile's left edge and r below its top.  Pixels off the image are 127.
  __shared__ uint8_t pixels[kTilePixels + 1][kTilePixels + 2];
  // Their labels, with kBigBlob.
  __shared__ uint32_t blobs[kTilePixels + 1][kTilePixels + 2];
  // The label of each of the tile's tile-local roots, with kBigBlob.
  __shared__ uint32_t roots[kTileNodes];
  // Each warp's pixels with points, as i << 5 | column for row warp + i *
  // kTileWarps.
  __shared__ uint8_t queue[kTileWarps][kTileNodes / kTileWarps];
  typedef cub::WarpScan<uint32_t> WarpScan;
  __shared__ typename WarpScan::TempStorage scan_storage[kTileWarps];

  const uint32_t tx = threadIdx.x;
  const uint32_t ty = threadIdx.y;
  const uint32_t thread = ty * kTileBlocks + tx;
  const uint32_t width = image.cols;
  const uint32_t height = image.rows;
  const uint32_t block_cols = width / 2;
  const uint32_t block_rows = height / 2;
  const uint32_t tile_bx = blockIdx.x * kTileBlocks;
  const uint32_t tile_by = blockIdx.y * kTileBlocks;
  const uint32_t bx = tile_bx + tx;
  const uint32_t by = tile_by + ty;
  const uint32_t col = 2 * bx;
  const uint32_t row = 2 * by;
  const bool in_image = row < height && col < width;
  const uint32_t lx = 2 * tx;
  const uint32_t ly = 2 * ty;
  const uint32_t fg = ly * kTilePixels + lx;
  const uint32_t bgl = fg + kTilePixels;
  const uint32_t bgr = bgl + 1;

  // Resolve, the last to read the count, ran before this, and the next
  // TileLabel runs after.
  if (blockIdx.x == 0 && blockIdx.y == 0 && thread == 0) {
    *num_roots = 0;
  }

  // Returns the label of the tile-local root `local` of tile (tile_x, tile_y),
  // with kBigBlob.
  auto lookup = [&](uint32_t tile_x, uint32_t tile_y, uint32_t local) {
    const uint32_t root = forest[ImageNode(tile_x, tile_y, local, label_step)];
    return root | (sizes[root] >= kMinBlobPixels ? kBigBlob : 0u);
  };

  // 1) Load the tile's pixels.
  const BlockPixels block = LoadBlock(image, col, row, in_image);
  const uint32_t local_roots = in_image ? tile_roots[by * block_cols + bx] : 0;
  pixels[ly][lx + 1] = block.top & 0xff;
  pixels[ly][lx + 2] = block.top >> 8;
  pixels[ly + 1][lx + 1] = block.bottom & 0xff;
  pixels[ly + 1][lx + 2] = block.bottom >> 8;

  // 2) Load the pixels around the tile, and look up their labels.  They come
  // from the right column of the 17 blocks on the left, the left column of the
  // 17 on the right, and the top row of the 16 below, a thread each.
  constexpr uint32_t kSideBlocks = kTileBlocks + 1;
  if (thread < 2 * kSideBlocks + kTileBlocks) {
    int32_t halo_bx;
    uint32_t halo_by;
    if (thread < kSideBlocks) {
      halo_bx = static_cast<int32_t>(tile_bx) - 1;
      halo_by = tile_by + thread;
    } else if (thread < 2 * kSideBlocks) {
      halo_bx = static_cast<int32_t>(tile_bx + kTileBlocks);
      halo_by = tile_by + thread - kSideBlocks;
    } else {
      halo_bx = static_cast<int32_t>(tile_bx + thread - 2 * kSideBlocks);
      halo_by = tile_by + kTileBlocks;
    }
    const bool halo_in_image = halo_bx >= 0 &&
                               static_cast<uint32_t>(halo_bx) < block_cols &&
                               halo_by < block_rows;
    const BlockPixels halo =
        LoadBlock(image, 2 * halo_bx, 2 * halo_by, halo_in_image);
    const uint32_t halo_roots =
        halo_in_image ? tile_roots[halo_by * block_cols + halo_bx] : 0;
    // Returns the label of the pixel with value v in column `column` of the
    // block, with kBigBlob.
    auto halo_label = [&](uint32_t v, uint32_t column) -> uint32_t {
      if (v == 127) {
        return 0;
      }
      const uint32_t kind = v == 255      ? kForeground
                            : column == 0 ? kLeftBackground
                                          : kRightBackground;
      return lookup(static_cast<uint32_t>(halo_bx) / kTileBlocks,
                    halo_by / kTileBlocks,
                    (halo_roots >> (kLocalBits * kind)) & kLocalMask);
    };
    if (thread < 2 * kSideBlocks) {
      const uint32_t column = thread < kSideBlocks ? 1 : 0;
      const uint32_t c = thread < kSideBlocks ? 0 : kTilePixels + 1;
      const uint32_t r = 2 * (halo_by - tile_by);
      const uint32_t v_top = (halo.top >> (8 * column)) & 0xff;
      pixels[r][c] = v_top;
      blobs[r][c] = halo_label(v_top, column);
      // The 17th block's bottom row is past the row below the tile.
      if (r < kTilePixels) {
        const uint32_t v_bottom = (halo.bottom >> (8 * column)) & 0xff;
        pixels[r + 1][c] = v_bottom;
        blobs[r + 1][c] = halo_label(v_bottom, column);
      }
    } else {
      const uint32_t c = 2 * (static_cast<uint32_t>(halo_bx) - tile_bx) + 1;
      const uint32_t v_left = halo.top & 0xff;
      const uint32_t v_right = halo.top >> 8;
      pixels[kTilePixels][c] = v_left;
      pixels[kTilePixels][c + 1] = v_right;
      blobs[kTilePixels][c] = halo_label(v_left, 0);
      blobs[kTilePixels][c + 1] = halo_label(v_right, 1);
    }
  }

  // Look up the label of each of the tile's tile-local roots.
  const bool has_fg = block.a_fg || block.b_fg || block.c_fg || block.d_fg;
  const bool has_bgl = block.a_bg || block.c_bg;
  const bool has_bgr = block.b_bg || block.d_bg;
  const uint32_t fg_root = local_roots & kLocalMask;
  const uint32_t bgl_root =
      (local_roots >> (kLocalBits * kLeftBackground)) & kLocalMask;
  const uint32_t bgr_root =
      (local_roots >> (kLocalBits * kRightBackground)) & kLocalMask;
  if (has_fg && fg_root == fg) {
    roots[fg] = lookup(blockIdx.x, blockIdx.y, fg);
  }
  if (has_bgl && bgl_root == bgl) {
    roots[bgl] = lookup(blockIdx.x, blockIdx.y, bgl);
  }
  if (has_bgr && bgr_root == bgr) {
    roots[bgr] = lookup(blockIdx.x, blockIdx.y, bgr);
  }
  __syncthreads();

  // 3) Label the tile's pixels.  An all 127 block's have their own index.
  uint32_t a_label;
  uint32_t b_label;
  uint32_t c_label;
  uint32_t d_label;
  if (!has_fg && !has_bgl && !has_bgr) {
    a_label = row * label_step + col;
    b_label = a_label + 1;
    c_label = a_label + label_step;
    d_label = c_label + 1;
  } else {
    const uint32_t f = has_fg ? roots[fg_root] : 0;
    const uint32_t l = has_bgl ? roots[bgl_root] : 0;
    const uint32_t r = has_bgr ? roots[bgr_root] : 0;
    a_label = block.a_fg ? f : block.a_bg ? l : 0;
    b_label = block.b_fg ? f : block.b_bg ? r : 0;
    c_label = block.c_fg ? f : block.c_bg ? l : 0;
    d_label = block.d_fg ? f : block.d_bg ? r : 0;
  }
  blobs[ly][lx + 1] = a_label;
  blobs[ly][lx + 2] = b_label;
  blobs[ly + 1][lx + 1] = c_label;
  blobs[ly + 1][lx + 2] = d_label;
  if constexpr (kWriteLabels) {
    if (in_image) {
      *reinterpret_cast<uint64_t *>(labels + row * label_step + col) =
          (static_cast<uint64_t>(b_label & ~kBigBlob) << 32) |
          (a_label & ~kBigBlob);
      *reinterpret_cast<uint64_t *>(labels + (row + 1) * label_step + col) =
          (static_cast<uint64_t>(d_label & ~kBigBlob) << 32) |
          (c_label & ~kBigBlob);
    }
  }
  __syncthreads();

  // That is the end of the labeling, and the rest is the diff.
  //
  // 4) Queue the pixels on a boundary.  Each warp takes 4 rows of pixels, and
  // has its own queue.  num_queued is the same in all of its lanes.
  const uint32_t lane = thread % 32;
  const uint32_t warp = thread / 32;
  const uint32_t lanes_below = (1u << lane) - 1;
  const uint32_t x = blockIdx.x * kTilePixels + lane;
  uint32_t num_queued = 0;
#pragma unroll
  for (uint32_t i = 0; i < kTilePixels / kTileWarps; ++i) {
    const uint32_t r = warp + i * kTileWarps;
    const uint32_t y = blockIdx.y * kTilePixels + r;
    const uint32_t v0 = pixels[r][lane + 1];
    const uint32_t other = 255 - v0;
    const bool boundary =
        x != 0 && y != 0 && x + 1 < width && y + 1 < height && v0 != 127 &&
        (blobs[r][lane + 1] & kBigBlob) &&
        (pixels[r][lane + 2] == other || pixels[r + 1][lane + 2] == other ||
         pixels[r + 1][lane + 1] == other || pixels[r + 1][lane] == other);
    const uint32_t queued = __ballot_sync(~0u, boundary);
    if (boundary) {
      queue[warp][num_queued + __popc(queued & lanes_below)] = (i << 5) | lane;
    }
    num_queued += __popc(queued);
  }
  __syncwarp();

  // 5) Find the queued pixels' points, 32 pixels at a time, so that every lane
  // but the last few has work.
#pragma unroll 1
  for (uint32_t first = 0; first < num_queued; first += 32) {
    QuadBoundaryPoint point[4];
    if (first + lane < num_queued) {
      const uint32_t entry = queue[warp][first + lane];
      const uint32_t r = warp + (entry >> 5) * kTileWarps;
      const uint32_t c = (entry & 31) + 1;
      const uint32_t v0 = pixels[r][c];
      const uint32_t v1[4] = {pixels[r][c + 1], pixels[r + 1][c + 1],
                              pixels[r + 1][c], pixels[r + 1][c - 1]};
      const uint32_t v_left = pixels[r][c - 1];
      const uint32_t blob0 = blobs[r][c] & ~kBigBlob;
      const uint32_t blob1[4] = {blobs[r][c + 1], blobs[r + 1][c + 1],
                                 blobs[r + 1][c], blobs[r + 1][c - 1]};
      const uint32_t px = blockIdx.x * kTilePixels + c - 1;
      const uint32_t py = blockIdx.y * kTilePixels + r;
      // When the left pixel and 2 have different colors, one is in this
      // pixel's blob and the other in 3's, since each touches the one of its
      // color.  So the left pixel's point across 1 is at the same place as ours
      // across 3, between the same two big blobs, and ours is left out.  Pixels
      // on the image's edge have no points.
      const bool duplicate = v0 + v1[3] == 255 && v_left != 127 &&
                             v1[2] != 127 && v_left != v1[2] && px != 1;
#pragma unroll
      for (int i = 0; i < 4; ++i) {
        if (v0 + v1[i] == 255 && (blob1[i] & kBigBlob) &&
            !(i == 3 && duplicate)) {
          const uint32_t rep1 = blob1[i] & ~kBigBlob;
          point[i].set_rep0(min(blob0, rep1));
          point[i].set_rep1(max(blob0, rep1));
          point[i].set_base_xy(px, py);
          point[i].set_dxy(i);
          point[i].set_black_to_white(v1[i] > v0);
        }
      }
    }

    // Claim exactly as many entries of points as the warp has points, with one
    // atomic.  offset is how many the lanes below this one have, and then where
    // in points this lane's go.
    const uint32_t num_thread_points = point[0].nonzero() + point[1].nonzero() +
                                       point[2].nonzero() + point[3].nonzero();
    uint32_t offset;
    uint32_t num_warp_points;
    WarpScan(scan_storage[warp])
        .ExclusiveSum(num_thread_points, offset, num_warp_points);
    uint32_t warp_start = 0;
    if (lane == 0 && num_warp_points > 0) {
      warp_start = atomicAdd(num_points, num_warp_points);
    }
    offset += __shfl_sync(~0u, warp_start, 0);
#pragma unroll
    for (int i = 0; i < 4; ++i) {
      if (point[i].nonzero()) {
        points[offset++] = point[i].key;
      }
    }
  }
}

}  // namespace

void LabelImage(const GpuImage<uint8_t> input, GpuImage<uint32_t> sizes,
                uint32_t *labels, const LabelScratch &scratch, uint64_t *points,
                uint32_t *num_points, cudaStream_t stream,
                std::span<frc::apriltag::CudaEvent> kernel_events) {
  ABSL_CHECK(kernel_events.empty() || kernel_events.size() == 4u);
  auto record = [&](size_t index) {
    if (!kernel_events.empty()) {
      CHECK_CUDA(cudaEventRecord(kernel_events[index].get(), stream));
    }
  };

  ABSL_CHECK_NE(input.rows, 1u);
  ABSL_CHECK_NE(input.cols, 1u);

  // Need an even number of rows and colums, we don't need to solve the actual
  // hard problems...
  ABSL_CHECK_EQ(input.rows % 2, 0u);
  ABSL_CHECK_EQ(input.cols % 2, 0u);
  ABSL_CHECK_EQ(sizes.rows, input.rows);
  ABSL_CHECK_EQ(sizes.cols, input.cols);

  const uint32_t block_cols = input.cols / 2;
  const uint32_t block_rows = input.rows / 2;
  const dim3 tiles((block_cols + kTileBlocks - 1) / kTileBlocks,
                   (block_rows + kTileBlocks - 1) / kTileBlocks, 1);
  const dim3 tile_threads(kTileBlocks, kTileBlocks, 1);

  TileLabel<<<tiles, tile_threads, 0, stream>>>(
      input, sizes.step, scratch.tile_roots, scratch.forest, sizes.data,
      scratch.roots, scratch.num_roots);
  record(0);

  const uint32_t border_blocks =
      (tiles.y - 1) * block_cols + (tiles.x - 1) * block_rows;
  if (border_blocks > 0) {
    constexpr uint32_t kBorderThreads = 128;
    BorderMerge<<<(border_blocks + kBorderThreads - 1) / kBorderThreads,
                  kBorderThreads, 0, stream>>>(
        input, sizes.step, scratch.tile_roots, scratch.forest);
  }
  record(1);

  // Only the GPU knows the number of roots, so the grid fills the GPU once and
  // loops over them.
  static const int kResolveBlocks =
      frc::apriltag::ResidentBlocks(Resolve, kResolveThreads);
  Resolve<<<kResolveBlocks, kResolveThreads, 0, stream>>>(
      scratch.roots, scratch.num_roots, scratch.forest, sizes.data);
  record(2);

  if (labels != nullptr) {
    LabelAndDiff<true><<<tiles, tile_threads, 0, stream>>>(
        input, sizes.step, scratch.tile_roots, scratch.forest, sizes.data,
        labels, scratch.num_roots, points, num_points);
  } else {
    LabelAndDiff<false><<<tiles, tile_threads, 0, stream>>>(
        input, sizes.step, scratch.tile_roots, scratch.forest, sizes.data,
        labels, scratch.num_roots, points, num_points);
  }
  record(3);
}
