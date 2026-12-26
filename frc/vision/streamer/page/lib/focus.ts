// Focusing a camera's lens, for the Focus tab.  calibration_server measures printed focus targets
// (frc/vision/calibration/focus_target.h) and reports them in Status.  This parses them, finds
// where each one is in the picture and how it faces the camera, and checks whether the lens is
// tilted.  It also parses and writes the record kept of how the lens was focused.

import {INFINITY_M} from './optics.js';

/** One focus target in the last frame. */
export interface FocusTarget {
  /** Which sheet it is, and how many of its markers were found. */
  sheet: number;
  markers: number;
  /** The center of the star on the target, in pixels. */
  x: number;
  y: number;
  /** The star's radius, in pixels. */
  radiusPx: number;
  /** The blur, in pixels.  Null if it couldn't be measured. */
  blurPx: number | null;
  /** The least blur since the best was reset, in pixels. */
  bestBlurPx: number | null;
  /** How far away the star is along the camera's axis, in meters. */
  distanceM: number;
  /** How far the target is tilted from facing the camera, in degrees. */
  tiltDeg: number;
  /** Its yaw, in degrees.  Positive if its left side is farther away. */
  yawDeg: number;
  /** Its pitch, in degrees.  Positive if its bottom is farther away. */
  pitchDeg: number;
}

/** How a camera's lens was focused.  See FocusRecord in calibration_status.fbs. */
export interface FocusRecord {
  realtimeNs: number;
  /** Where the lens was focused, in meters.  0 is infinity. */
  focusM: number;
  blurLimitPx: number;
  centreBlurPx: number;
  /** The blur toward each edge of the picture, in the order of EDGES. */
  edgeBlurPx: number[];
  nearBlurPx: number;
  lockedBlurPx: number;
}

type Json = Record<string, unknown>;

function object(value: unknown): Json | null {
  return typeof value === 'object' && value !== null && !Array.isArray(value)
    ? (value as Json)
    : null;
}

function num(value: unknown, fallback = 0): number {
  return typeof value === 'number' && Number.isFinite(value) ? value : fallback;
}

export function parseTargets(value: unknown): FocusTarget[] {
  if (!Array.isArray(value)) {
    return [];
  }
  return value
    .map((entry) => object(entry))
    .filter((t): t is Json => t !== null)
    .map((t) => ({
      sheet: num(t['sheet']),
      markers: num(t['markers']),
      x: num(t['x']),
      y: num(t['y']),
      radiusPx: num(t['radius_px']),
      blurPx: t['has_blur'] === true ? num(t['blur_px']) : null,
      bestBlurPx:
        typeof t['best_blur_px'] === 'number' ? num(t['best_blur_px']) : null,
      distanceM: num(t['distance_m']),
      tiltDeg: num(t['tilt_deg']),
      yawDeg: num(t['yaw_deg']),
      pitchDeg: num(t['pitch_deg']),
    }));
}

export function parseFocusRecord(value: unknown): FocusRecord | null {
  const r = object(value);
  if (r === null) {
    return null;
  }
  return {
    realtimeNs: num(r['realtime_ns']),
    focusM: num(r['focus_m']),
    blurLimitPx: num(r['blur_limit_px']),
    centreBlurPx: num(r['centre_blur_px']),
    edgeBlurPx: Array.isArray(r['edge_blur_px'])
      ? (r['edge_blur_px'] as unknown[]).map((v) => num(v))
      : [],
    nearBlurPx: num(r['near_blur_px']),
    lockedBlurPx: num(r['locked_blur_px']),
  };
}

export function focusRecordJson(record: FocusRecord): Json {
  return {
    focus_m: record.focusM,
    blur_limit_px: record.blurLimitPx,
    centre_blur_px: record.centreBlurPx,
    edge_blur_px: record.edgeBlurPx,
    near_blur_px: record.nearBlurPx,
    locked_blur_px: record.lockedBlurPx,
  };
}

export type Place = 'middle' | 'left' | 'right' | 'top' | 'bottom';

/** The edges, in the order that FocusRecord.edgeBlurPx has them. */
export const EDGES: readonly Place[] = ['left', 'right', 'top', 'bottom'];

/**
 * Returns which part of the picture a target is in, or null if it's between them.  The middle is
 * the center fifth of the picture, both across and down.  An edge is an outer third of the picture,
 * in the middle third of the other direction.
 *
 * Three targets in a row are at the left, middle and right.  After a quarter turn of the camera
 * about the middle one, the other two are at the top and bottom.
 */
export function placeOf(
  x: number,
  y: number,
  width: number,
  height: number,
): Place | null {
  const u = x / width;
  const v = y / height;
  if (Math.abs(u - 0.5) < 0.1 && Math.abs(v - 0.5) < 0.1) {
    return 'middle';
  }
  const middleAcross = Math.abs(u - 0.5) < 1 / 6;
  const middleDown = Math.abs(v - 0.5) < 1 / 6;
  if (middleDown && (u < 1 / 3 || u > 2 / 3)) {
    return u < 0.5 ? 'left' : 'right';
  }
  if (middleAcross && (v < 1 / 3 || v > 2 / 3)) {
    return v < 0.5 ? 'top' : 'bottom';
  }
  return null;
}

/** How many of the last blur measurements at an edge to take the median of. */
export const EDGE_MEASUREMENTS = 7;

/**
 * Returns the median of `values`, or null if there are none.  The median ignores a sheet that
 * flutters for a frame or two.
 */
export function median(values: readonly number[]): number | null {
  if (values.length === 0) {
    return null;
  }
  const sorted = [...values].sort((a, b) => a - b);
  const half = Math.floor(sorted.length / 2);
  return sorted.length % 2 === 1
    ? sorted[half]!
    : (sorted[half - 1]! + sorted[half]!) / 2;
}

/** How much blurrier one side is than the other when the lens counts as tilted, as a fraction. */
export const TILTED = 0.25;

/**
 * Checks whether the lens is tilted, from the blur at each edge of the picture.  `leftRight` and
 * `topBottom` are how much blurrier the worse side of each pair is than the other, as a fraction.
 * Each is null until both of its sides are measured.
 *
 * Every lens is softer at its edges, however it's focused.  So this compares the edges with each
 * other, not with the middle or the blur limit.  The pairs are measured one at a time, with a
 * quarter turn of the camera in between.
 */
export function sides(blur: Partial<Record<Place, number>>): {
  leftRight: number | null;
  topBottom: number | null;
  words: string;
  tilted: boolean;
} {
  const {left, right, top, bottom} = blur;
  const ratio = (a?: number, b?: number) =>
    a !== undefined && b !== undefined && a > 0 && b > 0
      ? Math.max(a, b) / Math.min(a, b) - 1
      : null;
  const leftRight = ratio(left, right);
  const topBottom = ratio(top, bottom);
  if (leftRight === null && topBottom === null) {
    return {
      leftRight,
      topBottom,
      words: 'Put a target near the left edge and one near the right edge.',
      tilted: false,
    };
  }
  const worse =
    (leftRight ?? -1) >= (topBottom ?? -1)
      ? {
          side: right! > left! ? 'right' : 'left',
          other: right! > left! ? 'left' : 'right',
          by: leftRight!,
        }
      : {
          side: bottom! > top! ? 'bottom' : 'top',
          other: bottom! > top! ? 'top' : 'bottom',
          by: topBottom!,
        };
  const tilted = worse.by > TILTED;
  return {
    leftRight,
    topBottom,
    tilted,
    words: tilted
      ? `Crooked: the ${worse.side} is ${Math.round(100 * worse.by)}% blurrier than the ${worse.other}.`
      : leftRight === null || topBottom === null
        ? `${leftRight === null ? 'Top and bottom' : 'Left and right'} match. Now turn the camera onto its side, the way you'd turn a phone, and point it at the middle target again.`
        : 'All sides match. The lens is straight.',
  };
}

/**
 * Returns how to move a target so that the edges are compared on one plane.  The target should be
 * parallel to the sensor, and as far away as the middle one.  Returns an empty list if it is.
 */
export function facing(
  target: FocusTarget,
  middleDistanceM: number | null,
): string[] {
  const words: string[] = [];
  if (Math.abs(target.yawDeg) > 8) {
    words.push(
      `Turn its ${target.yawDeg > 0 ? 'left' : 'right'} side ${Math.round(Math.abs(target.yawDeg))}° closer.`,
    );
  }
  if (Math.abs(target.pitchDeg) > 8) {
    words.push(
      `Tip its ${target.pitchDeg > 0 ? 'bottom' : 'top'} ${Math.round(Math.abs(target.pitchDeg))}° closer.`,
    );
  }
  if (middleDistanceM !== null && middleDistanceM > 0) {
    const off = target.distanceM - middleDistanceM;
    if (Math.abs(off) > 0.03 * middleDistanceM) {
      words.push(
        `Move it ${Math.round(Math.abs(off) * 100)} cm ${off > 0 ? 'closer' : 'farther'}.`,
      );
    }
  }
  return words;
}

/**
 * How close to the near limit a target must be to check the blur there, as a fraction of the limit.
 * This matches the tolerance of atAim in app/focus.ts.
 */
const AT_NEAR = 0.05;

/**
 * Checks that the lens is sharp enough at its near limit, `nearM`.  It uses a target `distanceM`
 * away that measures `blurPx` of blur, where up to `limitPx` is sharp.
 *
 * `say` and `why` are what to tell the user.  `good` and `bad` are whether the lens passed or
 * failed.  Both are false until the target is in place and its blur is measured.
 */
export function nearCheck(
  distanceM: number | null,
  nearM: number | null,
  blurPx: number | null,
  limitPx: number,
): {say: string; why: string; good: boolean; bad: boolean} {
  if (nearM === null) {
    return {
      say: 'Enter the lens on the Lens step first.',
      why: 'The page needs it to work out the closest distance to check.',
      good: false,
      bad: false,
    };
  }
  const place = 'Keep it in the middle of the picture, facing the camera.';
  if (distanceM === null) {
    return {
      say: `Hold a target ${nearM.toFixed(2)} m from the camera.`,
      why: `${place} That's the closest this lens should be sharp.`,
      good: false,
      bad: false,
    };
  }
  const off = distanceM - nearM;
  if (Math.abs(off) > AT_NEAR * nearM) {
    return {
      say: `Move it ${Math.round(Math.abs(off) * 100)} cm ${off > 0 ? 'closer' : 'farther away'}.`,
      why: place,
      good: false,
      bad: false,
    };
  }
  if (blurPx === null) {
    return {
      say: "Can't measure the blur.",
      why: 'Light the star evenly, and keep it all in view.',
      good: false,
      bad: false,
    };
  }
  return blurPx <= limitPx
    ? {
        say: 'Still sharp this close. Press Next.',
        why: 'The lens passes this check.',
        good: true,
        bad: false,
      }
    : {
        say: 'Too blurry this close.',
        why: 'Go back to Focus and try again, or check the lens numbers.',
        good: false,
        bad: true,
      };
}

/**
 * Returns the defocus blur at `distanceM`, in pixels, with the lens focused at `focusM` (0 for
 * infinity).  `hyperfocalM` is the hyperfocal distance for `blurPx` of blur.  With those as H and
 * c, the blur is c H |1 / distance - 1 / focus|.
 */
export function blurAt(
  distanceM: number,
  focusM: number,
  hyperfocalM: number,
  blurPx: number,
): number {
  return (
    blurPx *
    hyperfocalM *
    Math.abs(1 / distanceM - (focusM > 0 ? 1 / focusM : 0))
  );
}

/**
 * Returns how far away to put the target to focus on, in meters.  To focus at infinity (`focusM` of
 * 0), it goes 4 hyperfocal distances away.  With the lens focused there, the blur at infinity is
 * only a quarter of the limit.
 */
export function targetDistanceM(focusM: number, hyperfocalM: number): number {
  return focusM > 0 ? focusM : 4 * hyperfocalM;
}

/**
 * The layout of the chart of blur against distance, in its SVG's units.  Distance goes across on a
 * log scale, from nearM to farM.  After a break comes infinity.  Blur goes up, from 0 to maxPx.
 */
export const BLUR_CHART = {
  width: 340,
  height: 144,
  left: 34,
  right: 292,
  infinity: 320,
  top: 18,
  bottom: 118,
  nearM: 0.3,
  farM: INFINITY_M,
  maxPx: 6,
} as const;

/** What to draw for the chart of blur against distance, in its SVG's units. */
export interface BlurChart {
  /** The blur from BLUR_CHART's nearM to farM, as an SVG path. */
  curve: string;
  /** The blur from farM on to infinity, as an SVG path. */
  toInfinity: string;
  infinityY: number;
  /** The range in focus. */
  band: {x: number; width: number} | null;
  limitY: number;
  /** The labeled distances. */
  ticks: {x: number; label: string}[];
  /** The ticks between them, at 1 to 9 times each power of 10. */
  minorTicks: number[];
  blurTicks: {y: number; label: string}[];
  /** The hyperfocal distance.  Null if it's off the chart. */
  hyperfocal: {x: number; label: string} | null;
  /** How far away the target is.  Null if it's off the chart or not known. */
  targetX: number | null;
}

/**
 * Lays out the chart of blur against distance.  The lens is focused at `focusM` (0 for infinity),
 * and its hyperfocal distance is `hyperfocalM` for `limitPx` of blur.  It's in focus from `nearM`
 * to `farM` (null for infinity).  The target is at `targetM`.  Distances are in meters.
 */
export function blurChart(
  focusM: number,
  hyperfocalM: number,
  limitPx: number,
  nearM: number | null,
  farM: number | null,
  targetM: number | null,
): BlurChart {
  const c = BLUR_CHART;
  const decades = Math.log10(c.farM / c.nearM);
  // x() and y() convert a distance and a blur to the chart's units.
  const x = (m: number) =>
    m === Infinity
      ? c.infinity
      : c.left + (Math.log10(m / c.nearM) / decades) * (c.right - c.left);
  const y = (px: number) =>
    c.bottom - (Math.min(px, c.maxPx) / c.maxPx) * (c.bottom - c.top);
  const blur = (m: number) => blurAt(m, focusM, hyperfocalM, limitPx);
  // Draw the curve through points evenly spaced on the log scale.
  let curve = '';
  for (let i = 0; i <= 120; i++) {
    const m = c.nearM * 10 ** ((i / 120) * decades);
    curve += `${i ? 'L' : 'M'}${x(m).toFixed(1)},${y(blur(m)).toFixed(1)}`;
  }
  const infinityY = y(blur(Infinity));
  const shown = (m: number) => m >= c.nearM && m <= c.farM;
  const metres = (m: number) => `${m.toFixed(2)} m`;
  const minorTicks: number[] = [];
  for (const decade of [0.1, 1, 10]) {
    for (let k = 1; k <= 9; k++) {
      const m = k * decade;
      if (shown(m)) minorTicks.push(x(m));
    }
  }
  return {
    curve,
    toInfinity: `M${c.right},${y(blur(c.farM)).toFixed(1)}L${c.infinity},${infinityY.toFixed(1)}`,
    infinityY,
    band:
      nearM !== null
        ? {
            x: x(Math.max(nearM, c.nearM)),
            width:
              (farM !== null ? x(Math.min(farM, c.farM)) : c.infinity + 8) -
              x(Math.max(nearM, c.nearM)),
          }
        : null,
    limitY: y(limitPx),
    ticks: [0.5, 1, 2, 5, 10, 20].map((m) => ({x: x(m), label: `${m}`})),
    minorTicks,
    blurTicks: [0, 2, 4, 6].map((px) => ({y: y(px), label: `${px}`})),
    hyperfocal: shown(hyperfocalM)
      ? {x: x(hyperfocalM), label: `H ${metres(hyperfocalM)}`}
      : null,
    targetX: targetM !== null && shown(targetM) ? x(targetM) : null,
  };
}

/**
 * Checks the size of a printed target from `aMm` and `bMm`, the measured lengths of its marks A and
 * B.  Each mark is 150 mm at the right size.  `across` and `down` are the print's scale.  `reprint`
 * is whether to show `words` as a warning.
 */
export function printVerdict(
  aMm: number,
  bMm: number,
): {across: number; down: number; words: string; reprint: boolean} {
  const across = aMm / 150;
  const down = bMm / 150;
  const mean = (across + down) / 2;
  // About 97% or 94% is probably from Fit to page.
  if (Math.abs(mean - 0.97) < 0.01 || Math.abs(mean - 0.94) < 0.01) {
    return {
      across,
      down,
      reprint: true,
      words: `Printed at ${(100 * mean).toFixed(1)}%, probably because of Fit to page. That's OK: the page corrects for it.`,
    };
  }
  if (Math.abs(across - 1) > 0.02 || Math.abs(down - 1) > 0.02) {
    return {
      across,
      down,
      reprint: true,
      words: `Printed at ${(100 * across).toFixed(1)}% across, ${(100 * down).toFixed(1)}% down. Measure A and B again.`,
    };
  }
  if (Math.abs(across - down) > 0.005) {
    return {
      across,
      down,
      reprint: false,
      words: `Stretched ${(100 * Math.abs(across - down)).toFixed(1)}% one way. That's OK: the page corrects for it.`,
    };
  }
  return {across, down, reprint: false, words: 'Printed at the right size.'};
}
