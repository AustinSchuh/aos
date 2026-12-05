// Focusing a camera's lens, as the Focus tab walks someone through it: calibration_server's focus
// targets (frc/vision/calibration/focus_target.h) as Status gives them, where each is in the
// picture, how it faces the camera, whether the lens is square, and the focus record kept.

/** One focus target in the last frame. */
export interface FocusTarget {
  sheet: number;
  markers: number;
  /** The star's centre and radius, pixels. */
  x: number;
  y: number;
  radiusPx: number;
  /** The blur, pixels, if measured, and the least since the best was reset. */
  blurPx: number | null;
  bestBlurPx: number | null;
  /** Along the camera's axis, meters; and how it faces the camera, degrees. */
  distanceM: number;
  tiltDeg: number;
  /** Positive: its right side farther. */
  turnDeg: number;
  /** Positive: its bottom farther. */
  tipDeg: number;
}

/** How a lens was focused, as kept for the camera. */
export interface FocusRecord {
  realtimeNs: number;
  focusM: number;
  blurLimitPx: number;
  centreBlurPx: number;
  /** Top left, top right, bottom left, bottom right. */
  cornerBlurPx: number[];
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
      turnDeg: num(t['turn_deg']),
      tipDeg: num(t['tip_deg']),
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
    cornerBlurPx: Array.isArray(r['corner_blur_px'])
      ? (r['corner_blur_px'] as unknown[]).map((v) => num(v))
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
    corner_blur_px: record.cornerBlurPx,
    near_blur_px: record.nearBlurPx,
    locked_blur_px: record.lockedBlurPx,
  };
}

export type Place =
  'middle' | 'top left' | 'top right' | 'bottom left' | 'bottom right';

export const CORNERS: readonly Place[] = [
  'top left',
  'top right',
  'bottom left',
  'bottom right',
];

/**
 * Where in the picture a target is: the middle fifth each way, or a corner's outer third each
 * way; null in between.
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
  const across = u < 1 / 3 ? 'left' : u > 2 / 3 ? 'right' : null;
  const down = v < 1 / 3 ? 'top' : v > 2 / 3 ? 'bottom' : null;
  return across && down ? (`${down} ${across}` as Place) : null;
}

/** How much more blurred one side is than the other at which a lens counts as tilted. */
export const TILTED = 0.25;

/**
 * Whether the lens is square, from the corners' blur: left against right and top against
 * bottom, each the blurrier side over the other, less 1.  The corners are compared with each
 * other, not with the middle or the limit: a lens is softer at its edges however it's focused.
 */
export function sides(blur: Partial<Record<Place, number>>): {
  leftRight: number | null;
  topBottom: number | null;
  words: string;
  tilted: boolean;
} {
  const mean = (a?: number, b?: number) =>
    a !== undefined && b !== undefined ? (a + b) / 2 : undefined;
  const left = mean(blur['top left'], blur['bottom left']);
  const right = mean(blur['top right'], blur['bottom right']);
  const top = mean(blur['top left'], blur['top right']);
  const bottom = mean(blur['bottom left'], blur['bottom right']);
  const ratio = (a?: number, b?: number) =>
    a !== undefined && b !== undefined && a > 0 && b > 0
      ? Math.max(a, b) / Math.min(a, b) - 1
      : null;
  const leftRight = ratio(left, right);
  const topBottom = ratio(top, bottom);
  if (leftRight === null || topBottom === null) {
    return {
      leftRight,
      topBottom,
      words: 'Put a target in each corner of the picture.',
      tilted: false,
    };
  }
  const worse =
    leftRight >= topBottom
      ? {
          side: right! > left! ? 'right' : 'left',
          other: right! > left! ? 'left' : 'right',
          by: leftRight,
        }
      : {
          side: bottom! > top! ? 'bottom' : 'top',
          other: bottom! > top! ? 'top' : 'bottom',
          by: topBottom,
        };
  const tilted = worse.by > TILTED;
  return {
    leftRight,
    topBottom,
    tilted,
    words: tilted
      ? `The ${worse.side} is ${Math.round(100 * worse.by)}% blurrier than the ${worse.other}: the lens is tilted.`
      : 'The sides match: the lens is square.',
  };
}

/**
 * How to set a target so the corners are compared on one plane: square to the camera's axis
 * (parallel to the sensor, as a flat wall square to the camera holds it), and as far away as the
 * middle one.  Empty if it's set.
 */
export function facing(
  target: FocusTarget,
  middleDistanceM: number | null,
): string[] {
  const words: string[] = [];
  if (Math.abs(target.turnDeg) > 8) {
    words.push(
      `Turn it so its ${target.turnDeg > 0 ? 'right' : 'left'} side comes ${Math.round(Math.abs(target.turnDeg))}° nearer.`,
    );
  }
  if (Math.abs(target.tipDeg) > 8) {
    words.push(
      `Tip it so its ${target.tipDeg > 0 ? 'bottom' : 'top'} comes ${Math.round(Math.abs(target.tipDeg))}° nearer.`,
    );
  }
  if (middleDistanceM !== null && middleDistanceM > 0) {
    const off = target.distanceM - middleDistanceM;
    if (Math.abs(off) > 0.03 * middleDistanceM) {
      words.push(
        `Move it ${Math.round(Math.abs(off) * 100)} cm ${off > 0 ? 'nearer' : 'farther'}, as far as the middle one.`,
      );
    }
  }
  return words;
}

/**
 * Defocus blur, pixels, at `distanceM` with the lens focused at `focusM` (0 for infinity), for
 * a hyperfocal distance `hyperfocalM` at `blurPx` of blur: c H |1/x - 1/s|.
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
 * Where to put the target to focus on: at the focus distance, or, to focus at infinity, 4
 * hyperfocal distances away, where infinity is left a quarter of the blur allowed.
 */
export function targetDistanceM(focusM: number, hyperfocalM: number): number {
  return focusM > 0 ? focusM : 4 * hyperfocalM;
}

/** What the measuring marks A and B say of the print, 150 mm each if true to size. */
export function printVerdict(
  aMm: number,
  bMm: number,
): {across: number; down: number; words: string; reprint: boolean} {
  const across = aMm / 150;
  const down = bMm / 150;
  const mean = (across + down) / 2;
  if (Math.abs(mean - 0.97) < 0.01 || Math.abs(mean - 0.94) < 0.01) {
    return {
      across,
      down,
      reprint: true,
      words: `Printed at ${(100 * mean).toFixed(1)}%: Fit to page was on. Reprint at Actual size, or keep it: it's allowed for.`,
    };
  }
  if (Math.abs(across - 1) > 0.02 || Math.abs(down - 1) > 0.02) {
    return {
      across,
      down,
      reprint: true,
      words: `Printed at ${(100 * across).toFixed(1)}% across and ${(100 * down).toFixed(1)}% down. Check the measurements; if they're right, it's allowed for.`,
    };
  }
  if (Math.abs(across - down) > 0.005) {
    return {
      across,
      down,
      reprint: false,
      words: `Stretched ${(100 * Math.abs(across - down)).toFixed(1)}% between across and down: allowed for.`,
    };
  }
  return {across, down, reprint: false, words: 'Printed true to size.'};
}
