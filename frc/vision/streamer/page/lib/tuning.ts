// The Exposure tab: calibration_server's TuningStatus, as /api/latest gives it inside Status, the
// settings the page sends with SET_TUNING, and what's drawn from them.  One KAYETON camera at a
// time: the robot's shutter and analog gain, and the camera's white balance, white level, color
// matrix and filters, measured from its tags (and a color chart) in raw Bayer frames.

/** The AR0234's black pedestal and where it saturates, in 10 bit raw values. */
export const DEFAULT_BLACK = 42;
export const SATURATED = 1020;

/** Tag white's brightest channel may use this much of the range, so it never clips. */
export const GAIN_TARGET = 0.7;

/** Where the white level puts tag white in the 8 bit picture. */
export const WHITE_OUT = 205;

/**
 * R0x3060's fine gain steps, as measured (KayetonCamera::kFineAnalogGains); the code is
 * coarse << 4 | fine.
 */
const FINE_GAINS = [
  1.0, 1.002, 1.049, 1.108, 1.125, 1.154, 1.229, 1.275, 1.296, 1.365, 1.456,
  1.494, 1.546, 1.665, 1.767, 1.822,
];

/** The analog gain of R0x3060 code `code` (0 to 63). */
export function gainOfCode(code: number): number {
  const c = Math.max(0, Math.min(63, Math.round(code)));
  return 2 ** (c >> 4) * FINE_GAINS[c & 15]!;
}

/** The next code up or down that changes the gain (some fine steps repeat). */
export function stepCode(code: number, direction: 1 | -1): number {
  const gain = gainOfCode(code);
  for (let c = code + direction; c >= 0 && c <= 63; c += direction) {
    if (gainOfCode(c) !== gain) {
      return c;
    }
  }
  return code;
}

export type NoiseFilter = 0 | 1 | 2;
export const NOISE_FILTERS: {value: NoiseFilter; name: string}[] = [
  {value: 0, name: 'Off'},
  {value: 1, name: 'Medium'},
  {value: 2, name: 'Full'},
];

/** What's being tried: TuningSettings. */
export interface TuningSettings {
  shutterUs: number;
  analogGainCode: number;
  /** Red, green, blue; 64 is 1.0. */
  whiteBalance: [number, number, number];
  /** The raw value above black, white balanced, that comes out 255. */
  whiteLevel: number;
  /** Row-major 3x3, or null for the factory's. */
  colorMatrix: number[] | null;
  noiseFilter: NoiseFilter;
  /** 0 is off. */
  sharpness: number;
}

/** One Bayer channel over a region: raw values. */
export interface Channel {
  mean: number;
  p999: number;
  saturated: number;
}

/** Gr, R, B, Gb, as the server packs them. */
export type Channels = [Channel, Channel, Channel, Channel];

export interface Tag {
  id: number;
  /** x, y of its 4 corners, full size pixels. */
  corners: number[];
  sidePx: number;
  /** Its white ring (1.06x to 1.18x its outline) and black border (0.78x to 0.94x). */
  white: Channels;
  black: Channels;
}

export interface Verify {
  frames: number;
  done: boolean;
  /** The brightest tag's white ring, 8 bit red, green, blue. */
  tagWhite: [number, number, number];
  contrastToNoise: number;
  jitterPx: number;
  detections: number;
}

export interface TuningStatus {
  raw: boolean;
  settings: TuningSettings;
  black: number;
  blackMeasured: boolean;
  readNoise: number;
  tags: Tag[];
  /** The tags' rings and borders: 64 bins each of red, green, blue, over 0 to 1023. */
  histogram: {red: number[]; green: number[]; blue: number[]};
  /** How much of the range the brightest tag's white uses, red, green, blue. */
  whiteFraction: [number, number, number];
  /** The most gain this camera can take, and the least any other saved could; null if none. */
  mostGainCode: number | null;
  robotMostGainCode: number | null;
  chartFound: boolean;
  chartCaptured: boolean;
  /** Each patch's ΔE with the matrix being tried; empty without a chart. */
  chartError: number[];
  verify: Verify | null;
  /** The settings are the robot's saved ones: there's nothing to save. */
  saved: boolean;
  /** What Auto is setting now: GAIN, WHITE_BALANCE, WHITE_LEVEL or COLOR; NONE when it isn't. */
  autoStep: string;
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

function list(value: unknown): unknown[] {
  return Array.isArray(value) ? value : [];
}

function numbers(value: unknown): number[] {
  return list(value).map((v) => num(v));
}

function channel(value: unknown): Channel {
  const c = object(value) ?? {};
  return {
    mean: num(c['mean']),
    p999: num(c['p999']),
    saturated: num(c['saturated']),
  };
}

function channels(value: unknown): Channels {
  const l = list(value);
  return [channel(l[0]), channel(l[1]), channel(l[2]), channel(l[3])];
}

function triple(value: unknown, fallback: number): [number, number, number] {
  const l = numbers(value);
  return l.length === 3
    ? [l[0]!, l[1]!, l[2]!]
    : [fallback, fallback, fallback];
}

export function parseSettings(value: unknown): TuningSettings {
  const s = object(value) ?? {};
  const matrix = numbers(s['color_matrix']);
  const filter = num(s['noise_filter']);
  return {
    shutterUs: num(s['shutter_us'], 1500),
    analogGainCode: num(s['analog_gain_code'], 0x20),
    whiteBalance: triple(s['white_balance'], 64),
    whiteLevel: num(s['white_level'], 1000),
    colorMatrix: matrix.length === 9 ? matrix : null,
    noiseFilter: (filter === 1 || filter === 2 ? filter : 0) as NoiseFilter,
    sharpness: num(s['sharpness']),
  };
}

function code(value: unknown): number | null {
  const c = num(value, -1);
  return c >= 0 ? c : null;
}

/** Status.tuning, or null when it isn't tuning. */
export function parseTuning(value: unknown): TuningStatus | null {
  const t = object(value);
  if (t === null) {
    return null;
  }
  const histogram = numbers(t['histogram']);
  const bins = (i: number) =>
    histogram.length === 192
      ? histogram.slice(i * 64, i * 64 + 64)
      : new Array<number>(64).fill(0);
  const v = object(t['verify']);
  return {
    raw: t['raw'] === true,
    settings: parseSettings(t['settings']),
    black: num(t['black'], DEFAULT_BLACK),
    blackMeasured: t['black_measured'] === true,
    readNoise: num(t['read_noise']),
    tags: list(t['tags']).map((tag) => {
      const g = object(tag) ?? {};
      return {
        id: num(g['id']),
        corners: numbers(g['corners']),
        sidePx: num(g['side_px']),
        white: channels(g['white']),
        black: channels(g['black']),
      };
    }),
    histogram: {red: bins(0), green: bins(1), blue: bins(2)},
    whiteFraction: triple(t['white_fraction'], 0),
    mostGainCode: code(t['most_gain_code']),
    robotMostGainCode: code(t['robot_most_gain_code']),
    chartFound: t['chart_found'] === true,
    chartCaptured: t['chart_captured'] === true,
    chartError: numbers(t['chart_error']),
    verify:
      v === null
        ? null
        : {
            frames: num(v['frames']),
            done: v['done'] === true,
            tagWhite: triple(v['tag_white'], 0),
            contrastToNoise: num(v['contrast_to_noise']),
            jitterPx: num(v['jitter_px']),
            detections: num(v['detections']),
          },
    saved: t['saved'] === true,
    autoStep: typeof t['auto_step'] === 'string' ? t['auto_step'] : 'NONE',
  };
}

/** SET_TUNING's tuning: only what's given changes. */
export function settingsJson(settings: Partial<TuningSettings>): Json {
  const out: Json = {};
  if (settings.shutterUs !== undefined) {
    out['shutter_us'] = Math.round(settings.shutterUs);
  }
  if (settings.analogGainCode !== undefined) {
    out['analog_gain_code'] = settings.analogGainCode;
  }
  if (settings.whiteBalance !== undefined) {
    out['white_balance'] = settings.whiteBalance.map((v) => Math.round(v));
  }
  if (settings.whiteLevel !== undefined) {
    out['white_level'] = settings.whiteLevel;
  }
  if (settings.colorMatrix !== undefined) {
    // An empty matrix asks for the factory's.
    out['color_matrix'] = settings.colorMatrix ?? [];
  }
  if (settings.noiseFilter !== undefined) {
    out['noise_filter'] = settings.noiseFilter;
  }
  if (settings.sharpness !== undefined) {
    out['sharpness'] = settings.sharpness;
  }
  return out;
}

/** A tag's mean white, above black, red, green, blue (green the mean of Gr and Gb). */
export function tagWhite(tag: Tag, black: number): [number, number, number] {
  const w = tag.white;
  return [
    w[1].mean - black,
    (w[0].mean + w[3].mean) / 2 - black,
    w[2].mean - black,
  ];
}

/** The sRGB transfer function, on 0 to 1. */
export function srgbEncode(linear: number): number {
  const l = Math.max(0, Math.min(1, linear));
  return l <= 0.0031308 ? 12.92 * l : 1.055 * l ** (1 / 2.4) - 0.055;
}

/**
 * Where a tag's white comes out in the picture, 8 bit, with these settings: white balanced, over
 * the white level, sRGB encoded (the color matrix keeps a neutral neutral).  Its green.
 */
export function tagWhiteOut(
  tag: Tag,
  black: number,
  settings: TuningSettings,
): number {
  const green = tagWhite(tag, black)[1];
  return (
    255 *
    srgbEncode(
      (green * settings.whiteBalance[1]) / 64 / settings.whiteLevel,
    )
  );
}

/** How far from neutral a tag's white is after white balance: red/green and blue/green. */
export function tagCast(
  tag: Tag,
  black: number,
  whiteBalance: [number, number, number],
): {red: number; blue: number} {
  const [r, g, b] = tagWhite(tag, black);
  const green = (g * whiteBalance[1]) / 64;
  return green > 0
    ? {
        red: (r * whiteBalance[0]) / 64 / green,
        blue: (b * whiteBalance[2]) / 64 / green,
      }
    : {red: 1, blue: 1};
}

/** The bars of a histogram, each 0 to 1 of the tallest, on a square root scale so tails show. */
export function histogramBars(bins: number[], tallest: number): number[] {
  return bins.map((v) => (tallest > 0 ? Math.sqrt(v / tallest) : 0));
}

/** Shutter in ms, as shown. */
export function shutterText(us: number): string {
  return `${(us / 1000).toFixed(2)} ms`;
}

/** How far something moving `speedMps` across, `distanceM` away, smears in `shutterUs`. */
export function motionBlurPx(
  speedMps: number,
  distanceM: number,
  shutterUs: number,
  focalPx: number,
): number {
  return ((speedMps * shutterUs) / 1e6 / distanceM) * focalPx;
}

/** ΔE in words: under 3 hard to see, under 6 close, beyond that off. */
export function deltaEWord(deltaE: number): 'good' | 'close' | 'off' {
  return deltaE < 3 ? 'good' : deltaE < 6 ? 'close' : 'off';
}

/** The ColorChecker's patches, 2005 sRGB, row by row: what the chart should look like. */
export const COLOR_CHECKER: [number, number, number][] = [
  [115, 82, 68],
  [194, 150, 130],
  [98, 122, 157],
  [87, 108, 67],
  [133, 128, 177],
  [103, 189, 170],
  [214, 126, 44],
  [80, 91, 166],
  [193, 90, 99],
  [94, 60, 108],
  [157, 188, 64],
  [224, 163, 46],
  [56, 61, 150],
  [70, 148, 73],
  [175, 54, 60],
  [231, 199, 31],
  [187, 86, 149],
  [8, 133, 161],
  [243, 243, 242],
  [200, 200, 200],
  [160, 160, 160],
  [122, 122, 121],
  [85, 85, 85],
  [52, 52, 52],
];

/** 36h11's tags, 0 to 586: the ones there are sheets of. */
export const TAG_IDS = 587;

/**
 * The tag IDs in what was typed: numbers and ranges, "3, 7" or "1-4", each once, in order, at
 * most 32 of them.  Anything else is skipped.
 */
export function parseTagIds(text: string): number[] {
  const ids: number[] = [];
  for (const part of text.split(/[\s,]+/)) {
    const range = /^(\d+)(?:-(\d+))?$/.exec(part);
    if (!range) {
      continue;
    }
    const first = Number(range[1]);
    const last = range[2] === undefined ? first : Number(range[2]);
    for (let id = first; id <= last && id < TAG_IDS && ids.length < 32; ++id) {
      if (!ids.includes(id)) {
        ids.push(id);
      }
    }
  }
  return ids;
}

/** Where tag `id`'s sheet is, beside the page. */
export function tagSheetUrl(id: number): string {
  return `tags/apriltag_36h11_${id}.pdf`;
}
