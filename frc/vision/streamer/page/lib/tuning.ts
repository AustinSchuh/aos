// Tuning one camera's exposure and color, for the Exposure tab.  calibration_server measures the
// camera's AprilTags, and a color chart, in raw Bayer frames.  It reports them in the TuningStatus
// inside Status.
//
// This parses that, builds the settings the page sends with SET_TUNING, and works out what to show.
// The settings are the robot's shutter and analog gain, and the KAYETON camera's own white balance,
// white level, color matrix and filters.

/** The AR0234's black level and the value it saturates at, as 10 bit raw values. */
export const DEFAULT_BLACK = 42;
export const SATURATED = 1020;

/**
 * How much of the range tag white's brightest channel should use.  The rest is room to keep it from
 * clipping.
 */
export const GAIN_TARGET = 0.7;

/** Where the white level puts tag white in the 8 bit picture. */
export const WHITE_OUT = 205;

/**
 * The measured gain of each fine step of the AR0234's analog gain register, R0x3060.  This is a
 * copy of KayetonCamera::kFineAnalogGains.  The register's code is coarse << 4 | fine.
 */
const FINE_GAINS = [
  1.0, 1.002, 1.049, 1.108, 1.125, 1.154, 1.229, 1.275, 1.296, 1.365, 1.456,
  1.494, 1.546, 1.665, 1.767, 1.822,
];

/** Returns the analog gain of an R0x3060 code, from 0 to 63. */
export function gainOfCode(code: number): number {
  const c = Math.max(0, Math.min(63, Math.round(code)));
  return 2 ** (c >> 4) * FINE_GAINS[c & 15]!;
}

/**
 * Returns the next code up or down with a different gain.  Returns `code` at the end of the range.
 */
export function stepCode(code: number, direction: 1 | -1): number {
  const gain = gainOfCode(code);
  for (let c = code + direction; c >= 0 && c <= 63; c += direction) {
    if (gainOfCode(c) !== gain) {
      return c;
    }
  }
  return code;
}

/**
 * How many codes a press of Darker or Brighter moves.  This is about 14%, which is enough to see.
 */
const STEPS_A_PRESS = 3;

/** Returns the code after a press up or down from `code`.  It stops at the ends of the range. */
export function pressCode(code: number, direction: 1 | -1): number {
  let c = code;
  for (let i = 0; i < STEPS_A_PRESS; ++i) {
    c = stepCode(c, direction);
  }
  return c;
}

export type NoiseFilter = 0 | 1 | 2;
export const NOISE_FILTERS: {value: NoiseFilter; name: string}[] = [
  {value: 0, name: 'Off'},
  {value: 1, name: 'Medium'},
  {value: 2, name: 'Full'},
];

/** The settings being tried.  See TuningSettings in calibration_status.fbs. */
export interface TuningSettings {
  shutterUs: number;
  analogGainCode: number;
  /** The gains of red, green and blue.  64 is 1.0. */
  whiteBalance: [number, number, number];
  /** The raw value that comes out as 255, after subtracting black and white balancing. */
  whiteLevel: number;
  /** A 3x3 matrix, row by row.  Null for the camera's factory matrix. */
  colorMatrix: number[] | null;
  noiseFilter: NoiseFilter;
  /** The sharpening.  0 is off. */
  sharpness: number;
  /** A plain camera's gain, in its own units.  A plain camera has only this and the shutter. */
  gain: number;
}

/**
 * One Bayer channel's raw values over a region.  `mean` is their mean, `p999` is their 99.9th
 * percentile, and `saturated` is the fraction that are saturated.
 */
export interface Channel {
  mean: number;
  p999: number;
  saturated: number;
}

/** In the order Gr, R, B, Gb, as calibration_server sends them. */
export type Channels = [Channel, Channel, Channel, Channel];

/** A tag in the last frame. */
export interface Tag {
  id: number;
  /** The x and y of its 4 corners, in full size pixels. */
  corners: number[];
  sidePx: number;
  /** The white ring around the tag, from 1.06 to 1.18 times the size of its outline. */
  white: Channels;
  /** The tag's black border, from 0.78 to 0.94 times the size of its outline. */
  black: Channels;
}

/** What Verify measured, in processed images.  See TuningVerify in calibration_status.fbs. */
export interface Verify {
  frames: number;
  done: boolean;
  /** The red, green and blue of the brightest tag's white ring, as 8 bit values. */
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
  /**
   * Histograms of the tags' white rings and black borders.  Each has 64 bins over the raw values
   * from 0 to 1023.
   */
  histogram: {red: number[]; green: number[]; blue: number[]};
  /** How much of the range the brightest tag's white uses, in red, green and blue. */
  whiteFraction: [number, number, number];
  /** The most analog gain this camera can take, as a code.  Null if it isn't known. */
  mostGainCode: number | null;
  /**
   * The lowest of those limits among the other cameras that have been saved.  They all share one
   * gain.  Null if there are none.
   */
  robotMostGainCode: number | null;
  chartFound: boolean;
  chartCaptured: boolean;
  /** The color error (ΔE) of each patch with the matrix being tried.  Empty without a chart. */
  chartError: number[];
  verify: Verify | null;
  /** Whether the settings are the ones the robot has saved, so there's nothing to save. */
  saved: boolean;
  /**
   * What Auto is setting now: GAIN, WHITE_BALANCE, WHITE_LEVEL or COLOR.  NONE when it isn't
   * running.
   */
  autoStep: string;
  /**
   * Whether the camera only has a shutter and a gain.  Its tags are measured in its normal
   * pictures, so their means are from 0 to 255.
   */
  plain: boolean;
  /** The range of a plain camera's gain. */
  gainMin: number;
  gainMax: number;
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
    gain: num(s['gain']),
  };
}

function code(value: unknown): number | null {
  const c = num(value, -1);
  return c >= 0 ? c : null;
}

/** Parses Status.tuning.  Returns null when it isn't tuning. */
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
    plain: t['plain'] === true,
    gainMin: num(t['gain_min']),
    gainMax: num(t['gain_max']),
  };
}

/** Builds SET_TUNING's `tuning`.  Only the settings that are given change. */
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
  if (settings.gain !== undefined) {
    out['gain'] = Math.round(settings.gain);
  }
  return out;
}

/**
 * Returns the red, green and blue of a tag's white ring above black, as mean raw values.  Green is
 * the mean of Gr and Gb.
 */
export function tagWhite(tag: Tag, black: number): [number, number, number] {
  const w = tag.white;
  return [
    w[1].mean - black,
    (w[0].mean + w[3].mean) / 2 - black,
    w[2].mean - black,
  ];
}

/**
 * The sRGB transfer function.  It maps linear light from 0 to 1 to an encoded value from 0 to 1.
 */
export function srgbEncode(linear: number): number {
  const l = Math.max(0, Math.min(1, linear));
  return l <= 0.0031308 ? 12.92 * l : 1.055 * l ** (1 / 2.4) - 0.055;
}

/**
 * Returns how bright a tag's white is in the picture with `settings`, as an 8 bit value.  The
 * camera white balances it, divides by the white level, and encodes it as sRGB.
 *
 * This only computes green.  The color matrix leaves neutral colors alone, so it isn't needed.
 */
export function tagWhiteOut(
  tag: Tag,
  black: number,
  settings: TuningSettings,
): number {
  const green = tagWhite(tag, black)[1];
  return (
    255 *
    srgbEncode((green * settings.whiteBalance[1]) / 64 / settings.whiteLevel)
  );
}

/**
 * Returns how far from neutral a tag's white is after white balance, as the ratios of red and blue
 * to green.  1 is neutral.
 */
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

/**
 * Returns the heights of a histogram's bars, relative to the tallest.  They're on a square root
 * scale, so that the tails show.
 */
export function histogramBars(bins: number[], tallest: number): number[] {
  return bins.map((v) => (tallest > 0 ? Math.sqrt(v / tallest) : 0));
}

/** Formats a shutter time in milliseconds. */
export function shutterText(us: number): string {
  return `${(us / 1000).toFixed(2)} ms`;
}

/**
 * Returns how far something smears in the image during the shutter, in pixels.  It moves across the
 * view at `speedMps`, `distanceM` away.  `focalPx` is the focal length in pixels.
 */
export function motionBlurPx(
  speedMps: number,
  distanceM: number,
  shutterUs: number,
  focalPx: number,
): number {
  return ((speedMps * shutterUs) / 1e6 / distanceM) * focalPx;
}

/**
 * Returns the longest shutter that smears by no more than `mostPx`, in milliseconds.  It's rounded
 * down to a tenth.  Returns null if even 0.1 ms smears more.
 */
export function longestShutterMs(
  speedMps: number,
  distanceM: number,
  focalPx: number,
  mostPx: number,
): number | null {
  if (!(speedMps > 0) || !(distanceM > 0) || !(focalPx > 0)) {
    return null;
  }
  const ms = (1000 * mostPx * distanceM) / (speedMps * focalPx);
  const tenths = Math.floor(ms * 10 + 1e-9) / 10;
  // 16 ms is the camera's longest shutter.
  return tenths >= 0.1 ? Math.min(tenths, 16) : null;
}

/**
 * How a step went.  `kind` is good, a problem, or neither yet.  `say` and `why` are what to tell
 * the user.
 */
export interface Verdict {
  kind: 'ok' | 'warn' | 'none';
  say: string;
  why: string;
}

/** The range around GAIN_TARGET where tag white counts as good. */
export const GAIN_OK_LOW = GAIN_TARGET - 0.15;
export const GAIN_OK_HIGH = GAIN_TARGET + 0.05;

/** How far from WHITE_OUT a plain camera's tag white may be and count as good. */
export const PLAIN_WHITE_OK = 20;

/**
 * Judges a plain camera's gain from its tag white, `white`, from 0 to 255 or null without a tag.
 * `settling` is whether it's still measuring.  `atMost` is whether the gain is at the camera's
 * maximum.
 */
export function plainGainVerdict(
  white: number | null,
  settling: boolean,
  atMost: boolean,
): Verdict {
  const use = white === null ? 0 : white / WHITE_OUT;
  // Map the white level to the scale of gainVerdict(), so that both give the same words.  A good
  // white becomes GAIN_TARGET, a brighter one becomes 1, and a darker one lands below GAIN_OK_LOW.
  const near = PLAIN_WHITE_OK / WHITE_OUT;
  const scaled =
    Math.abs(use - 1) <= near
      ? GAIN_TARGET
      : use > 1
        ? 1
        : Math.min(GAIN_TARGET * use, GAIN_OK_LOW - 0.01);
  const verdict = gainVerdict(
    white === null ? 0 : 1,
    scaled,
    settling,
    atMost,
    false,
  );
  // gainVerdict() says to aim for the green part of the bar, but plain cameras don't have the bar.
  return verdict.say.startsWith('Too dark')
    ? {...verdict, why: `Aim for a tag white of ${WHITE_OUT}.`}
    : verdict;
}

/**
 * Judges the gain from `use`, how much of the range tag white uses.  `tags` is how many tags are
 * seen, and `settling` is whether it's still measuring.  `atMost` is whether the gain is at the
 * sensor's maximum.  `atRobots` is whether it's at the most that another camera can take.
 */
export function gainVerdict(
  tags: number,
  use: number,
  settling: boolean,
  atMost: boolean,
  atRobots: boolean,
): Verdict {
  if (tags === 0) {
    return {
      kind: 'warn',
      say: "The camera can't see a tag.",
      why: 'Point it at one. If the picture is too dark to see, turn the gain up.',
    };
  }
  if (settling) {
    return {kind: 'none', say: 'Measuring…', why: 'This takes about a second.'};
  }
  if (use > GAIN_OK_HIGH) {
    return {
      kind: 'warn',
      say: 'Too bright. Press Set from the tags.',
      why: 'The white part of the tag is close to losing its detail.',
    };
  }
  if (use >= GAIN_OK_LOW) {
    return {
      kind: 'ok',
      say: 'Good. Press Next.',
      why: 'The white part of the tag is bright, with room to spare.',
    };
  }
  if (atMost) {
    return {
      kind: 'warn',
      say: "Still dark, and the gain can't go any higher.",
      why: 'Add more light, or go back to Shutter and leave it open longer.',
    };
  }
  if (atRobots) {
    return {
      kind: 'ok',
      say: 'As high as it can go. Press Next.',
      why: 'Another camera sees brighter tags, and they all share one gain.',
    };
  }
  return {
    kind: 'warn',
    say: 'Too dark. Press Set from the tags.',
    why: 'Aim for the green part of the bar.',
  };
}

/**
 * Judges the color step.  `looking` is whether it's looking for the chart, and `missed` is whether
 * it wasn't found.  `meanDeltaE` is the mean color error of the captured chart, or null without
 * one.  `fixed` is whether a color matrix has been set to fix the colors.
 */
export function colorVerdict(
  looking: boolean,
  missed: boolean,
  meanDeltaE: number | null,
  fixed: boolean,
): Verdict {
  if (looking) {
    return {
      kind: 'none',
      say: 'Looking for the chart. Hold it still.',
      why: 'This takes up to 5 seconds.',
    };
  }
  if (missed) {
    return {
      kind: 'warn',
      say: "Couldn't find the chart.",
      why: 'Bring it closer, hold it flat toward the camera, and capture again.',
    };
  }
  if (meanDeltaE === null) {
    return {
      kind: 'none',
      say: 'Hold up the color chart, then press Capture the chart.',
      why: "Don't have one? Press Next. The robot finds tags just as well.",
    };
  }
  const word = deltaEWord(meanDeltaE);
  if (word === 'off') {
    return fixed
      ? {
          kind: 'warn',
          say: 'Not good. The colors are still off.',
          why: 'Capture again with even light, no glare, and white balance set.',
        }
      : {
          kind: 'warn',
          say: 'Captured. Now press Fix the colors.',
          why: 'You can put the chart away. The colors are off right now.',
        };
  }
  return {
    kind: 'ok',
    say:
      word === 'good'
        ? 'Great. The colors look right.'
        : 'Good. The colors are close.',
    why: fixed
      ? 'Press Next.'
      : 'You can press Next, or Fix the colors to try for better.',
  };
}

/** A black level above this probably means light was getting in when it was measured. */
export const BLACK_TOO_BRIGHT = DEFAULT_BLACK + 8;

/** Describes a color error in words.  Under 3 is hard to see, and under 6 is close. */
export function deltaEWord(deltaE: number): 'good' | 'close' | 'off' {
  return deltaE < 3 ? 'good' : deltaE < 6 ? 'close' : 'off';
}

/**
 * The sRGB values of the ColorChecker's 24 patches (the 2005 values), row by row.  This is what the
 * chart should look like.
 */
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

/** How many tags the 36h11 family has.  There's a sheet to print for each one. */
export const TAG_IDS = 587;

/**
 * Parses tag IDs from text with numbers and ranges, like "3, 7" or "1-4".  Returns each ID once, in
 * the order given, up to 32 of them.  Anything else in the text is skipped.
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

/** Returns the URL of tag `id`'s sheet, relative to the page. */
export function tagSheetUrl(id: number): string {
  return `tags/apriltag_36h11_${id}.pdf`;
}
