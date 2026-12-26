// The calibration session that the Intrinsics tab shows and controls.  This parses
// calibration_server's Status and Session messages from /calibration, in the JSON that /api/latest
// gives.  It also has the commands the page sends, and works out what to draw and what to tell the
// person holding the board.

import {
  FocusRecord,
  FocusTarget,
  parseFocusRecord,
  parseTargets,
} from './focus.js';
import {Calibration, parseCalibration} from './intrinsics.js';
import {parseTuning, TuningStatus} from './tuning.js';

export type SessionState =
  | 'IDLE'
  | 'COLLECTING'
  | 'SOLVING'
  | 'SOLVED'
  | 'VALIDATING'
  | 'FOCUSING'
  | 'TUNING';

export type FrameVerdict =
  | 'NO_IMAGE'
  | 'TOO_FEW_CORNERS'
  | 'NO_POSE'
  | 'MOVE_TO_NEW_POSE'
  | 'HOLD_STILL'
  | 'CAPTURED'
  | 'NOT_COLLECTING'
  | 'TARGET_REACHED'
  | 'TOO_CLOSE'
  | 'TOO_FAR'
  | 'BAD_LIGHT';

/** How storing the solve in the camera's flash is going.  The FLASH command starts it. */
export type FlashState = 'NONE' | 'FLASHING' | 'FLASHED' | 'FAILED';

/** calibration_server's live summary.  It's sent at about 5 Hz. */
export interface SessionStatus {
  sessionId: string;
  state: SessionState;
  camera: number;
  verdict: FrameVerdict;
  corners: number;
  minCorners: number;
  /**
   * How far off a ray through the image may be if the lens is solved now, in pixels.  It's the mean
   * over the image.  Null before the first image.
   */
  uncertaintyPx: number | null;
  /**
   * How much capturing this frame would shrink uncertaintyPx, as a fraction.  Null without the
   * board's pose.
   */
  viewGain: number | null;
  /**
   * The viewGain that gets a still frame captured.  A frame with less is still captured if the
   * board is on its target, or in some cases if it's held still for a while.
   */
  minGain: number;
  /** How far the corners moved in the last fifth of a second, in pixels. */
  motionPx: number | null;
  /** Whether the board is still enough to capture. */
  still: boolean;
  /**
   * Where to put the board next: x and y of its 4 corners in the image, in pixels, in order around
   * the board from its origin.  Null without a target.
   */
  targetOutline: number[] | null;
  /** Where the board is now, in the same form.  Null without its pose. */
  boardOutline: number[] | null;
  /** How much the board overlaps its target, from 0 to 1 (intersection over union). */
  onTarget: number;
  /**
   * How much farther from the camera the side of the board at the right of the image has to go, to
   * be tilted like its target, in degrees.  Null without a target and the board's pose.
   */
  tiltRight: number | null;
  /** The same for the side of the board at the bottom of the image. */
  tiltBottom: number | null;
  /**
   * How far the board is turned clockwise in the image from its target, in degrees.  It's from -90
   * to 90, because half a turn looks the same.
   */
  turn: number | null;
  /** How much farther from the camera the board is than its target, in meters. */
  awayM: number | null;
  /**
   * The smallest awayM that keeps the board in focus at its current tilt, in meters.  Null without
   * the lens.
   */
  sharpFromM: number | null;
  /** The lens's hyperfocal distance, in meters.  Null without the lens. */
  hyperfocalM: number | null;
  /** The nearest distance in focus, in meters.  Null without the lens. */
  inFocusNearM: number | null;
  /** The farthest distance in focus, in meters.  Null if it's infinite, or without the lens. */
  inFocusFarM: number | null;
  /**
   * The distances to the nearest and farthest corners, in meters.  Null without the board's pose.
   */
  nearestM: number | null;
  farthestM: number | null;
  /** The focus targets in the last frame, while focusing. */
  targets: FocusTarget[];
  captures: number;
  /**
   * The least captures to take.  The session is finished once it has this many and
   * worstUncertaintyPx is at most goodPx.  Collecting goes on until maxCaptures.
   */
  targetCaptures: number;
  /** Like uncertaintyPx, but the mean over only the worst tenth of the image. */
  worstUncertaintyPx: number | null;
  goodPx: number;
  maxCaptures: number;
  /** The fewest captures the robot solves from. */
  leastToSolve: number;
  /** The fewest captures a solve has to have to be saved or flashed. */
  leastToSave: number;
  /** How storing the solve in the camera's flash is going. */
  flashState: FlashState;
  /** Why storing it failed, or '' if it didn't. */
  flashError: string;
  /** Whether the camera has flash to store a calibration in.  Only KAYETON cameras do. */
  cameraHasFlash: boolean;
  /** The camera ID stored in the flash, or '' if there is none. */
  storedCameraId: string;
  /** When the stored calibration was made, or null if there is none. */
  storedCalibrationDate: Date | null;
  /** Why the flash couldn't be read, or '' if it could. */
  storedError: string;
  /** Whether capturing is on hold while the user enters the board and camera. */
  holding: boolean;
  /** How many of the board's corners in the last frame are too dark. */
  dim: number;
  /** Whether so many corners are dark that the frame isn't captured automatically. */
  badLight: boolean;
  error: string;
  /** Changes when there's a new Session to fetch. */
  sessionSequence: number;
  /** What tuning is measuring and trying.  Null when it isn't tuning. */
  tuning: TuningStatus | null;
}

/** A ChArUco board.  Lengths are in meters. */
export interface Board {
  squaresX: number;
  squaresY: number;
  squareLength: number;
  markerLength: number;
  dictionary: string;
}

export interface SavedBoard {
  name: string;
  board: Board;
  preset: boolean;
}

export interface Corner {
  x: number;
  y: number;
  id: number;
}

export interface Capture {
  timestampNs: number;
  corners: Corner[];
  /** The board's pose, board to camera.  rvec is an angle-axis rotation, and tvec is in meters. */
  rvec: number[];
  tvec: number[];
  /** The session's mean uncertainty right after this capture was added, in pixels. */
  uncertaintyPx: number;
}

/**
 * A camera's lens and sensor, as the user entered them.  See LensSpec in calibration_status.fbs.
 */
export interface LensSpec {
  fNumber: number;
  focalLengthMm: number;
  sensor: string;
  pixelPitchUm: number;
  blurPx: number;
  /** The distance the lens is focused at, in meters.  0 is infinity. */
  focusM: number;
}

/**
 * How far off the solve likely is.  calibration_server estimates this by solving random halves of
 * the captures.  The real error is less than the pixel errors here 9 times in 10.
 */
export interface SplitCheck {
  captures: number;
  splits: number;
  /** The error in each cell of a gridX by gridY grid over the image, row by row. */
  map: number[];
  gridX: number;
  gridY: number;
  /** The root mean square of the error over the image. */
  meanPx: number;
  /** The same over the worst tenth of the image. */
  worstPx: number;
  bendSigmaMm: number;
  stretchSigmaMm: number | null;
}

export interface Solve {
  calibration: Calibration | null;
  /** The CameraCalibration exactly as calibration_server sent it, for saving. */
  raw: unknown;
  reprojectionError: number;
  captureErrors: number[];
  /**
   * The error of each corner in each capture, in pixels.  Empty if calibration_server left them out
   * to keep the message small enough to send.
   */
  residuals: {dx: number; dy: number}[][];
  valid: boolean;
  validationError: string;
  savedPath: string;
  downloadPath: string;
  /** How many captures this was solved from.  Captures added since aren't in it. */
  captures: number;
  /** How far from flat the solve found the board to be, in millimeters. */
  boardBendMm: number;
  /**
   * How much taller the board is than it should be, in millimeters.  Null until there are captures
   * of it both across and on its side.
   */
  boardStretchMm: number | null;
  /**
   * The coefficients of x², x·y and y² in the board's depth, in millimeters.  x and y go from -1/2
   * to 1/2 across and down the board.  See BoardBend in intrinsics_solver.h.
   */
  boardBendTermsMm: number[];
  splitCheck: SplitCheck | null;
  error: string;
}

/** The whole session.  calibration_server sends it after each change. */
export interface Session {
  sessionId: string;
  /** Where the page is in the workflow, as JSON.  See page_state.ts. */
  pageState: string;
  state: SessionState;
  camera: number;
  cameraId: string;
  imageWidth: number;
  imageHeight: number;
  board: Board | null;
  boardImagePath: string;
  boards: SavedBoard[];
  targetCaptures: number;
  captures: Capture[];
  /** The camera's calibration when the session started. */
  current: Calibration | null;
  solve: Solve | null;
  /** The URL path where robot_server serves the last export of the captures' images. */
  imagesDownloadPath: string;
  /** How many captures' images are in that export. */
  imagesExported: number;
  /** How far off a ray through each cell of a gridX by gridY grid may be, in pixels, row by row. */
  uncertaintyMap: number[];
  gridX: number;
  gridY: number;
  /** The camera's lens, as the user entered it. */
  lens: LensSpec | null;
  /** The focal length estimated from the captures, in pixels. */
  estimatedFocalPx: number | null;
  /** The estimated angle the image spans from side to side, including distortion, in degrees. */
  estimatedFovHDeg: number | null;
  /** The same from corner to corner. */
  estimatedFovDDeg: number | null;
  /** The size the focus targets printed at, relative to the right size, across and down. */
  printAcross: number;
  printDown: number;
  /** The camera's last focus record. */
  focus: FocusRecord | null;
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

function optionalNum(value: unknown): number | null {
  return typeof value === 'number' && Number.isFinite(value) ? value : null;
}

/** Parses a quadrilateral, as x and y of its 4 corners.  Returns null if it isn't one. */
function outline(value: unknown): number[] | null {
  const xy = list(value).map((v) => num(v));
  return xy.length === 8 ? xy : null;
}

function str(value: unknown): string {
  return typeof value === 'string' ? value : '';
}

function list(value: unknown): unknown[] {
  return Array.isArray(value) ? value : [];
}

const STATES: SessionState[] = [
  'IDLE',
  'COLLECTING',
  'SOLVING',
  'SOLVED',
  'VALIDATING',
  'FOCUSING',
  'TUNING',
];

function state(value: unknown): SessionState {
  return STATES.includes(value as SessionState)
    ? (value as SessionState)
    : 'IDLE';
}

export function parseStatus(message: unknown): SessionStatus | null {
  const m = object(message);
  if (m === null) {
    return null;
  }
  return {
    sessionId: str(m['session_id']),
    state: state(m['state']),
    camera: num(m['camera'], -1),
    verdict: (str(m['verdict']) || 'NOT_COLLECTING') as FrameVerdict,
    corners: num(m['corners']),
    minCorners: num(m['min_corners'], 15),
    uncertaintyPx: optionalNum(m['uncertainty_px']),
    viewGain: optionalNum(m['view_gain']),
    minGain: num(m['min_gain'], 0.005),
    motionPx: optionalNum(m['motion_px']),
    still: m['still'] === true,
    targetOutline: outline(m['target_outline']),
    boardOutline: outline(m['board_outline']),
    onTarget: num(m['on_target']),
    tiltRight: optionalNum(m['tilt_right']),
    tiltBottom: optionalNum(m['tilt_bottom']),
    turn: optionalNum(m['turn']),
    awayM: optionalNum(m['away_m']),
    sharpFromM: optionalNum(m['sharp_from_m']),
    hyperfocalM: optionalNum(m['hyperfocal_m']),
    inFocusNearM: optionalNum(m['in_focus_near_m']),
    inFocusFarM: optionalNum(m['in_focus_far_m']),
    nearestM: optionalNum(m['nearest_m']),
    farthestM: optionalNum(m['farthest_m']),
    targets: parseTargets(m['targets']),
    captures: num(m['captures']),
    targetCaptures: num(m['target_captures'], 40),
    worstUncertaintyPx: optionalNum(m['worst_uncertainty_px']),
    goodPx: num(m['good_px'], GOOD_PX),
    maxCaptures: num(m['max_captures'], 500),
    leastToSolve: num(m['least_to_solve'], 10),
    leastToSave: num(m['least_to_save'], 20),
    flashState: (str(m['flash_state']) || 'NONE') as FlashState,
    flashError: str(m['flash_error']),
    cameraHasFlash: m['camera_has_flash'] === true,
    storedCameraId: str(m['stored_camera_id']),
    storedCalibrationDate:
      typeof m['stored_calibration_timestamp'] === 'number' &&
      m['stored_calibration_timestamp'] > 0
        ? new Date(m['stored_calibration_timestamp'] / 1e6)
        : null,
    storedError: str(m['stored_error']),
    holding: m['holding'] === true,
    dim: num(m['dim']),
    badLight: m['bad_light'] === true,
    error: str(m['error']),
    sessionSequence: num(m['session_sequence']),
    tuning: parseTuning(m['tuning']),
  };
}

export function parseBoard(value: unknown): Board | null {
  const b = object(value);
  if (b === null) {
    return null;
  }
  return {
    squaresX: num(b['squares_x']),
    squaresY: num(b['squares_y']),
    squareLength: num(b['square_length']),
    markerLength: num(b['marker_length']),
    dictionary: str(b['dictionary']),
  };
}

/** Converts a board to the JSON of calibration.fbs's BoardSpec. */
export function boardJson(board: Board): Json {
  return {
    squares_x: board.squaresX,
    squares_y: board.squaresY,
    square_length: board.squareLength,
    marker_length: board.markerLength,
    dictionary: board.dictionary,
  };
}

function parseSplitCheck(value: unknown): SplitCheck | null {
  const c = object(value);
  if (c === null) {
    return null;
  }
  return {
    captures: num(c['captures']),
    splits: num(c['splits']),
    map: list(c['map_px']).map((v) => num(v)),
    gridX: num(c['grid_x']),
    gridY: num(c['grid_y']),
    meanPx: num(c['mean_px']),
    worstPx: num(c['worst_px']),
    bendSigmaMm: num(c['bend_sigma_mm']),
    stretchSigmaMm: optionalNum(c['stretch_sigma_mm']),
  };
}

function parseSolve(value: unknown): Solve | null {
  const s = object(value);
  if (s === null) {
    return null;
  }
  return {
    calibration: parseCalibration(s['calibration']),
    raw: s['calibration'] ?? null,
    reprojectionError: num(s['reprojection_error']),
    captureErrors: list(s['capture_errors']).map((e) => num(e)),
    residuals: list(s['residuals']).map((capture) =>
      list(object(capture)?.['residuals']).map((r) => ({
        dx: num(object(r)?.['dx']) / 100,
        dy: num(object(r)?.['dy']) / 100,
      })),
    ),
    valid: s['valid'] === true,
    validationError: str(s['validation_error']),
    savedPath: str(s['saved_path']),
    downloadPath: str(s['download_path']),
    captures: num(s['captures']),
    boardBendMm: num(s['board_bend_mm']),
    boardStretchMm: optionalNum(s['board_stretch_mm']),
    boardBendTermsMm: list(s['board_bend_terms_mm']).map((v) => num(v)),
    splitCheck: parseSplitCheck(s['split_check']),
    error: str(s['error']),
  };
}

function parseLens(value: unknown): LensSpec | null {
  const l = object(value);
  if (l === null) {
    return null;
  }
  return {
    fNumber: num(l['f_number']),
    focalLengthMm: num(l['focal_length_mm']),
    sensor: str(l['sensor']),
    pixelPitchUm: num(l['pixel_pitch_um']),
    blurPx: num(l['blur_px'], 2),
    focusM: num(l['focus_m']),
  };
}

/** Converts a lens to the JSON of calibration_status.fbs's LensSpec. */
export function lensJson(lens: LensSpec): Json {
  return {
    f_number: lens.fNumber,
    focal_length_mm: lens.focalLengthMm,
    sensor: lens.sensor,
    pixel_pitch_um: lens.pixelPitchUm,
    blur_px: lens.blurPx,
    focus_m: lens.focusM,
  };
}

export function parseSession(message: unknown): Session | null {
  const m = object(message);
  if (m === null) {
    return null;
  }
  return {
    sessionId: str(m['session_id']),
    pageState: str(m['page_state']),
    state: state(m['state']),
    camera: num(m['camera'], -1),
    cameraId: str(m['camera_id']),
    imageWidth: num(m['image_width']),
    imageHeight: num(m['image_height']),
    board: parseBoard(m['board']),
    boardImagePath: str(m['board_image_path']),
    boards: list(m['boards'])
      .map((entry) => {
        const e = object(entry);
        const board = parseBoard(e?.['board']);
        return e && board
          ? {name: str(e['name']), board, preset: e['preset'] === true}
          : null;
      })
      .filter((b): b is SavedBoard => b !== null),
    targetCaptures: num(m['target_captures'], 40),
    captures: list(m['captures']).map((entry) => {
      const c = object(entry);
      return {
        timestampNs: num(c?.['monotonic_timestamp_ns']),
        corners: list(c?.['corners']).map((corner) => ({
          x: num(object(corner)?.['x']),
          y: num(object(corner)?.['y']),
          id: num(object(corner)?.['id']),
        })),
        rvec: list(c?.['rvec']).map((v) => num(v)),
        tvec: list(c?.['tvec']).map((v) => num(v)),
        uncertaintyPx: num(c?.['uncertainty_px']),
      };
    }),
    current: parseCalibration(m['current']),
    solve: parseSolve(m['solve']),
    imagesDownloadPath: str(m['images_download_path']),
    imagesExported: num(m['images_exported']),
    uncertaintyMap: list(m['uncertainty_map']).map((v) => num(v)),
    gridX: num(m['uncertainty_grid_x']),
    gridY: num(m['uncertainty_grid_y']),
    lens: parseLens(m['lens']),
    estimatedFocalPx: optionalNum(m['estimated_focal_px']),
    estimatedFovHDeg: optionalNum(m['estimated_fov_h_deg']),
    estimatedFovDDeg: optionalNum(m['estimated_fov_d_deg']),
    printAcross: num(m['print_across'], 1),
    printDown: num(m['print_down'], 1),
    focus: parseFocusRecord(m['focus']),
  };
}

/**
 * How much the board must overlap its target to be on it.  This matches kOnTarget in
 * calibration_server_lib.cc.
 */
export const ON_TARGET = 0.8;

function centre(xy: number[]): [number, number] {
  return [
    (xy[0]! + xy[2]! + xy[4]! + xy[6]!) / 4,
    (xy[1]! + xy[3]! + xy[5]! + xy[7]!) / 4,
  ];
}

function area(xy: number[]): number {
  let twice = 0;
  for (let i = 0; i < 4; ++i) {
    const j = (i + 1) % 4;
    twice += xy[2 * i]! * xy[2 * j + 1]! - xy[2 * j]! * xy[2 * i + 1]!;
  }
  return Math.abs(twice) / 2;
}

function side(xy: number[], i: number, j: number): number {
  return Math.hypot(xy[2 * j]! - xy[2 * i]!, xy[2 * j + 1]! - xy[2 * i + 1]!);
}

/** Returns the direction in the image of the board's x axis, its long side, in radians. */
function along(xy: number[]): number {
  return Math.atan2(
    xy[3]! + xy[5]! - xy[1]! - xy[7]!,
    xy[2]! + xy[4]! - xy[0]! - xy[6]!,
  );
}

/**
 * Converts an outline from the image to a screen `width` pixels wide, which may be mirrored.
 *
 * The outline starts at the board's origin, which can be at any corner on the screen.  The result
 * starts at the top left corner on the screen instead, and goes clockwise.
 */
function onScreen(xy: number[], width: number, mirrored: boolean): number[] {
  const points = [0, 1, 2, 3].map((i): [number, number] => [
    mirrored ? width - xy[2 * i]! : xy[2 * i]!,
    xy[2 * i + 1]!,
  ]);
  const cx = points.reduce((sum, p) => sum + p[0], 0) / 4;
  const cy = points.reduce((sum, p) => sum + p[1], 0) / 4;
  // Sort them clockwise.  The angle increases clockwise because y is down.
  points.sort(
    (a, b) =>
      Math.atan2(a[1] - cy, a[0] - cx) - Math.atan2(b[1] - cy, b[0] - cx),
  );
  // Start from the top left corner, which has the smallest x + y.
  let first = 0;
  points.forEach((p, i) => {
    if (p[0] + p[1] < points[first]![0] + points[first]![1]) first = i;
  });
  return [0, 1, 2, 3].flatMap((i) => points[(first + i) % 4]!);
}

/**
 * How far off its target the board can be before the page says to fix it, in tilt, turn and
 * distance.  Smaller errors are hard to hold.
 */
const TILT_DEGREES = 12;
const TURN_DEGREES = 10;
const AWAY_M = 0.08;

/** How far the board's pose is from its target's, as seen on the screen. */
interface PoseOff {
  /** How much farther away the board's right side has to go, in degrees. */
  right: number;
  /** How much farther away the board's bottom has to go, in degrees. */
  bottom: number;
  /** How far clockwise the board is turned from its target, in degrees. */
  turn: number;
  /** How much farther away the board is than its target, in meters. */
  away: number;
}

/** Returns null without both poses. */
function poseOff(status: SessionStatus, mirrored: boolean): PoseOff | null {
  if (status.tiltRight === null || status.tiltBottom === null) return null;
  const flip = mirrored ? -1 : 1;
  return {
    right: flip * status.tiltRight,
    bottom: status.tiltBottom,
    turn: flip * (status.turn ?? 0),
    away: status.awayM ?? 0,
  };
}

/** Formats a distance to the nearest 5 cm.  A finer number would never stop changing. */
function centimeters(m: number): string {
  return `${Math.max(5, Math.round(Math.abs(m) * 20) * 5)} cm`;
}

/**
 * Returns how to fix the worst of the errors in tilt, turn and distance.  Returns null if they are
 * all small enough.  Set `tooClose` when the board is too close to be in focus.  Then this never
 * says to move it closer.
 */
function worstOff(off: PoseOff, tooClose = false): string | null {
  const {right, bottom, turn, away} = off;
  const edge =
    Math.abs(right) > Math.abs(bottom)
      ? right > 0
        ? 'right side'
        : 'left side'
      : bottom > 0
        ? 'bottom'
        : 'top';
  // Divide each error by its limit, so that they can be compared.
  const all: [number, string][] = [
    [
      Math.hypot(right, bottom) / TILT_DEGREES,
      `Tilt the ${edge} away from the camera.`,
    ],
    [
      Math.abs(turn) / TURN_DEGREES,
      `Turn it ${turn > 0 ? 'counterclockwise' : 'clockwise'}.`,
    ],
    [
      tooClose && away > 0 ? 0 : Math.abs(away) / AWAY_M,
      `Move it ${away > 0 ? 'closer' : 'back'} ${centimeters(away)}.`,
    ],
  ];
  const [much, say] = all.reduce((a, b) => (b[0] > a[0] ? b : a));
  return much <= 1 ? null : say;
}

/**
 * The tilt error that puts the bubble at the level's rim, in degrees.  With more, it stays there.
 */
const LEVEL_RIM_DEGREES = 45;

/** The distance error at the ends of the distance bar, in meters. */
const BAR_M = 0.4;

/**
 * What to draw for the bubble level.  It shows how far off the board's tilt, turn and distance are
 * from its target's.
 */
export interface TiltLevel {
  /** Where the bubble is, right and down.  The rim is at 1.  Null if no board is seen. */
  x: number | null;
  y: number | null;
  /** How far out the bubble can be when the tilt is close enough, with the rim at 1. */
  ring: number;
  /** Whether the tilt is close enough. */
  level: boolean;
  /** Which corner of the picture to draw the level in.  It's the one farthest from the target. */
  onRight: boolean;
  atBottom: boolean;
  /**
   * Where the turn marker is around the rim, in degrees clockwise from the notch at the top.  Null
   * if the turn isn't known.
   */
  turn: number | null;
  /** Half the width of the notch, in degrees. */
  notch: number;
  /** Whether the turn is close enough. */
  turned: boolean;
  /**
   * Where the distance marker is on the bar, from -1 for the nearest to 1 for the farthest.  Null
   * if the distance isn't known.
   */
  away: number | null;
  /** Half the height of the gap on the bar that the distance marker should be in. */
  gap: number;
  /** Whether the distance is close enough. */
  distant: boolean;
  /**
   * From the near end of the bar up to here, the board is too close to be in focus.  Null if that's
   * off the bar, or if the lens isn't known.
   */
  blurredTo: number | null;
  /** What to do next, in words. */
  text: string;
}

/**
 * Works out the bubble level to draw on a `width` by `height` picture, which may be `mirrored`.
 * Returns null without a target.
 *
 * The bubble floats to the side of the board that has to move away from the camera, as seen on the
 * screen.  A marker goes around the rim as the board turns.  Another goes up a bar as the board
 * moves away.
 */
export function tiltLevel(
  status: SessionStatus,
  width: number,
  height: number,
  mirrored: boolean,
): TiltLevel | null {
  if (status.targetOutline === null) return null;
  const [across, down] = centre(
    onScreen(status.targetOutline, width, mirrored),
  );
  const at = {
    ring: TILT_DEGREES / LEVEL_RIM_DEGREES,
    notch: TURN_DEGREES,
    gap: AWAY_M / BAR_M,
    onRight: across < width / 2,
    atBottom: down < height / 2,
  };
  const off = poseOff(status, mirrored);
  if (off === null) {
    return {
      ...at,
      x: null,
      y: null,
      level: false,
      turn: null,
      turned: false,
      away: null,
      distant: false,
      blurredTo: null,
      text: 'No board to line up.',
    };
  }
  // The bubble moves in proportion to the tilt error, and stops at the rim.
  const tilt = Math.hypot(off.right, off.bottom);
  const scale = 1 / Math.max(tilt, LEVEL_RIM_DEGREES);
  const onBar = (m: number) => Math.max(-1, Math.min(1, m / BAR_M));
  return {
    ...at,
    x: off.right * scale,
    y: off.bottom * scale,
    level: tilt <= TILT_DEGREES,
    turn: status.turn === null ? null : off.turn,
    turned: Math.abs(off.turn) <= TURN_DEGREES,
    away: status.awayM === null ? null : onBar(off.away),
    distant: Math.abs(off.away) <= AWAY_M,
    blurredTo:
      status.sharpFromM === null || status.sharpFromM <= -BAR_M
        ? null
        : onBar(status.sharpFromM),
    text: worstOff(off) ?? 'Lined up.',
  };
}

/**
 * Returns the next thing to do to move the board to its target, in words.  Returns null if it's
 * there already.
 *
 * `board` and `target` are outlines in the image, in order around the board from its origin.  The
 * image is `width` pixels wide, and the screen may be `mirrored`.
 *
 * `off` is how far apart their poses are, or null if they aren't known.  When it's given, the tilt,
 * turn and distance come from it instead of the outlines.  The outlines hardly show the tilt, and a
 * wrong tilt can hide that the board is too near.
 */
export function directions(
  board: number[],
  target: number[],
  width: number,
  mirrored = false,
  off: PoseOff | null = null,
): string | null {
  // This checks for turning the board on its side, then for moving it, and then for tilting it.  It
  // returns the first one needed.
  //
  // First, compare the directions of the long sides.  The sine ignores half a turn, which looks the
  // same.
  const turn = Math.abs(Math.sin(along(target) - along(board)));
  if (turn > Math.SQRT1_2) {
    return Math.abs(Math.sin(along(target))) > Math.SQRT1_2
      ? 'Turn the board on its side.'
      : 'Turn the board back, long side across.';
  }
  // Next, find which way to move, as seen on the screen.
  board = onScreen(board, width, mirrored);
  target = onScreen(target, width, mirrored);
  const parts: string[] = [];
  const [bx, by] = centre(board);
  const [tx, ty] = centre(target);
  const far = 0.06 * width;
  const vertical = Math.abs(ty - by) > far ? (ty < by ? 'up' : 'down') : '';
  const across = Math.abs(tx - bx) > far ? (tx < bx ? 'left' : 'right') : '';
  if (vertical || across) {
    parts.push([vertical, across].filter((w) => w).join(' and '));
  }
  // Compare the outlines' sizes to find whether the board is too near or too far.
  const scale = Math.sqrt(area(target) / Math.max(area(board), 1));
  if (off !== null) {
    // worstOff() below covers the distance, once the board is in place.
  } else if (scale > 1.15) {
    parts.push('closer');
  } else if (scale < 0.87) {
    parts.push('farther away');
  }
  // Last, find which edge to tilt.  An edge farther from the camera looks shorter than the opposite
  // edge.  So compare the ratios of opposite edges between the target and the board.
  const tilts: string[] = [];
  const topOverBottom = (xy: number[]) => side(xy, 0, 1) / side(xy, 3, 2);
  const leftOverRight = (xy: number[]) => side(xy, 0, 3) / side(xy, 1, 2);
  const tb = topOverBottom(target) / topOverBottom(board);
  const lr = leftOverRight(target) / leftOverRight(board);
  if (tb < 0.92) tilts.push('the top away from the camera');
  else if (tb > 1 / 0.92) tilts.push('the bottom away from the camera');
  if (lr < 0.92) tilts.push('the left side away from the camera');
  else if (lr > 1 / 0.92) tilts.push('the right side away from the camera');
  // Say one thing at a time, because this is read from across the room.
  if (parts.length > 0) {
    return `Move ${parts.join(', ')}.`;
  }
  if (off !== null) return worstOff(off);
  return tilts.length > 0 ? `Tilt ${tilts[0]}.` : null;
}

/** Returns what to do about the light on the board.  Returns null if the light is good enough. */
export function lightAdvice(status: SessionStatus): string | null {
  if (!status.badLight) {
    return null;
  }
  return 'Part of the board is too dark. Turn it toward the light.';
}

/**
 * What to say once the calibration is good.  Collecting goes on for anyone who wants a better one.
 * `then` is how to finish instead.
 */
export function doneWhy(then: string): string {
  return `Done. ${then}, or keep going.`;
}

/**
 * Returns what to tell the person holding the board about the last frame.  `say` is the
 * instruction, and `why` is the line under it.
 *
 * The image is `width` by `height` pixels, and the screen may be `mirrored`.  `then` is what to do
 * once the calibration is good.  `level` is whether the bubble level is showing.
 */
export function guidance(
  status: SessionStatus,
  width: number,
  mirrored = false,
  height = Infinity,
  then = 'Press Next',
  level = false,
): {say: string; why: string} {
  const target = status.targetOutline;
  const board = status.boardOutline;
  // Whether the target goes past the edge of the image.  That's the only way a flat board reaches
  // the image's corners.
  const hangs =
    target !== null &&
    target.some((v, i) => v < 0 || v > (i % 2 === 0 ? width : height));
  const done = finished(status);
  const off = poseOff(status, mirrored);
  const toTarget =
    target && board ? directions(board, target, width, mirrored, off) : null;
  switch (status.verdict) {
    case 'NO_IMAGE':
      return {say: 'No images from this camera.', why: ''};
    case 'TOO_FEW_CORNERS':
      return done && status.corners === 0
        ? {
            say: `Done. ${status.captures} captures.`,
            why: `${then}, or keep going to do better.`,
          }
        : status.corners === 0
          ? {
              say: 'Show the camera the board.',
              why: target ? 'Hold it up in the yellow outline.' : '',
            }
          : {
              say: `Show more of the board.`,
              why: `Found ${status.corners} corners; need ${status.minCorners}.`,
            };
    case 'NO_POSE':
      return {
        say: "Can't tell where the board is.",
        why: 'Hold it flatter to the camera.',
      };
    case 'MOVE_TO_NEW_POSE':
    case 'HOLD_STILL': {
      const first =
        status.captures === 0
          ? "A tilted board measures the focal length; a flat one can't."
          : '';
      if (target && board) {
        if (status.onTarget >= ON_TARGET || !toTarget) {
          return status.verdict === 'HOLD_STILL'
            ? {say: 'Hold still.', why: 'The board is in the outline.'}
            : status.onTarget < ON_TARGET
              ? {
                  say: 'Almost. Line up the edges.',
                  why: 'Or hold still for 2 seconds.',
                }
              : {
                  say: 'Move to the next outline.',
                  why: 'This pose is captured already.',
                };
        }
        return {
          say: toTarget,
          why:
            first ||
            (done
              ? doneWhy(then)
              : hangs
                ? "Let part of the board go out of the picture. That's how it reaches the corners."
                : status.captures >= status.targetCaptures
                  ? 'You have enough. These fill in the weakest spots.'
                  : level
                    ? 'Get every orange mark on the level to its yellow one.'
                    : 'Match the tilt too. It tells the most.'),
        };
      }
      return status.verdict === 'HOLD_STILL'
        ? {say: 'Hold still.', why: ''}
        : {say: 'Move the board somewhere new.', why: ''};
    }
    case 'BAD_LIGHT':
      return {
        say: 'Too dark here.',
        why: 'Fix the light and hold the same spot, or skip this outline.',
      };
    case 'CAPTURED':
      return {say: 'Captured.', why: 'Follow the yellow outline.'};
    case 'TOO_CLOSE': {
      // A board that is in the outline but tilted wrong can have its near edge too close.  Fix the
      // tilt then, because moving the board back would take it out of the outline.
      const fix =
        off !== null && status.onTarget >= 0.5 ? worstOff(off, true) : null;
      return {
        say: `Too close. ${fix ?? 'Move the board back.'}`,
        why:
          status.inFocusNearM !== null
            ? `Sharp from ${status.inFocusNearM.toFixed(2)} m. The board is at ${status.nearestM?.toFixed(2) ?? '?'} m.`
            : '',
      };
    }
    case 'TOO_FAR':
      return {
        say: 'Too far. Bring the board closer.',
        why:
          status.inFocusFarM !== null
            ? `Sharp to ${status.inFocusFarM.toFixed(2)} m. The board is at ${status.farthestM?.toFixed(2) ?? '?'} m.`
            : '',
      };
    case 'TARGET_REACHED':
      return {
        say: `Done. ${status.captures} captures.`,
        why: "That's the most a session takes.",
      };
    case 'NOT_COLLECTING':
      return {
        say:
          status.state === 'SOLVING'
            ? 'Solving…'
            : status.state === 'VALIDATING'
              ? 'Move the board all around.'
              : '',
        why: status.state === 'VALIDATING' ? 'Near, far and tilted.' : '',
      };
  }
}

/**
 * The marks on the uncertainty meter, in pixels.  GOOD_PX is good enough, and OVERKILL_PX is better
 * than anyone needs.
 */
export const GOOD_PX = 0.5;
export const OVERKILL_PX = 0.2;

/**
 * Estimates how many more captures it takes to finish.  Returns null while it's too early to say.
 */
export function capturesToGo(status: SessionStatus): number | null {
  if (status.captures < 20 || status.worstUncertaintyPx === null) {
    return null;
  }
  // The error goes as 1 / sqrt(captures).  So dividing the error by k takes k² times as many
  // captures.
  const times = Math.pow(status.worstUncertaintyPx / status.goodPx, 2) - 1;
  const left = Math.max(
    0,
    status.targetCaptures - status.captures,
    Math.ceil(status.captures * times),
  );
  // The first few captures can leave the uncertainty so high that this is meaningless.
  return left > 200 ? null : left;
}

/** Whether there are enough captures, and even the worst part of the image is good enough. */
export function finished(status: SessionStatus): boolean {
  return (
    status.captures >= status.targetCaptures &&
    status.worstUncertaintyPx !== null &&
    status.worstUncertaintyPx <= status.goodPx
  );
}

/**
 * Returns where an uncertainty goes on the meter.  It's 0 at 10 px or more and 1 at 0.07 px or
 * less, on a log scale.
 */
export function meterPosition(px: number): number {
  const top = Math.log10(10);
  const bottom = Math.log10(0.07);
  const v = Math.log10(Math.min(10, Math.max(0.07, px)));
  return (top - v) / (top - bottom);
}

/** Formats an uncertainty, with fewer decimals the larger it is. */
export function pixelsText(px: number | null): string {
  if (px === null) {
    return '–';
  }
  return px >= 10
    ? `${Math.round(px)} px`
    : px >= 1
      ? `${px.toFixed(1)} px`
      : `${px.toFixed(2)} px`;
}

/**
 * Looks up the uncertainty at a place in the image, in pixels.  `across` and `down` go from 0 to 1.
 * `map` has `gridX` by `gridY` cells, row by row.  Returns null outside the image, or without a map
 * of that size.
 */
export function uncertaintyAt(
  map: number[],
  gridX: number,
  gridY: number,
  across: number,
  down: number,
): number | null {
  if (
    !(gridX > 0 && gridY > 0 && map.length === gridX * gridY) ||
    !(across >= 0 && across < 1 && down >= 0 && down < 1)
  ) {
    return null;
  }
  return map[Math.floor(down * gridY) * gridX + Math.floor(across * gridX)]!;
}

/**
 * One square of a bent board, at column x and row y.  mm is how far it is behind the board's
 * average depth, in millimeters.
 */
export interface BoardCell {
  x: number;
  y: number;
  mm: number;
}

/**
 * Computes how a `squaresX` by `squaresY` board bends, square by square, as seen from the front.
 * `terms` is Solve.boardBendTermsMm.  Returns an empty list if there aren't 3 of them.
 */
export function boardShape(
  terms: number[],
  squaresX: number,
  squaresY: number,
): BoardCell[] {
  if (terms.length !== 3) {
    return [];
  }
  // The depth is terms[0] u² + terms[1] u v + terms[2] v², where u and v go from -1/2 to 1/2 across
  // and down the board.
  const cells: BoardCell[] = [];
  for (let y = 0; y < squaresY; ++y) {
    for (let x = 0; x < squaresX; ++x) {
      const u = (x + 0.5) / squaresX - 0.5;
      const v = (y + 0.5) / squaresY - 0.5;
      cells.push({
        x,
        y,
        mm: terms[0]! * u * u + terms[1]! * u * v + terms[2]! * v * v,
      });
    }
  }
  const mean = cells.reduce((sum, c) => sum + c.mm, 0) / cells.length;
  return cells.map((c) => ({...c, mm: c.mm - mean}));
}

/** Describes a board's bend in words, by comparing its corners to its middle. */
export function boardShapeWords(cells: BoardCell[]): string {
  if (cells.length === 0) {
    return '';
  }
  const maxX = Math.max(...cells.map((c) => c.x));
  const maxY = Math.max(...cells.map((c) => c.y));
  const corners = cells.filter(
    (c) => (c.x === 0 || c.x === maxX) && (c.y === 0 || c.y === maxY),
  );
  const near = (c: BoardCell) => Math.hypot(c.x - maxX / 2, c.y - maxY / 2);
  const middle = cells.reduce((a, b) => (near(b) < near(a) ? b : a));
  const behind =
    corners.reduce((sum, c) => sum + c.mm, 0) / corners.length - middle.mm;
  return Math.abs(behind) < 0.05
    ? 'The corners and the middle are level.'
    : behind > 0
      ? 'The corners are farther back than the middle.'
      : 'The middle is farther back than the corners.';
}

/** Formats how much capturing this frame would cut the uncertainty, as a percentage. */
export function gainText(gain: number | null): string {
  if (gain === null) {
    return '–';
  }
  const percent = gain * 100;
  return `−${percent >= 10 ? percent.toFixed(0) : percent.toFixed(1)}%`;
}

/** The ArUco dictionaries calibration_server knows, and how many markers are in each. */
export const DICTIONARIES: ReadonlyArray<[string, number]> = [
  ['DICT_4X4_50', 50],
  ['DICT_4X4_100', 100],
  ['DICT_4X4_250', 250],
  ['DICT_4X4_1000', 1000],
  ['DICT_5X5_50', 50],
  ['DICT_5X5_100', 100],
  ['DICT_5X5_250', 250],
  ['DICT_5X5_1000', 1000],
  ['DICT_6X6_50', 50],
  ['DICT_6X6_100', 100],
  ['DICT_6X6_250', 250],
  ['DICT_6X6_1000', 1000],
  ['DICT_7X7_50', 50],
  ['DICT_7X7_100', 100],
  ['DICT_7X7_250', 250],
  ['DICT_7X7_1000', 1000],
  ['DICT_ARUCO_ORIGINAL', 1024],
];

/** Returns why calibration_server would refuse `board`, or null if it wouldn't. */
export function boardProblem(board: Board): string | null {
  if (
    !Number.isInteger(board.squaresX) ||
    !Number.isInteger(board.squaresY) ||
    board.squaresX < 3 ||
    board.squaresY < 3
  ) {
    return 'A board needs at least 3×3 squares.';
  }
  if (!(board.squareLength > 0)) {
    return 'A square must be bigger than 0.';
  }
  if (!(board.markerLength > 0) || board.markerLength >= board.squareLength) {
    return 'A marker must be smaller than its square.';
  }
  const size = DICTIONARIES.find(([name]) => name === board.dictionary)?.[1];
  if (size === undefined) {
    return `No ArUco dictionary is named ${board.dictionary}.`;
  }
  const markers = Math.floor((board.squaresX * board.squaresY) / 2);
  if (markers > size) {
    return `A ${board.squaresX}×${board.squaresY} board needs ${markers} markers, more than ${board.dictionary}'s ${size}.`;
  }
  return null;
}

export function sameBoard(a: Board | null, b: Board | null): boolean {
  return (
    a !== null &&
    b !== null &&
    a.squaresX === b.squaresX &&
    a.squaresY === b.squaresY &&
    Math.abs(a.squareLength - b.squareLength) < 1e-9 &&
    Math.abs(a.markerLength - b.markerLength) < 1e-9 &&
    a.dictionary === b.dictionary
  );
}

/**
 * Counts how many captures have a corner in each cell of a `columns` by `rows` grid over the image,
 * row by row.  A capture counts once in a cell, however many of its corners are there.
 */
export function coverage(
  captures: Capture[],
  width: number,
  height: number,
  columns: number,
  rows: number,
): number[] {
  const counts = new Array<number>(columns * rows).fill(0);
  if (!(width > 0) || !(height > 0)) {
    return counts;
  }
  for (const capture of captures) {
    const cells = new Set<number>();
    for (const corner of capture.corners) {
      const column = Math.floor((corner.x / width) * columns);
      const row = Math.floor((corner.y / height) * rows);
      if (column >= 0 && column < columns && row >= 0 && row < rows) {
        cells.add(row * columns + column);
      }
    }
    for (const cell of cells) {
      counts[cell]! += 1;
    }
  }
  return counts;
}

/**
 * Returns how far away a capture's board is, in meters, and how far it's tilted from facing the
 * camera, in degrees.
 */
export function pose(capture: Capture): {distance: number; tiltDeg: number} {
  const [rx = 0, ry = 0, rz = 0] = capture.rvec;
  const [tx = 0, ty = 0, tz = 0] = capture.tvec;
  const angle = Math.hypot(rx, ry, rz);
  // The cosine of the tilt is how much the board's normal (its z axis) points along the camera's.
  // That's the bottom right element of the rotation matrix.  For a rotation by θ around the unit
  // vector k, Rodrigues' formula gives it as:
  //   cos θ + (1 - cos θ) k_z²
  let nz = 1;
  if (angle > 0) {
    const c = Math.cos(angle);
    nz = c + (1 - c) * (rz / angle) * (rz / angle);
  }
  return {
    distance: Math.hypot(tx, ty, tz),
    tiltDeg: (Math.acos(Math.min(1, Math.abs(nz))) * 180) / Math.PI,
  };
}

/** A command for calibration_server, as JSON for robot_server's /api/send. */
export interface Command {
  action: string;
  session_id?: string;
  camera?: number;
  board?: Json;
  board_name?: string;
  target_captures?: number;
  drop?: number[];
  force?: boolean;
  page_state?: string;
  camera_id?: string;
  lens?: Json;
  focus?: boolean;
  hold?: boolean;
  print_a_mm?: number;
  print_b_mm?: number;
  focus_record?: Json;
  tune?: boolean;
  tuning?: Json;
  raw?: boolean;
}

export function newSessionId(): string {
  return `${Date.now().toString(36)}-${Math.floor(Math.random() * 1e6).toString(36)}`;
}

export const CAMERA_ID_PATTERN = /^[0-9]{2}-[0-9]{2}$/;
