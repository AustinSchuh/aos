// A calibration session, as the Intrinsics tab shows and drives it: calibration_server's
// /calibration Status and Session messages as /api/latest gives them, the commands the page
// sends, and what's drawn from them.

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

export type ValidationCheck = 'STRAIGHTNESS' | 'RIGIDITY' | 'TWO_TAG';

/** One measure of one check, over the frames looked at. */
export interface CheckResult {
  check: ValidationCheck;
  measure: string;
  frames: number;
  median: number;
  worst: number;
  columns: number;
  rows: number;
  /** Each cell's mean, row-major; negative where nothing was measured. */
  means: number[];
}

/** A calibration's checks. */
export interface LensValidation {
  name: string;
  results: CheckResult[];
  tagIds: number[];
  tagDistanceM: number;
}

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
  | 'TOO_FAR';

/** Storing the solve in the camera's flash (FLASH). */
export type FlashState = 'NONE' | 'FLASHING' | 'FLASHED' | 'FAILED';

/** calibration_server's live summary, at 5 Hz. */
export interface SessionStatus {
  sessionId: string;
  state: SessionState;
  camera: number;
  verdict: FrameVerdict;
  corners: number;
  minCorners: number;
  /** How far off a ray through the image may be if solved now, mean, in pixels; null before an image. */
  uncertaintyPx: number | null;
  /** How much capturing this frame would shrink that, 0 to 1; null without the board's pose. */
  viewGain: number | null;
  /** The least a capture must shrink it by. */
  minGain: number;
  /** How far the corners moved since the frame before, in pixels, and whether that's still. */
  motionPx: number | null;
  still: boolean;
  /** Where to put the board next, and where it is: corners x, y, around; null if none. */
  targetOutline: number[] | null;
  boardOutline: number[] | null;
  /** How much of the target the board covers, 0 to 1. */
  onTarget: number;
  /** The lens's hyperfocal distance, and the range in focus, meters; null without the lens. */
  hyperfocalM: number | null;
  inFocusNearM: number | null;
  /** Null if infinite. */
  inFocusFarM: number | null;
  /** How far the board's nearest and farthest corners are, meters; null without its pose. */
  nearestM: number | null;
  farthestM: number | null;
  /** Focusing: the focus targets in the last frame. */
  targets: FocusTarget[];
  captures: number;
  /**
   * The least captures to take: after them, collecting goes on, with targets where the lens is
   * least known, until the worst tenth of the image is within goodPx, or maxCaptures.
   */
  targetCaptures: number;
  /** Like uncertaintyPx, but the mean of the image's worst tenth; null before an image. */
  worstUncertaintyPx: number | null;
  goodPx: number;
  maxCaptures: number;
  /** Storing the solve in the camera's flash: how it's going, and why it failed. */
  flashState: FlashState;
  flashError: string;
  /**
   * What the camera has in its flash: whether it has any (a KAYETON camera), the id and
   * calibration time stored ('' and null if none), or why it couldn't be read.
   */
  cameraHasFlash: boolean;
  storedCameraId: string;
  storedCalibrationDate: Date | null;
  storedError: string;
  error: string;
  /** Changes when there's a new Session to fetch. */
  sessionSequence: number;
  /** Tuning: what's measured and tried; null otherwise. */
  tuning: TuningStatus | null;
}

/** A ChArUco board; lengths in meters. */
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
  /** The board's pose, board to camera: angle-axis, then meters. */
  rvec: number[];
  tvec: number[];
  /** The mean uncertainty once it was captured, in pixels. */
  uncertaintyPx: number;
}

/** A camera's lens and sensor, as entered: see calibration_status.fbs's LensSpec. */
export interface LensSpec {
  fNumber: number;
  focalLengthMm: number;
  sensor: string;
  pixelPitchUm: number;
  blurPx: number;
  /** Where the lens is focused, meters; 0 for infinity. */
  focusM: number;
}

export interface Solve {
  calibration: Calibration | null;
  /** The CameraCalibration as calibration_server gave it, to save as it is. */
  raw: unknown;
  reprojectionError: number;
  captureErrors: number[];
  /** Each capture's corners' errors, in pixels; empty if left out. */
  residuals: {dx: number; dy: number}[][];
  valid: boolean;
  validationError: string;
  savedPath: string;
  downloadPath: string;
  /** How many of the captures it was solved from. */
  captures: number;
  error: string;
}

/** The whole session, as calibration_server sends it after each change. */
export interface Session {
  sessionId: string;
  /** Where the page is in the workflow, as kept with the session: see page_state.ts. */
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
  validation: LensValidation[];
  checks: ValidationCheck[];
  /** Where robot_server serves the last export of the captures' images. */
  imagesDownloadPath: string;
  imagesExported: number;
  /** How far off a ray through each cell of a gridX × gridY grid may be, row-major, in pixels. */
  uncertaintyMap: number[];
  gridX: number;
  gridY: number;
  /** The camera's lens, as entered, and the focal length in pixels as estimated. */
  lens: LensSpec | null;
  estimatedFocalPx: number | null;
  /** The angle the image spans as estimated, distortion and all: across, and corner to corner. */
  estimatedFovHDeg: number | null;
  estimatedFovDDeg: number | null;
  /** How the focus targets printed, as measured, and the camera's last focus record. */
  printAcross: number;
  printDown: number;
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

/** A quadrilateral as x, y of its 4 corners, or null. */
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
    hyperfocalM: optionalNum(m['hyperfocal_m']),
    inFocusNearM: optionalNum(m['in_focus_near_m']),
    inFocusFarM: optionalNum(m['in_focus_far_m']),
    nearestM: optionalNum(m['nearest_m']),
    farthestM: optionalNum(m['farthest_m']),
    targets: parseTargets(m['targets']),
    captures: num(m['captures']),
    targetCaptures: num(m['target_captures'], 70),
    worstUncertaintyPx: optionalNum(m['worst_uncertainty_px']),
    goodPx: num(m['good_px'], GOOD_PX),
    maxCaptures: num(m['max_captures'], 500),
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

/** A board as calibration.fbs's BoardSpec, as JSON. */
export function boardJson(board: Board): Json {
  return {
    squares_x: board.squaresX,
    squares_y: board.squaresY,
    square_length: board.squareLength,
    marker_length: board.markerLength,
    dictionary: board.dictionary,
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

/** A lens as calibration_status.fbs's LensSpec, as JSON. */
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
    targetCaptures: num(m['target_captures'], 70),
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
    validation: list(m['validation']).map((entry) => {
      const v = object(entry);
      return {
        name: str(v?.['name']),
        results: list(v?.['results']).map((result) => {
          const r = object(result);
          return {
            check: str(r?.['check']) as ValidationCheck,
            measure: str(r?.['measure']),
            frames: num(r?.['frames']),
            median: num(r?.['median']),
            worst: num(r?.['worst']),
            columns: num(r?.['columns']),
            rows: num(r?.['rows']),
            means: list(r?.['means']).map((mean) => num(mean, -1)),
          };
        }),
        tagIds: list(v?.['tag_ids']).map((id) => num(id)),
        tagDistanceM: num(v?.['tag_distance_m']),
      };
    }),
    checks: list(m['checks']).map((check) => str(check) as ValidationCheck),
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
 * The measures validation made, each with every calibration's result for it side by side, in
 * the order they came.
 */
export function validationRows(
  validation: LensValidation[],
): {measure: string; check: ValidationCheck; byLens: (CheckResult | null)[]}[] {
  const rows: {
    measure: string;
    check: ValidationCheck;
    byLens: (CheckResult | null)[];
  }[] = [];
  validation.forEach((lens, index) => {
    for (const result of lens.results) {
      let row = rows.find((r) => r.measure === result.measure);
      if (!row) {
        row = {
          measure: result.measure,
          check: result.check,
          byLens: validation.map(() => null),
        };
        rows.push(row);
      }
      row.byLens[index] = result;
    }
  });
  return rows;
}

/** How much of the target the board must cover to be on it, as calibration_server has it. */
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

/**
 * How to get the board, at `board`, to `target`, in words: which way on the screen, nearer or
 * farther, and which edge to tilt.  Outlines go around from the board's origin: its top edge is
 * the first side, its left the last.  Null if it's there already.
 */
export function directions(
  board: number[],
  target: number[],
  width: number,
): string | null {
  const parts: string[] = [];
  const [bx, by] = centre(board);
  const [tx, ty] = centre(target);
  const far = 0.06 * width;
  const vertical = Math.abs(ty - by) > far ? (ty < by ? 'up' : 'down') : '';
  const across = Math.abs(tx - bx) > far ? (tx < bx ? 'left' : 'right') : '';
  if (vertical || across) {
    parts.push(
      `${[vertical, across].filter((w) => w).join(' and ')} on the screen`,
    );
  }
  const scale = Math.sqrt(area(target) / Math.max(area(board), 1));
  if (scale > 1.15) {
    parts.push('closer');
  } else if (scale < 0.87) {
    parts.push('farther away');
  }
  // An edge farther from the camera looks shorter than the one across from it.
  const tilts: string[] = [];
  const topOverBottom = (xy: number[]) => side(xy, 0, 1) / side(xy, 3, 2);
  const leftOverRight = (xy: number[]) => side(xy, 0, 3) / side(xy, 1, 2);
  const tb = topOverBottom(target) / topOverBottom(board);
  const lr = leftOverRight(target) / leftOverRight(board);
  if (tb < 0.92) tilts.push('the top away from the camera');
  else if (tb > 1 / 0.92) tilts.push('the bottom away from the camera');
  if (lr < 0.92) tilts.push('the left side away');
  else if (lr > 1 / 0.92) tilts.push('the right side away');
  if (parts.length === 0 && tilts.length === 0) {
    return null;
  }
  let words = parts.length > 0 ? `Move the board ${parts.join(', ')}` : '';
  if (tilts.length > 0) {
    words += `${words ? ', and tilt ' : 'Tilt '}${tilts.join(' and ')}`;
  }
  return words + '.';
}

/** What to tell the person holding the board, from the last frame: a line, and why. */
export function guidance(
  status: SessionStatus,
  width: number,
): {say: string; why: string} {
  const target = status.targetOutline;
  const board = status.boardOutline;
  switch (status.verdict) {
    case 'NO_IMAGE':
      return {say: 'No images from this camera.', why: ''};
    case 'TOO_FEW_CORNERS':
      return status.corners === 0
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
        say: "Found the corners, but can't tell where the board is.",
        why: 'Hold it flatter to the camera.',
      };
    case 'MOVE_TO_NEW_POSE':
    case 'HOLD_STILL': {
      const first =
        status.captures === 0
          ? "A tilted board measures the focal length; a flat one can't."
          : '';
      if (target && board) {
        if (status.onTarget >= ON_TARGET || !directions(board, target, width)) {
          return status.verdict === 'HOLD_STILL'
            ? {say: 'Hold still.', why: 'The board is in the outline.'}
            : {
                say: 'Move to the next outline.',
                why: 'This pose is captured already.',
              };
        }
        return {
          say: directions(board, target, width)!,
          why:
            first ||
            (status.captures >= status.targetCaptures
              ? 'Into the yellow outline: past the captures asked for, it asks where the lens is least known.'
              : 'Into the yellow outline. Any still pose that helps is captured too.'),
        };
      }
      return status.verdict === 'HOLD_STILL'
        ? {say: 'Hold still.', why: ''}
        : {say: 'Move the board somewhere new.', why: ''};
    }
    case 'CAPTURED':
      return {say: 'Captured.', why: 'On to the next outline.'};
    case 'TOO_CLOSE':
      return {
        say: 'Too close to be in focus: move the board back.',
        why:
          status.inFocusNearM !== null
            ? `It's sharp from ${status.inFocusNearM.toFixed(2)} m; the board's nearest corner is ${status.nearestM?.toFixed(2) ?? '?'} m.`
            : '',
      };
    case 'TOO_FAR':
      return {
        say: 'Too far to be in focus: bring the board nearer.',
        why:
          status.inFocusFarM !== null
            ? `It's sharp to ${status.inFocusFarM.toFixed(2)} m; the board's farthest corner is ${status.farthestM?.toFixed(2) ?? '?'} m.`
            : '',
      };
    case 'TARGET_REACHED':
      return {
        say:
          status.captures >= status.maxCaptures
            ? `${status.captures} captures: the most a session takes.`
            : `${status.captures} captures, and even the worst of the image is good.`,
        why:
          status.captures >= status.maxCaptures
            ? 'Solve, drop the worst captures, or capture more by hand.'
            : 'Solve, or capture more by hand.',
      };
    case 'NOT_COLLECTING':
      return {
        say:
          status.state === 'SOLVING'
            ? 'Solving…'
            : status.state === 'VALIDATING'
              ? 'Validating: move the board all around the image, near and far, and tilted.'
              : '',
        why: '',
      };
  }
}

/** The uncertainty marks the meter shows: good enough, and overkill. */
export const GOOD_PX = 0.2;
export const OVERKILL_PX = 0.1;

/** Where `px` sits on the meter, 0 (10 px, or more) to 1 (0.07 px, or less), on a log scale. */
export function meterPosition(px: number): number {
  const top = Math.log10(10);
  const bottom = Math.log10(0.07);
  const v = Math.log10(Math.min(10, Math.max(0.07, px)));
  return (top - v) / (top - bottom);
}

/** The uncertainty, for people: to two places under a pixel, one above, none past 10. */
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

/** How much capturing this frame would cut the uncertainty, as a percentage. */
export function gainText(gain: number | null): string {
  if (gain === null) {
    return '–';
  }
  const percent = gain * 100;
  return `−${percent >= 10 ? percent.toFixed(0) : percent.toFixed(1)}%`;
}

/** The ArUco dictionaries calibration_server knows, and their sizes. */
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

/** Why `board` won't do, as calibration_server would refuse it, or null if it will. */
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
 * How many captures put a corner in each of `columns` × `rows` cells over the image, row-major:
 * a capture counts once a cell, however many of its corners are there.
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

/** A capture's board: how far away, and how tilted from facing the camera. */
export function pose(capture: Capture): {distance: number; tiltDeg: number} {
  const [rx = 0, ry = 0, rz = 0] = capture.rvec;
  const [tx = 0, ty = 0, tz = 0] = capture.tvec;
  const angle = Math.hypot(rx, ry, rz);
  // How much the board's normal (its z axis) points along the camera's: the rotation's bottom
  // right element, cos θ + (1 - cos θ) k_z² by Rodrigues' formula.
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
  checks?: ValidationCheck[];
  validate_solved?: boolean;
  lens?: Json;
  focus?: boolean;
  print_a_mm?: number;
  print_b_mm?: number;
  focus_record?: Json;
  tune?: boolean;
  tuning?: Json;
  raw?: boolean;
}

/** A new session's id. */
export function newSessionId(): string {
  return `${Date.now().toString(36)}-${Math.floor(Math.random() * 1e6).toString(36)}`;
}

export const CAMERA_ID_PATTERN = /^[0-9]{2}-[0-9]{2}$/;
