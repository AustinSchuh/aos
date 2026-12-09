import {Component, DoCheck, Input} from '@angular/core';

import {
  Board,
  boardJson,
  boardProblem,
  CAMERA_ID_PATTERN,
  Capture,
  DICTIONARIES,
  gainText,
  GOOD_PX,
  guidance,
  meterPosition,
  ON_TARGET,
  OVERKILL_PX,
  pixelsText,
  pose,
  sameBoard,
  SavedBoard,
  Session,
  ValidationCheck,
  validationRows,
} from '../lib/calibration.js';
import {sharedMax} from '../lib/distortion.js';
import {strings} from '../lib/page_state.js';
import {CalibrationSession} from './calibration';
import {CameraStreams} from './streams';

/** The Intrinsics tab's steps, beside the live view. */
type CalibrateStep =
  | 'capture'
  | 'coverage'
  | 'board'
  | 'camera'
  | 'solve'
  | 'validate'
  | 'end';

/** Where the page keeps whether to mirror the live view, in this browser. */
const MIRROR_KEY = 'vision.calibrate.mirror';

/** A board as the editor holds it: lengths in millimeters, as people measure them. */
interface BoardForm {
  squaresX: number;
  squaresY: number;
  squareMm: number;
  markerMm: number;
  dictionary: string;
}

function toForm(board: Board): BoardForm {
  return {
    squaresX: board.squaresX,
    squaresY: board.squaresY,
    squareMm: Math.round(board.squareLength * 1e5) / 100,
    markerMm: Math.round(board.markerLength * 1e5) / 100,
    dictionary: board.dictionary,
  };
}

function fromForm(form: BoardForm): Board {
  return {
    squaresX: Number(form.squaresX),
    squaresY: Number(form.squaresY),
    squareLength: Number(form.squareMm) / 1000,
    markerLength: Number(form.markerMm) / 1000,
    dictionary: form.dictionary,
  };
}

/**
 * The Intrinsics tab: start a session on a camera, collect captures of a ChArUco board while
 * watching the camera's video, with camera_streamer drawing in calibration_server's corners and
 * the pose to put the board in next, watch how well the lens is known and where it isn't, look
 * the continual solve over, and save it to download and commit.
 */
@Component({
  selector: 'calibrate-panel',
  templateUrl: './calibrate.ng.html',
})
export class CalibratePanel implements DoCheck {
  @Input({required: true}) cameras: number[] = [];

  readonly dictionaries = DICTIONARIES.map(([name]) => name);

  readonly steps: {key: CalibrateStep; name: string; sub: string}[] = [
    {key: 'capture', name: 'Capture', sub: 'the board, all over'},
    {key: 'coverage', name: 'Coverage', sub: "where it's unsure"},
    {key: 'board', name: 'Board', sub: 'what it is'},
    {key: 'camera', name: 'Camera', sub: 'its id and lens'},
    {key: 'solve', name: 'Solve and save', sub: 'and flash to the camera'},
    {key: 'validate', name: 'Validate', sub: 'optional'},
    {key: 'end', name: 'Finish', sub: 'end the session'},
  ];
  /** The step shown beside the live view; the rest are a click away. */
  step: CalibrateStep = 'capture';
  /**
   * Show the camera as a mirror does: facing it, moving the board right then moves it right on
   * the screen.  Kept in this browser.
   */
  mirror = readMirror();

  /** The camera to start on. */
  camera: number | null = null;
  targetCaptures = 70;
  /** The board being edited, and the session's board it was taken from. */
  form: BoardForm | null = null;
  private formFrom: Board | null = null;
  boardName = '';
  cameraId = '';
  private cameraIdFrom = '';
  /** distortionScale, and the session it's for. */
  private distortionMax = 0;
  private distortionFrom: Session | null | undefined = undefined;
  /** The capture picked in the samples view, or by its error bar. */
  selected: number | null = null;
  readonly dropping = new Set<number>();
  force = false;
  /** The checks to make, and whether to check the solved calibration too. */
  readonly checks = new Set<ValidationCheck>(['STRAIGHTNESS', 'RIGIDITY']);
  validateSolved = true;
  readonly checkNames: [ValidationCheck, string, string][] = [
    [
      'STRAIGHTNESS',
      'Straightness',
      "Fit the whole board; its corners' leftover error shows distortion modelled wrong.",
    ],
    [
      'RIGIDITY',
      'Rigidity',
      'Fit each half of the board alone; how far apart the halves land is the drift between small targets.',
    ],
    [
      'TWO_TAG',
      'Two-tag rig',
      "Fit each of a rigid pair of AprilTags alone; their distance shouldn't change across the image.",
    ],
  ];

  /** The page state shown, by CalibrationSession.pageVersion. */
  private pageShown = -1;

  constructor(
    readonly calibration: CalibrationSession,
    readonly streams: CameraStreams,
  ) {}

  /** Shows the session's page state when it's another page's, or a new session's. */
  ngDoCheck(): void {
    if (this.calibration.pageVersion === this.pageShown) {
      return;
    }
    this.pageShown = this.calibration.pageVersion;
    const part = this.calibration.pageState['calibrate'];
    const p = (typeof part === 'object' && part !== null ? part : {}) as Record<
      string,
      unknown
    >;
    const known = (s: unknown): s is CalibrateStep =>
      this.steps.some((step) => step.key === s);
    this.step = known(p['step']) ? p['step'] : 'capture';
    this.dropping.clear();
    if (Array.isArray(p['dropping'])) {
      for (const i of p['dropping']) {
        if (typeof i === 'number') this.dropping.add(i);
      }
    }
    this.checks.clear();
    const checks = Array.isArray(p['checks'])
      ? strings(p['checks'])
      : ['STRAIGHTNESS', 'RIGIDITY'];
    for (const check of checks) {
      if (this.checkNames.some(([c]) => c === check)) {
        this.checks.add(check as ValidationCheck);
      }
    }
    this.validateSolved = p['validateSolved'] !== false;
    this.force = p['force'] === true;
  }

  /** Keeps where this page is with the session, for every page to show. */
  publish(): void {
    this.calibration.setPage('calibrate', {
      step: this.step,
      dropping: [...this.dropping],
      checks: [...this.checks],
      validateSolved: this.validateSolved,
      force: this.force,
    });
  }

  go(step: CalibrateStep): void {
    this.step = step;
    this.publish();
  }

  setMirror(mirror: boolean): void {
    this.mirror = mirror;
    try {
      localStorage.setItem(MIRROR_KEY, mirror ? '1' : '0');
    } catch {
      // No storage: it lasts until the page is reloaded.
    }
  }

  /** Whether `step` has what it's for. */
  isDone(step: CalibrateStep): boolean {
    const status = this.calibration.status;
    const session = this.session;
    switch (step) {
      case 'capture':
        return status?.verdict === 'TARGET_REACHED';
      case 'coverage':
        return (
          status?.worstUncertaintyPx != null &&
          status.worstUncertaintyPx <= status.goodPx
        );
      case 'board':
        return (status?.captures ?? 0) > 0;
      case 'camera':
        return this.cameraIdValid;
      case 'solve':
        return (
          !!session?.solve?.downloadPath || status?.flashState === 'FLASHED'
        );
      case 'validate':
        return (session?.validation.length ?? 0) > 0;
      case 'end':
        return false;
    }
  }

  /** Calibrating, that is: focusing and tuning sessions show on their own tabs. */
  get running(): boolean {
    return (
      this.calibration.running &&
      !this.calibration.focusing &&
      !this.calibration.tuning
    );
  }

  /** The live view's shape, the camera's image size's; null leaves the stylesheet's. */
  get liveAspect(): string | null {
    const session = this.session;
    return session && session.imageWidth > 0 && session.imageHeight > 0
      ? `${session.imageWidth} / ${session.imageHeight}`
      : null;
  }

  get session(): Session | null {
    const session = this.calibration.session;
    return session && session.sessionId === this.calibration.status?.sessionId
      ? session
      : null;
  }

  readonly onTarget = ON_TARGET;
  readonly goodPx = GOOD_PX;
  readonly overkillPx = OVERKILL_PX;
  readonly meter = meterPosition;
  readonly pixels = pixelsText;
  readonly gain = gainText;

  get guidance(): {say: string; why: string} {
    const status = this.calibration.status;
    const just = this.calibration.justCaptured;
    if (just !== null) {
      const entry = this.captureLog.find((e) => e.n === just);
      return {
        say: `Captured #${just}.`,
        why: entry
          ? `Uncertainty ${entry.before} → ${entry.after}. On to the next outline.`
          : 'On to the next outline.',
      };
    }
    return status
      ? guidance(status, this.session?.imageWidth || 1456)
      : {say: '', why: ''};
  }

  get collecting(): boolean {
    const state = this.calibration.status?.state;
    return state === 'COLLECTING' || state === 'SOLVED';
  }

  /** The last few captures, newest first, and what each did to the uncertainty. */
  get captureLog(): {n: number; before: string; after: string; cut: string}[] {
    const captures = this.captures;
    const log = [];
    for (
      let i = captures.length - 1;
      i >= Math.max(0, captures.length - 5);
      --i
    ) {
      const after = captures[i]!.uncertaintyPx;
      const before = i > 0 ? captures[i - 1]!.uncertaintyPx : null;
      log.push({
        n: i + 1,
        before: before === null ? 'the guess' : pixelsText(before),
        after: pixelsText(after),
        cut: before ? `(${gainText(1 - after / before)})` : '',
      });
    }
    return log;
  }

  get cameraChoice(): number | null {
    return this.camera ?? this.cameras[0] ?? null;
  }

  stream(camera: number): MediaStream | null {
    return this.streams.videoFor(camera).stream;
  }

  stoppedMs(camera: number): number {
    return this.streams.videoFor(camera).stoppedMs;
  }

  /** The editor follows the session's board, unless it's being edited. */
  get board(): BoardForm | null {
    const board = this.session?.board ?? null;
    if (board && (!this.formFrom || !sameBoard(board, this.formFrom))) {
      this.form = toForm(board);
      this.formFrom = board;
    }
    return this.form;
  }

  get cameraIdField(): string {
    const id = this.session?.cameraId ?? '';
    if (id !== this.cameraIdFrom) {
      this.cameraId = id;
      this.cameraIdFrom = id;
    }
    return this.cameraId;
  }

  get boardChanged(): boolean {
    return (
      this.form !== null &&
      this.formFrom !== null &&
      !sameBoard(fromForm(this.form), this.formFrom)
    );
  }

  get boardProblem(): string | null {
    return this.form ? boardProblem(fromForm(this.form)) : null;
  }

  get boardSize(): string {
    const board = this.session?.board;
    if (!board) {
      return '';
    }
    const w = board.squaresX * board.squareLength * 1000;
    const h = board.squaresY * board.squareLength * 1000;
    return `${Math.round(w)} × ${Math.round(h)} mm`;
  }

  get canChangeBoard(): boolean {
    return (this.session?.captures.length ?? 0) === 0;
  }

  get cameraIdValid(): boolean {
    return CAMERA_ID_PATTERN.test(this.cameraId);
  }

  get captures(): Capture[] {
    return this.session?.captures ?? [];
  }

  /** The solve, if it's of the captures as they are now. */
  get solveCurrent(): boolean {
    const solve = this.session?.solve;
    return !!solve?.calibration && solve.captures === this.captures.length;
  }

  get residuals(): {dx: number; dy: number}[][] | null {
    const solve = this.session?.solve;
    return this.solveCurrent && solve && solve.residuals.length > 0
      ? solve.residuals
      : null;
  }

  /** The tallest error bar's error. */
  get maxCaptureError(): number {
    return Math.max(0.01, ...(this.session?.solve?.captureErrors ?? []));
  }

  get poses(): {distance: number; tiltDeg: number}[] {
    return this.captures.map(pose);
  }

  /** Where the pose plot puts a capture, in its 0–100 viewBox. */
  plotX(tiltDeg: number): number {
    return 8 + (Math.min(tiltDeg, 60) / 60) * 88;
  }

  plotY(distance: number): number {
    return 92 - (Math.min(distance, 4) / 4) * 84;
  }

  /**
   * One scale for the current and new calibrations' distortion maps.  It maps both lenses across
   * the image, far too slow for every change detection, so it's worked out again only when the
   * session changes: each poll that brings one makes a new Session.
   */
  get distortionScale(): number {
    const session = this.session;
    if (session !== this.distortionFrom) {
      const lenses = [session?.current, session?.solve?.calibration].filter(
        (lens): lens is NonNullable<typeof lens> => !!lens,
      );
      this.distortionMax = sharedMax(
        lenses,
        session?.imageWidth || null,
        session?.imageHeight || null,
      );
      this.distortionFrom = session;
    }
    return this.distortionMax;
  }

  toggleCheck(check: ValidationCheck): void {
    if (this.checks.has(check)) {
      this.checks.delete(check);
    } else {
      this.checks.add(check);
    }
    this.publish();
  }

  validate(): void {
    void this.calibration.send({
      action: 'VALIDATE',
      checks: [...this.checks],
      validate_solved: this.validateSolved && this.solveCurrent,
    });
  }

  stopValidating(): void {
    void this.calibration.send({action: 'STOP_VALIDATING'});
  }

  get validationRows() {
    return validationRows(this.session?.validation ?? []);
  }

  /** One scale for a measure's grids: its largest cell. */
  gridScale(byLens: ({means: number[]} | null)[]): number {
    let max = 0;
    for (const result of byLens) {
      for (const mean of result?.means ?? []) {
        max = Math.max(max, mean);
      }
    }
    return max;
  }

  async start(): Promise<void> {
    const camera = this.cameraChoice;
    if (camera === null) {
      return;
    }
    this.selected = null;
    this.dropping.clear();
    this.formFrom = null;
    await this.calibration.start(camera, {
      targetCaptures: this.targetCaptures,
    });
  }

  capture(): void {
    void this.calibration.send({action: 'CAPTURE'});
  }

  skip(): void {
    void this.calibration.send({action: 'SKIP_TARGET'});
  }

  undo(): void {
    this.selected = null;
    void this.calibration.send({action: 'UNDO'});
  }

  /**
   * Whether the captures as they are have been solved, and if so whether it can be saved: it
   * solves by itself in the background each time they change.
   */
  get solveState(): {kind: 'ok' | 'warn' | 'pending'; text: string} {
    const captures = this.captures.length;
    const solve = this.session?.solve;
    if (captures < 4) {
      return {
        kind: 'pending',
        text: `Not solved: it solves by itself from 4 captures (${captures} so far).`,
      };
    }
    if (!solve || !this.solveCurrent) {
      if (solve?.error) {
        return {kind: 'warn', text: `Solve failed: ${solve.error}`};
      }
      return {
        kind: 'pending',
        text: solve?.calibration
          ? `Solving ${captures} captures (last solved from ${solve.captures})…`
          : `Solving ${captures} captures…`,
      };
    }
    const error = `${solve.reprojectionError.toFixed(3)} px`;
    if (!solve.valid) {
      return {
        kind: 'warn',
        text:
          `Solved from all ${captures} captures (${error}), but it fails ` +
          `validation: capture more toward the image's edges and corners.`,
      };
    }
    return {
      kind: 'ok',
      text: `Solved from all ${captures} captures (${error}): ready to save.`,
    };
  }

  pick(index: number): void {
    this.selected = this.selected === index ? null : index;
  }

  toggleDrop(index: number): void {
    if (this.dropping.has(index)) {
      this.dropping.delete(index);
    } else {
      this.dropping.add(index);
    }
    this.publish();
  }

  async drop(): Promise<void> {
    const drop = [...this.dropping];
    if (await this.calibration.send({action: 'DROP', drop})) {
      this.dropping.clear();
      this.selected = null;
      this.publish();
    }
  }

  setTarget(): void {
    void this.calibration.send({
      action: 'SET_TARGET',
      target_captures: Number(this.targetCaptures),
    });
  }

  applyBoard(): void {
    if (this.form && !this.boardProblem) {
      void this.calibration.send({
        action: 'SET_BOARD',
        board: boardJson(fromForm(this.form)),
      });
    }
  }

  choose(saved: SavedBoard): void {
    this.form = toForm(saved.board);
    this.applyBoard();
  }

  saveBoard(): void {
    if (this.form && this.boardName.trim() && !this.boardProblem) {
      void this.calibration.send({
        action: 'SAVE_BOARD',
        board_name: this.boardName.trim(),
        board: boardJson(fromForm(this.form)),
      });
    }
  }

  deleteBoard(name: string): void {
    void this.calibration.send({action: 'DELETE_BOARD', board_name: name});
  }

  setCameraId(): void {
    void this.calibration.send({
      action: 'SET_CAMERA_ID',
      camera_id: this.cameraId,
    });
  }

  save(): void {
    void this.calibration.send({action: 'SAVE', force: this.force});
  }

  /** Stores the solve in the camera's own flash, replacing what's there. */
  flash(): void {
    void this.calibration.send({action: 'FLASH', force: this.force});
  }

  /** What the camera has in its flash now, in words. */
  get storedText(): string {
    const status = this.calibration.status;
    if (!status) {
      return '';
    }
    if (status.storedError) {
      return `something it can't read (${status.storedError})`;
    }
    if (!status.storedCameraId && !status.storedCalibrationDate) {
      return 'nothing';
    }
    const id = status.storedCameraId ? `id ${status.storedCameraId}` : 'no id';
    const date = status.storedCalibrationDate;
    return date
      ? `${id}, calibrated ${date.toISOString().slice(0, 16).replace('T', ' ')} UTC`
      : `${id}, no calibration`;
  }

  exportImages(): void {
    void this.calibration.send({action: 'EXPORT_IMAGES'});
  }

  /** Ending without the solve saved or flashed, said so: it's thrown away. */
  discardOk = false;

  /** The solve's saved on the robot, as the file to commit. */
  get saved(): boolean {
    return !!this.session?.solve?.downloadPath;
  }

  get flashed(): boolean {
    return this.calibration.status?.flashState === 'FLASHED';
  }

  /** Ends the session, which keeps only what was saved or flashed. */
  finish(): void {
    if (!this.saved && !this.flashed && !this.discardOk) {
      return;
    }
    this.discardOk = false;
    void this.calibration.send({action: 'FINISH'});
  }

  printBoard(): void {
    const session = this.session;
    const board = session?.board;
    if (!session || !board) {
      return;
    }
    // At its size: the page's width in millimeters.
    const width = board.squaresX * board.squareLength * 1000;
    const page = window.open('', '_blank');
    page?.document.write(
      `<title>ChArUco board</title><style>@page{margin:0}body{margin:0}` +
        `img{width:${width}mm;display:block}</style>` +
        `<img src="${session.boardImagePath}" onload="print()">`,
    );
    page?.document.close();
  }
}

function readMirror(): boolean {
  try {
    return localStorage.getItem(MIRROR_KEY) !== '0';
  } catch {
    return true;
  }
}
