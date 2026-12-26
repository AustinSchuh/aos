import {Component, DoCheck, Input} from '@angular/core';

import {
  Board,
  BoardCell,
  boardJson,
  boardProblem,
  boardShape,
  boardShapeWords,
  CAMERA_ID_PATTERN,
  Capture,
  DICTIONARIES,
  gainText,
  capturesToGo,
  doneWhy,
  finished,
  SessionStatus,
  GOOD_PX,
  guidance,
  lightAdvice,
  meterPosition,
  ON_TARGET,
  OVERKILL_PX,
  pixelsText,
  sameBoard,
  SavedBoard,
  Session,
  uncertaintyAt,
} from '../lib/calibration.js';
import {CalibrationSession} from './calibration';
import {CameraStreams} from './streams';

/** The Intrinsics tab's steps. */
type CalibrateStep = 'capture' | 'board' | 'camera' | 'solve';

/** The localStorage key for whether to mirror the live view. */
const MIRROR_KEY = 'vision.calibrate.mirror';

/** The localStorage key for whether to show the bubble level. */
const LEVEL_KEY = 'vision.calibrate.level';

/** A board as it is edited.  Lengths are in millimeters here, and meters in Board. */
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
 * The Intrinsics tab, which calibrates a camera's lens with a ChArUco board.
 *
 * The person starts a session on a camera, and captures the board in many poses while watching the
 * camera's video.  camera_streamer draws on the video the corners calibration_server found, and
 * the pose to hold the board in next.  The page shows how uncertain the lens is and where.
 * calibration_server solves again after each capture.  Once the result is good, it can be saved,
 * and then downloaded to commit.
 */
@Component({
  selector: 'calibrate-panel',
  templateUrl: './calibrate.ng.html',
})
export class CalibratePanel implements DoCheck {
  @Input({required: true}) cameras: number[] = [];

  readonly dictionaries = DICTIONARIES.map(([name]) => name);

  readonly steps: {key: CalibrateStep; name: string; sub: string}[] = [
    {key: 'board', name: 'Board', sub: ''},
    {key: 'camera', name: 'Camera', sub: ''},
    {key: 'capture', name: 'Capture', sub: ''},
    {key: 'solve', name: 'Result', sub: ''},
  ];
  /** The step being shown. */
  step: CalibrateStep = 'board';
  /**
   * Whether to flip the live view left to right, like a mirror.  When you face the camera, the
   * board then moves on the screen the way you move it.  Kept in this browser.
   */
  mirror = readOn(MIRROR_KEY);
  /** Whether to show the bubble level over the live view.  Kept in this browser. */
  level = readOn(LEVEL_KEY);

  /** The camera picked to calibrate, or null to use the first one. */
  camera: number | null = null;
  targetCaptures = 40;
  /** The board being edited, or null until the session has one. */
  form: BoardForm | null = null;
  /**
   * The session's board when `form` was last copied from it.  Used to tell whether `form` was
   * edited.
   */
  private formFrom: Board | null = null;
  /**
   * The board we sent to the robot, until the session reports it back.  Null when we aren't
   * waiting.
   */
  private boardSent: Board | null = null;
  boardName = '';
  cameraId = '';
  /** The session's camera ID when `cameraId` was last copied from it. */
  private cameraIdFrom = '';
  /** The index of the capture picked in the samples view, or null for none. */
  selected: number | null = null;
  /** Whether to save a solve even if it fails validation. */
  force = false;
  /** The CalibrationSession.pageVersion we last showed. */
  private pageShown = -1;

  constructor(
    readonly calibration: CalibrationSession,
    readonly streams: CameraStreams,
  ) {}

  /**
   * Shows the session's page state when it changes, either because another page changed it or
   * because a new session started.
   */
  ngDoCheck(): void {
    this.followCameraId();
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
    this.step = known(p['step']) ? p['step'] : 'board';
    this.force = p['force'] === true;
  }

  /** Sends this page's step to the session, so that every page shows the same one. */
  publish(): void {
    this.calibration.setPage('calibrate', {
      step: this.step,
      force: this.force,
    });
  }

  /** Goes to `step`.  Going to Capture also starts collecting, if the session was holding. */
  go(step: CalibrateStep): void {
    this.step = step;
    this.publish();
    if (step === 'capture' && this.calibration.status?.holding) {
      void this.calibration.send({action: 'COLLECT'});
    }
  }

  /** Applies the board that was typed, and goes to the next step. */
  async nextFromBoard(): Promise<void> {
    if (this.boardChanged && this.canChangeBoard) {
      if (!(await this.applyBoard())) {
        return;
      }
    }
    this.go('camera');
  }

  /** Saves the camera ID and the number of captures that were typed, and goes to the next step. */
  async nextFromCamera(): Promise<void> {
    await this.saveCameraId();
    await this.saveTarget();
    if (!this.calibration.error) {
      this.go('capture');
    }
  }

  setMirror(mirror: boolean): void {
    this.mirror = mirror;
    keepOn(MIRROR_KEY, mirror);
  }

  setLevel(level: boolean): void {
    this.level = level;
    keepOn(LEVEL_KEY, level);
  }

  /** Whether `step` is finished. */
  isDone(step: CalibrateStep): boolean {
    const status = this.calibration.status;
    const session = this.session;
    switch (step) {
      case 'capture':
        return !!status && finished(status);
      case 'board':
        return status?.holding === false || this.step === 'camera';
      case 'camera':
        return this.cameraIdValid && status?.holding === false;
      case 'solve':
        return this.kept;
    }
  }

  /**
   * The uncertainty under the pointer in the live view, and where the pointer is in the video's
   * box, in CSS pixels.  Null for none.
   */
  hover: {x: number; y: number; text: string} | null = null;

  moveOverVideo(event: MouseEvent): void {
    this.hover = null;
    const video = (event.currentTarget as HTMLElement).querySelector('video');
    const session = this.session;
    if (!video || !session || !(session.imageWidth > 0)) {
      return;
    }
    // The image is scaled to fit inside the video's box and centered, which can leave bars on two
    // sides.  Convert the pointer's position to a fraction of the image, 0 to 1 across and down.
    const box = video.getBoundingClientRect();
    const scale = Math.min(
      box.width / session.imageWidth,
      box.height / session.imageHeight,
    );
    const x = event.clientX - box.left;
    const y = event.clientY - box.top;
    const across = 0.5 + (x - box.width / 2) / (scale * session.imageWidth);
    const down = 0.5 + (y - box.height / 2) / (scale * session.imageHeight);
    const px = uncertaintyAt(
      session.uncertaintyMap,
      session.gridX,
      session.gridY,
      this.mirror ? 1 - across : across,
      down,
    );
    this.hover = px === null ? null : {x, y, text: pixelsText(px)};
  }

  /** Whether this step shows the live view.  The Board and Camera steps are only forms. */
  get showsVideo(): boolean {
    return this.step !== 'board' && this.step !== 'camera';
  }

  /**
   * Whether a calibration session is running.  Focusing and tuning sessions have their own tabs.
   */
  get running(): boolean {
    return (
      this.calibration.running &&
      !this.calibration.focusing &&
      !this.calibration.tuning
    );
  }

  /** The camera image's aspect ratio, for CSS.  Null leaves the stylesheet's. */
  get liveAspect(): string | null {
    const session = this.session;
    return session && session.imageWidth > 0 && session.imageHeight > 0
      ? `${session.imageWidth} / ${session.imageHeight}`
      : null;
  }

  /** The latest Session, or null if it is from a different session than the latest Status. */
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
  readonly finished = finished;

  /** The words after the number of captures, which say how many more it needs. */
  progressText(status: SessionStatus): string {
    const left = capturesToGo(status);
    return left === null
      ? 'captures'
      : left === 0
        ? 'captures. Done.'
        : `captures, about ${left} to go`;
  }

  /** About how many captures it will take in total, for the progress bar. */
  captureGoal(status: SessionStatus): number {
    const left = capturesToGo(status);
    return left === null
      ? status.targetCaptures
      : Math.max(status.captures + left, 1);
  }
  readonly pixels = pixelsText;
  readonly gain = gainText;

  /** What to do once there are enough captures. */
  private get onceDone(): string {
    return this.step === 'capture'
      ? 'Press Next'
      : this.kept
        ? 'Press Done, under the steps'
        : 'Save it, under the steps';
  }

  /** What to do now.  `say` is shown large, with `why` in smaller text under it. */
  get guidance(): {say: string; why: string} {
    const status = this.calibration.status;
    if (this.step === 'board') {
      return {
        say: "Pick the board you'll hold up.",
        why: this.canChangeBoard
          ? 'Check its measurements, then press Next.'
          : 'To change it, undo your captures first.',
      };
    }
    if (this.step === 'camera') {
      return {
        say:
          this.cameraIdValid && this.cameraId === status?.storedCameraId
            ? `This is camera ${this.cameraId}.`
            : 'Type the ID on the camera.',
        why: 'Then press Next.',
      };
    }
    if (status?.holding) {
      return {
        say: 'Nothing has been captured yet.',
        why: 'Fill in Board and Camera, then go to Capture.',
      };
    }
    const just = this.calibration.justCaptured;
    if (just !== null) {
      const entry = this.captureLog.find((e) => e.n === just);
      const then =
        status && finished(status)
          ? doneWhy(this.onceDone)
          : 'Follow the yellow outline.';
      return {
        say: `Captured #${just}.`,
        why: entry ? `Error ${entry.before} → ${entry.after}. ${then}` : then,
      };
    }
    return status
      ? guidance(
          status,
          this.session?.imageWidth || 1456,
          this.mirror,
          this.session?.imageHeight || 1088,
          this.onceDone,
          this.level,
        )
      : {say: '', why: ''};
  }

  /**
   * What to do about the light on the board, or null if there is nothing to say.  It is only shown
   * while the board is being captured or validated.  The guidance already covers a BAD_LIGHT
   * verdict.
   */
  get light(): string | null {
    const status = this.calibration.status;
    return status &&
      this.showsVideo &&
      (this.collecting || status.state === 'VALIDATING') &&
      this.calibration.justCaptured === null &&
      status.verdict !== 'BAD_LIGHT'
      ? lightAdvice(status)
      : null;
  }

  /** Whether the session is taking captures now. */
  get collecting(): boolean {
    const state = this.calibration.status?.state;
    return (
      (state === 'COLLECTING' || state === 'SOLVED') &&
      this.calibration.status?.holding === false
    );
  }

  /** The last 5 captures, newest first, with the uncertainty before and after each one. */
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

  /**
   * The board in the editor.  It follows the session's board, unless the user has edited it.
   *
   * While we wait for the session to take a board we sent, the session still reports the old one.
   * The editor isn't changed until then.
   */
  get board(): BoardForm | null {
    const board = this.session?.board ?? null;
    if (board && this.boardSent) {
      if (!sameBoard(board, this.boardSent)) {
        return this.form;
      }
      // The session now has the board we sent.  Don't copy it to the editor, because the user may
      // have typed more since.
      this.boardSent = null;
      this.formFrom = board;
    }
    if (board && (!this.formFrom || !sameBoard(board, this.formFrom))) {
      this.form = toForm(board);
      this.formFrom = board;
    }
    return this.form;
  }

  /**
   * Copies the session's camera ID when it changes.  This has to happen on every step.  Save
   * needs the ID, and a reloaded page can open on a step after Camera.
   */
  private followCameraId(): void {
    const id = this.session?.cameraId ?? '';
    if (id !== this.cameraIdFrom) {
      this.cameraId = id;
      this.cameraIdFrom = id;
    }
  }

  /** Whether the board in the editor is different from the one it was copied from. */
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

  /** Whether the last solve used all of the current captures, and succeeded. */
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

  async start(): Promise<void> {
    const camera = this.cameraChoice;
    if (camera === null) {
      return;
    }
    this.selected = null;
    this.formFrom = null;
    this.boardSent = null;
    await this.calibration.start(camera, {
      targetCaptures: this.targetCaptures,
      hold: true,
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
   * Whether the current captures have been solved, and whether that solve can be saved.
   * calibration_server solves in the background each time the captures change.
   */
  get solveState(): {kind: 'ok' | 'warn' | 'pending'; text: string} {
    const captures = this.captures.length;
    const solve = this.session?.solve;
    if (captures < this.leastToSolve) {
      return {
        kind: 'pending',
        text: `It solves by itself from ${this.leastToSolve} captures, ${captures} so far.`,
      };
    }
    if (!solve || !this.solveCurrent) {
      if (solve?.error) {
        return {kind: 'warn', text: `Solve failed: ${solve.error}`};
      }
      return {
        kind: 'pending',
        text: solve?.calibration
          ? `Solving ${captures} captures, last solved from ${solve.captures}…`
          : `Solving ${captures} captures…`,
      };
    }
    const error = `${solve.reprojectionError.toFixed(3)} px`;
    if (!solve.valid) {
      return {
        kind: 'warn',
        text:
          `Solved, ${error} error, but it fails validation. Capture more ` +
          `at the picture's edges and corners.`,
      };
    }
    return {
      kind: 'ok',
      text: `Solved from all ${captures} captures, ${error} error: ready to save.`,
    };
  }

  /**
   * The board's squares, colored by how far each is bent out of the plane.  Computed again when
   * there is a new Session, which `shapeFrom` keeps track of.
   */
  private shapeFrom: Session | null = null;
  private shapeCells: (BoardCell & {color: string})[] = [];

  get shape(): (BoardCell & {color: string})[] {
    const session = this.session;
    if (session !== this.shapeFrom) {
      this.shapeFrom = session;
      const board = session?.board;
      const cells = board
        ? boardShape(
            session?.solve?.boardBendTermsMm ?? [],
            board.squaresX,
            board.squaresY,
          )
        : [];
      // Blend each square from dark gray to full color by how far it is bent.  Full color is 0.25
      // mm, or the largest bend if that is more.  Orange is behind the board's average, and blue
      // is in front.
      const most = Math.max(0.25, ...cells.map((c) => Math.abs(c.mm)));
      this.shapeCells = cells.map((c) => {
        const part = Math.abs(c.mm) / most;
        const [r, g, b] = c.mm > 0 ? [240, 138, 60] : [78, 161, 255];
        const mix = (v: number) => Math.round(38 + (v! - 38) * part);
        return {...c, color: `rgb(${mix(r!)},${mix(g!)},${mix(b!)})`};
      });
    }
    return this.shapeCells;
  }

  get shapeWords(): string {
    return boardShapeWords(this.shape);
  }

  /** The squares to label with their depth: the four corners and the middle. */
  get shapeLabels(): BoardCell[] {
    const board = this.session?.board;
    if (!board || this.shape.length === 0) {
      return [];
    }
    const [x, y] = [board.squaresX - 1, board.squaresY - 1];
    const at = (cx: number, cy: number) =>
      this.shape.find((c) => c.x === cx && c.y === cy)!;
    return [
      at(0, 0),
      at(x, 0),
      at(0, y),
      at(x, y),
      at(Math.round(x / 2), Math.round(y / 2)),
    ];
  }

  /** The fewest captures the robot solves from. */
  get leastToSolve(): number {
    return this.calibration.status?.leastToSolve ?? 10;
  }

  /** The fewest captures to save from, and to aim for. */
  get leastToSave(): number {
    return this.calibration.status?.leastToSave ?? 20;
  }

  /** How many more captures the solve needs before it can be saved. */
  get moreToSave(): number {
    return Math.max(0, this.leastToSave - (this.session?.solve?.captures ?? 0));
  }

  /** The fewest captures the split check can be measured from. */
  readonly leastToSplit = 20;

  /** What the solve's result is, and what to do about it. */
  get result(): {kind: 'ok' | 'warn' | 'pending'; say: string; why: string} {
    const status = this.calibration.status;
    const solve = this.session?.solve;
    if (solve?.error) {
      return {
        kind: 'warn',
        say: "It couldn't be worked out.",
        why: solve.error,
      };
    }
    if (!solve || !this.solveCurrent || !status) {
      return {kind: 'pending', say: 'Working it out…', why: ''};
    }
    if (!solve.valid) {
      return {
        kind: 'warn',
        say: 'Not good enough yet. Capture more near the edges.',
        why: solve.validationError,
      };
    }
    if (this.kept) {
      return {
        kind: 'ok',
        say: status.cameraHasFlash ? 'Saved and flashed.' : 'Saved.',
        why: 'Press Done, under the steps.',
      };
    }
    if (this.saved || this.flashed) {
      return {
        kind: 'warn',
        say: this.saved
          ? 'Saved. Now flash it to the camera.'
          : 'Flashed. Now save it to the robot.',
        why: '',
      };
    }
    if (this.moreToSave > 0) {
      return {
        kind: 'pending',
        say: `Capture ${this.moreToSave} more to save it.`,
        why: 'With this few, the lens can be a few pixels off.',
      };
    }
    return !finished(status)
      ? {
          kind: 'pending',
          say: 'It works, but more captures will make it better.',
          why: `${status.captures} ${this.progressText(status)}.`,
        }
      : {
          kind: 'ok',
          say: status.cameraHasFlash
            ? 'Good. Save it and flash it.'
            : 'Good. Press Save.',
          why: '',
        };
  }

  /** Selects capture `index`, or clears the selection if it is already selected. */
  pick(index: number): void {
    this.selected = this.selected === index ? null : index;
  }

  /** Sends the number of captures to collect, if it changed. */
  async saveTarget(): Promise<void> {
    if (Number(this.targetCaptures) !== this.session?.targetCaptures) {
      await this.calibration.send({
        action: 'SET_TARGET',
        target_captures: Number(this.targetCaptures),
      });
    }
  }

  /** Sends the edited board to the session.  Returns whether the session can use it. */
  async applyBoard(): Promise<boolean> {
    if (!this.form || this.boardProblem || !this.canChangeBoard) {
      return false;
    }
    const board = fromForm(this.form);
    if (sameBoard(board, this.session?.board ?? null)) {
      this.boardSent = null;
      return true;
    }
    this.boardSent = board;
    const sent = await this.calibration.send({
      action: 'SET_BOARD',
      board: boardJson(board),
    });
    if (!sent && this.boardSent === board) {
      this.boardSent = null;
    }
    return sent;
  }

  /** Whether `saved` is the session's board. */
  using(saved: SavedBoard): boolean {
    return sameBoard(saved.board, this.session?.board ?? null);
  }

  choose(saved: SavedBoard): void {
    this.form = toForm(saved.board);
    void this.applyBoard();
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

  /** Sends the camera's ID, if it is valid and it changed. */
  async saveCameraId(): Promise<void> {
    if (this.cameraIdValid && this.cameraId !== this.session?.cameraId) {
      await this.calibration.send({
        action: 'SET_CAMERA_ID',
        camera_id: this.cameraId,
      });
    }
  }

  /** Why the solve can't be saved yet and what to do about it.  Empty if it can be saved. */
  get saveWait(): string {
    const solve = this.session?.solve;
    if (this.captures.length < this.leastToSolve) {
      return 'Capture the board first.';
    }
    if (!this.solveCurrent || !solve) {
      return solve?.error
        ? 'The solve failed. See Result.'
        : 'Working out the lens…';
    }
    if (!this.cameraIdValid) {
      return "Type the camera's ID on the Camera step first.";
    }
    if (this.force) {
      return '';
    }
    if (this.moreToSave > 0) {
      return `Capture ${this.moreToSave} more first.`;
    }
    return solve.valid ? '' : 'It fails a check. See Result.';
  }

  get canSave(): boolean {
    return this.saveWait === '';
  }

  /** Saves the solve on the robot, and goes to the Result step, which has the file to download. */
  save(): void {
    if (this.step !== 'solve') {
      this.go('solve');
    }
    void this.calibration.send({action: 'SAVE', force: this.force});
  }

  /** Writes the solve to the camera's own flash, replacing the calibration there. */
  flash(): void {
    void this.calibration.send({action: 'FLASH', force: this.force});
  }

  /** Describes what is in the camera's flash now. */
  get storedText(): string {
    const status = this.calibration.status;
    if (!status) {
      return '';
    }
    if (status.storedError) {
      return `unreadable: ${status.storedError}`;
    }
    if (!status.storedCameraId && !status.storedCalibrationDate) {
      return 'nothing';
    }
    const id = status.storedCameraId ? `ID ${status.storedCameraId}` : 'no ID';
    const date = status.storedCalibrationDate;
    return date
      ? `${id}, calibrated ${date.toISOString().slice(0, 16).replace('T', ' ')} UTC`
      : `${id}, no calibration`;
  }

  exportImages(): void {
    void this.calibration.send({action: 'EXPORT_IMAGES'});
  }

  /** Whether the solve has been saved on the robot. */
  get saved(): boolean {
    return !!this.session?.solve?.downloadPath;
  }

  /** Whether the solve has been written to the camera's flash. */
  get flashed(): boolean {
    return this.calibration.status?.flashState === 'FLASHED';
  }

  /**
   * Whether the solve is saved everywhere it should be: on the robot, and in the camera if it has
   * flash.
   */
  get kept(): boolean {
    return (
      this.saved && (this.flashed || !this.calibration.status?.cameraHasFlash)
    );
  }

  /** What is lost or left undone by leaving now.  Empty for nothing. */
  get leavingLoses(): string {
    const captures = this.calibration.status?.captures ?? 0;
    if (this.kept || captures === 0) {
      return '';
    }
    if (this.saved) {
      return 'Not flashed yet. The camera still has its old calibration.';
    }
    if (this.flashed) {
      return "It's in the camera, but not saved to the robot.";
    }
    return `This throws away your ${captures} ${captures === 1 ? 'capture' : 'captures'}.`;
  }

  /** Ends the session.  Only what was saved or flashed is kept. */
  finish(): void {
    void this.calibration.send({action: 'FINISH'});
  }

  printBoard(): void {
    const session = this.session;
    const board = session?.board;
    if (!session || !board) {
      return;
    }
    // Print the board at its real size, by giving the image's width in millimeters.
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

/** Reads an on/off setting from localStorage.  It is on unless it was turned off. */
function readOn(key: string): boolean {
  try {
    return localStorage.getItem(key) !== '0';
  } catch {
    return true;
  }
}

function keepOn(key: string, on: boolean): void {
  try {
    localStorage.setItem(key, on ? '1' : '0');
  } catch {
    // There is no storage, so the setting only lasts until the page is reloaded.
  }
}
