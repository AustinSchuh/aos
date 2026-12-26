import {Component, DoCheck, Input, ViewChild} from '@angular/core';

import {Session, SessionStatus} from '../lib/calibration.js';
import {
  BLUR_CHART,
  BlurChart,
  blurChart,
  EDGES,
  facing,
  FocusTarget,
  focusRecordJson,
  Place,
  placeOf,
  printVerdict,
  sides,
  targetDistanceM,
  EDGE_MEASUREMENTS,
  median,
  nearCheck,
} from '../lib/focus.js';
import {hyperfocalM, inFocus} from '../lib/optics.js';
import {numberOrNull, strings} from '../lib/page_state.js';
import {CalibrationSession} from './calibration';
import {CameraTile} from './camera_tile';
import {zoomHalfPx} from './star_zoom';
import {CameraStreams} from './streams';

export type Step = 'lens' | 'print' | 'focus' | 'parallel' | 'near' | 'lock';

/** How many blur measurements the trace keeps.  At 5 Hz, this is 20 seconds. */
const TRACE = 100;

/**
 * The radius of the focus target's star in mm.  This has to match kStarRadiusMm in focus_target.h.
 */
const STAR_RADIUS_MM = 75;

/**
 * The Focus tab, which guides someone through focusing a camera's lens before it is glued and
 * calibrated.  The steps are:
 *
 * 1. Lens and range: enter the lens, and pick the distance to focus at.  The default is the
 *    hyperfocal distance.
 * 2. Print focus targets: print the targets, and measure how large they printed.
 * 3. Focus: turn the lens until a target in the middle has the least blur.
 * 4. Parallel: check that the lens is parallel to the sensor.  Compare the blur of targets on
 *    opposite edges of the image, then turn the camera a quarter turn to compare the other two
 *    edges.
 * 5. Near limit: check that a target is still sharp at the nearest distance that should be in
 *    focus.
 * 6. Glue and recheck: glue or lock the lens, check that it is still in focus, and save the
 *    results.
 *
 * calibration_server measures the targets in a FOCUSING session.  camera_streamer draws each
 * target's outline and blur circle on the video.
 */
@Component({
  selector: 'focus-panel',
  templateUrl: './focus.ng.html',
})
export class FocusPanel implements DoCheck {
  @Input({required: true}) cameras: number[] = [];

  /** The blur chart's layout. */
  readonly layout = BLUR_CHART;
  readonly steps: {key: Step; name: string; sub: string}[] = [
    {key: 'lens', name: 'Lens and range', sub: ''},
    {key: 'print', name: 'Print focus targets', sub: ''},
    {key: 'focus', name: 'Focus', sub: ''},
    {key: 'parallel', name: 'Parallel', sub: 'optional'},
    {key: 'near', name: 'Near limit', sub: 'optional'},
    {key: 'lock', name: 'Glue and recheck', sub: 'or use the lock ring'},
  ];
  /** The camera picked to focus, or null to use the first one. */
  camera: number | null = null;
  step: Step = 'lens';
  /** The steps which have been finished. */
  readonly done = new Set<Step>();
  /**
   * The measured lengths of the two marks on the printed target, in mm.  Both are 150 if it
   * printed at the right size.  A goes across and B goes down.
   */
  printA = 150;
  printB = 150;
  /** The session's print scale when `printA` and `printB` were last copied from it. */
  private printFrom = '';
  /** The middle target's recent blur measurements in pixels, with the newest last. */
  trace: number[] = [];
  /** The last Status that follow() used. */
  private traced: SessionStatus | null = null;
  /**
   * The blur at each edge of the image, in pixels.  This is the median of its last few
   * measurements.
   */
  readonly edgeBlur: Partial<Record<Place, number>> = {};
  /** The last EDGE_MEASUREMENTS blurs at each edge. */
  private readonly edgeRecent: Partial<Record<Place, number[]>> = {};
  /**
   * The blur in pixels which was recorded at the Focus, Near limit and Glue steps.  Null until
   * then.
   */
  focusedBlur: number | null = null;
  nearBlur: number | null = null;
  lockedBlur: number | null = null;
  /** Whether the results have been saved for the camera. */
  saved = false;

  /** The CalibrationSession.pageVersion we last showed. */
  private pageShown = -1;

  /** The live view.  StarZoom magnifies the middle star from its video. */
  @ViewChild(CameraTile) private tile?: CameraTile;

  get tileVideo(): HTMLVideoElement | null {
    return this.tile?.video.nativeElement ?? null;
  }

  constructor(
    readonly calibration: CalibrationSession,
    readonly streams: CameraStreams,
  ) {}

  /**
   * Shows the session's page state when it changes, either because another page changed it or
   * because a new session started.
   */
  ngDoCheck(): void {
    if (this.calibration.pageVersion === this.pageShown) {
      return;
    }
    this.pageShown = this.calibration.pageVersion;
    const part = this.calibration.pageState['focus'];
    const p = (typeof part === 'object' && part !== null ? part : {}) as Record<
      string,
      unknown
    >;
    const known = (s: unknown): s is Step =>
      this.steps.some((step) => step.key === s);
    if (part === undefined) {
      // This is a new session, so clear the measurements from the last one.
      this.reset();
    }
    this.step = known(p['step']) ? p['step'] : 'lens';
    this.done.clear();
    for (const s of strings(p['done'])) {
      if (known(s)) this.done.add(s);
    }
    this.focusedBlur = numberOrNull(p['focusedBlur']);
    this.nearBlur = numberOrNull(p['nearBlur']);
    this.lockedBlur = numberOrNull(p['lockedBlur']);
    this.saved = p['saved'] === true;
  }

  /**
   * Sends the current step and the recorded results to the session, so that every page shows the
   * same.
   */
  private publish(): void {
    this.calibration.setPage('focus', {
      step: this.step,
      done: [...this.done],
      focusedBlur: this.focusedBlur,
      nearBlur: this.nearBlur,
      lockedBlur: this.lockedBlur,
      saved: this.saved,
    });
  }

  get running(): boolean {
    return this.calibration.focusing;
  }

  get cameraChoice(): number | null {
    return this.camera ?? this.cameras[0] ?? null;
  }

  get status(): SessionStatus | null {
    return this.calibration.status;
  }

  /** The latest Session, or null if it is from a different session than the latest Status. */
  get session(): Session | null {
    const session = this.calibration.session;
    return session && session.sessionId === this.status?.sessionId
      ? session
      : null;
  }

  /** Whether this step has a panel beside the live view. */
  get hasSide(): boolean {
    return this.step !== 'print';
  }

  stream(camera: number): MediaStream | null {
    return this.streams.videoFor(camera).stream;
  }

  stoppedMs(camera: number): number {
    return this.streams.videoFor(camera).stoppedMs;
  }

  /**
   * What the lens saved for the camera works out to.  Distances are in meters, and are null when
   * no lens is saved.  `limitPx` is the blur allowed, `nearM` to `farM` is the range in focus, and
   * `targetM` is how far away to put the target to focus on.  `focusM` is 0 and `farM` is null for
   * infinity.
   */
  get optics(): {
    limitPx: number;
    hyperfocalM: number | null;
    focusM: number;
    nearM: number | null;
    farM: number | null;
    targetM: number | null;
  } {
    const lens = this.session?.lens ?? null;
    const H = lens
      ? hyperfocalM(
          lens.focalLengthMm,
          lens.fNumber,
          lens.pixelPitchUm,
          lens.blurPx,
        )
      : null;
    const focusM = lens?.focusM ?? 0;
    const range = H !== null ? inFocus(H, focusM) : null;
    return {
      limitPx: lens?.blurPx ?? 2,
      hyperfocalM: H,
      focusM,
      nearM: range?.nearM ?? null,
      farM: range && Number.isFinite(range.farM) ? range.farM : null,
      targetM: H !== null ? targetDistanceM(focusM, H) : null,
    };
  }

  /** Each target that is seen, with its place in the image and instructions to line it up. */
  get targets(): {target: FocusTarget; place: Place | null; set: string[]}[] {
    const status = this.status;
    const session = this.session;
    if (!status || !session) {
      return [];
    }
    this.follow(status);
    const middle = this.middle;
    return status.targets.map((target) => ({
      target,
      place: placeOf(
        target.x,
        target.y,
        session.imageWidth,
        session.imageHeight,
      ),
      set: facing(target, middle?.distanceM ?? null),
    }));
  }

  readonly byIndex = (index: number): number => index;

  /**
   * Half the width to show around every star on the Parallel step, in image pixels.  All of them
   * use the widest that any of them needs, so that they can be compared.
   */
  get starHalfPx(): number {
    return Math.max(
      0,
      ...(this.status?.targets ?? []).map((t) =>
        zoomHalfPx(t.blurPx, t.radiusPx),
      ),
    );
  }

  /** The target in the middle of the image.  If only one target is seen, it is that one. */
  get middle(): FocusTarget | null {
    const status = this.status;
    const session = this.session;
    if (!status || !session) {
      return null;
    }
    this.follow(status);
    return (
      status.targets.find(
        (t) =>
          placeOf(t.x, t.y, session.imageWidth, session.imageHeight) ===
          'middle',
      ) ?? (status.targets.length === 1 ? status.targets[0]! : null)
    );
  }

  /**
   * Adds a new Status's blur measurements to `trace` and `edgeBlur`.  Does nothing if it has
   * already used this Status.
   */
  private follow(status: SessionStatus): void {
    if (status === this.traced) {
      return;
    }
    this.traced = status;
    const session = this.session;
    if (!session) {
      return;
    }
    let middle: number | null = null;
    for (const t of status.targets) {
      const place = placeOf(t.x, t.y, session.imageWidth, session.imageHeight);
      if (t.blurPx === null) continue;
      if (place === 'middle' || status.targets.length === 1) middle = t.blurPx;
      if (place && place !== 'middle') {
        const recent = [...(this.edgeRecent[place] ?? []), t.blurPx].slice(
          -EDGE_MEASUREMENTS,
        );
        this.edgeRecent[place] = recent;
        this.edgeBlur[place] = median(recent)!;
      }
    }
    if (middle !== null) {
      this.trace = [...this.trace.slice(-(TRACE - 1)), middle];
    }
  }

  /** Compares the blur on opposite edges.  Reading `targets` first makes sure it's up to date. */
  get sides() {
    void this.targets;
    return sides(this.edgeBlur);
  }

  /**
   * The measured lengths in the editor.  They are copied from the session when the session's
   * change.
   */
  get print(): {a: number; b: number} {
    const session = this.session;
    if (session) {
      const from = `${session.printAcross} ${session.printDown}`;
      if (from !== this.printFrom) {
        this.printFrom = from;
        this.printA = Math.round(session.printAcross * 150 * 100) / 100;
        this.printB = Math.round(session.printDown * 150 * 100) / 100;
      }
    }
    return {a: this.printA, b: this.printB};
  }

  get printCheck() {
    return printVerdict(Number(this.printA), Number(this.printB));
  }

  /**
   * How far away the middle target should be on this step, in meters.  Focus and Glue use the
   * distance the lens is focused at, and Near limit uses the nearest distance in focus.  Null on
   * the other steps.
   */
  get aimM(): number | null {
    switch (this.step) {
      case 'focus':
      case 'lock':
        return this.optics.targetM;
      case 'near':
        return this.optics.nearM;
      default:
        return null;
    }
  }

  /**
   * Whether the middle target is within 5% of the distance it should be at.  Null if there is no
   * target or no distance to aim for.
   */
  get atAim(): boolean | null {
    const aim = this.aimM;
    const middle = this.middle;
    return aim !== null && middle
      ? Math.abs(middle.distanceM - aim) <= 0.05 * aim
      : null;
  }

  /**
   * The circle to draw on the video to show where to hold the target, in image pixels.
   *
   * It is centered in the image, and is as big as the target's star looks at the distance `aimM`.
   * With a pinhole camera, a radius of R mm at Z mm looks like focal_px * R / Z pixels.  Ignoring
   * the lens's distortion is close enough in the middle of the image.
   */
  get aimCircle(): {
    width: number;
    height: number;
    cx: number;
    cy: number;
    r: number;
  } | null {
    const aim = this.aimM;
    const session = this.session;
    const lens = session?.lens;
    if (aim === null || !session || session.imageWidth <= 0) {
      return null;
    }
    // Use the measured focal length if there is one.  Otherwise, use the one entered for the lens.
    const focalPx =
      session.estimatedFocalPx ??
      (lens && lens.pixelPitchUm > 0
        ? lens.focalLengthMm / (lens.pixelPitchUm / 1000)
        : null);
    if (focalPx === null) {
      return null;
    }
    // How many pixels wide 1 mm of the target's design looks at that distance.  The average of the
    // two print scales corrects for how large it printed.
    const scale =
      ((focalPx / (aim * 1000)) * (session.printAcross + session.printDown)) /
      2;
    return {
      width: session.imageWidth,
      height: session.imageHeight,
      cx: session.imageWidth / 2,
      cy: session.imageHeight / 2,
      r: STAR_RADIUS_MM * scale,
    };
  }

  /**
   * The chart of blur against distance for the saved lens.  It marks the range in focus, the
   * distance the lens is focused at, and the hyperfocal distance.
   */
  get chart(): BlurChart | null {
    const o = this.optics;
    return o.hyperfocalM !== null
      ? blurChart(
          o.focusM,
          o.hyperfocalM,
          o.limitPx,
          o.nearM,
          o.farM,
          o.targetM,
        )
      : null;
  }

  /**
   * The trace as an SVG polyline which is 300 wide and 80 tall, and the heights of the lines for
   * the blur limit and the best blur.
   */
  get traceChart(): {points: string; limitY: number; bestY: number | null} {
    // Fit the highest blur in the trace, and at least three times the limit.
    const top = Math.max(3 * this.optics.limitPx, ...this.trace) * 1.1;
    const y = (px: number) => 75 - (Math.min(px, top) / top) * 70;
    const points = this.trace
      .map(
        (b, i) => `${((i / (TRACE - 1)) * 300).toFixed(1)},${y(b).toFixed(1)}`,
      )
      .join(' ');
    const best = this.middle?.bestBlurPx ?? null;
    return {
      points,
      limitY: y(this.optics.limitPx),
      bestY: best !== null ? y(best) : null,
    };
  }

  /** What to do while turning the lens on the Focus step. */
  get turning(): {say: string; why: string; good: boolean} {
    const m = this.middle;
    const limit = this.optics.limitPx;
    if (!m) {
      return {
        say: 'Put a target in the middle.',
        why: `${this.optics.targetM !== null ? this.optics.targetM.toFixed(2) + ' m away, ' : ''}facing the camera.`,
        good: false,
      };
    }
    if (m.blurPx === null) {
      return {
        say: "Can't measure the blur.",
        why: 'Light the star evenly, and keep it all in view.',
        good: false,
      };
    }
    const best = m.bestBlurPx ?? m.blurPx;
    if (this.atBest && m.blurPx <= limit) {
      return {
        say: 'In focus. Stop here.',
        why: `The best yet, under the ${limit} px limit.`,
        good: true,
      };
    }
    if (this.sharpestItGets) {
      return {
        say: 'As sharp as it gets. Stop here.',
        why: `The best, ${best.toFixed(2)} px, is over the ${limit} px limit. Raise Allowable Blur on the Lens step to match.`,
        good: true,
      };
    }
    if (m.blurPx > best * 1.15) {
      return {
        say: 'Too far. Turn back.',
        why: `Best: ${best.toFixed(2)} px.`,
        good: false,
      };
    }
    return {
      say: 'Turn the lens slowly, one way.',
      why: 'Find the lowest blur, then come back to it.',
      good: false,
    };
  }

  /** Whether the middle target's blur is within 5% of the best seen. */
  get atBest(): boolean {
    const m = this.middle;
    if (!m || m.blurPx === null) {
      return false;
    }
    return m.blurPx <= (m.bestBlurPx ?? m.blurPx) * 1.05;
  }

  /**
   * Whether this is the sharpest the lens can get.  That is known once the lens has been turned
   * through its best focus and back.  So the trace has to reach the best blur, then get more than
   * 15% worse, and now be back at the best.
   */
  get sharpestItGets(): boolean {
    const best = this.middle?.bestBlurPx ?? null;
    if (!this.atBest || best === null) {
      return false;
    }
    const at = this.trace.findIndex((b) => b <= best * 1.05);
    return at >= 0 && this.trace.slice(at + 1).some((b) => b > best * 1.15);
  }

  go(step: Step): void {
    this.step = step;
    this.publish();
  }

  /** Marks `from` as finished, and goes to the step after it. */
  next(from: Step): void {
    this.done.add(from);
    const i = this.steps.findIndex((s) => s.key === from);
    this.step = this.steps[Math.min(i + 1, this.steps.length - 1)]!.key;
    this.publish();
  }

  /** Goes back to the first step and clears the measurements, for a new session. */
  private reset(): void {
    this.step = 'lens';
    this.done.clear();
    this.trace = [];
    for (const place of Object.keys(this.edgeBlur) as Place[]) {
      delete this.edgeBlur[place];
      delete this.edgeRecent[place];
    }
    this.focusedBlur = null;
    this.nearBlur = null;
    this.lockedBlur = null;
    this.saved = false;
    this.printFrom = '';
  }

  async start(): Promise<void> {
    const camera = this.cameraChoice;
    if (camera === null) {
      return;
    }
    this.reset();
    await this.calibration.start(camera, {focus: true});
  }

  /** Sends the measured lengths of the printed marks. */
  setPrint(): void {
    void this.calibration.send({
      action: 'SET_PRINT_SCALE',
      print_a_mm: Number(this.printA),
      print_b_mm: Number(this.printB),
    });
  }

  /** Saves the measured lengths if they changed, and goes to the next step. */
  nextFromPrint(): void {
    if (!this.printSet) {
      this.setPrint();
    }
    this.next('print');
  }

  /** Forgets the best blur, to start turning the lens again. */
  resetBest(): void {
    this.trace = [];
    void this.calibration.send({action: 'RESET_BEST'});
  }

  /** Records the middle target's blur, and goes to the next step. */
  recordFocus(): void {
    const m = this.middle;
    this.focusedBlur = m?.blurPx ?? null;
    this.next('focus');
  }

  /** What to do on the Near limit step, and whether the lens passes. */
  get near() {
    return nearCheck(
      this.middle?.distanceM ?? null,
      this.optics.nearM,
      this.middle?.blurPx ?? null,
      this.optics.limitPx,
    );
  }

  recordNear(): void {
    this.nearBlur =
      this.middle?.blurPx ?? this.status?.targets[0]?.blurPx ?? null;
    this.next('near');
  }

  recordLocked(): void {
    this.lockedBlur = this.middle?.blurPx ?? null;
    this.publish();
  }

  /**
   * Whether the lens stayed in focus when it was locked.  The blur can't be more than 15% worse
   * than before.  It also has to be within the limit, unless it was already over the limit before.
   */
  get lockedOk(): boolean {
    const locked = this.lockedBlur;
    const focused = this.focusedBlur;
    if (locked === null) {
      return false;
    }
    if (focused === null) {
      return locked <= this.optics.limitPx;
    }
    return (
      locked <= focused * 1.15 &&
      (locked <= this.optics.limitPx || focused > this.optics.limitPx)
    );
  }

  /** Saves the results for the camera. */
  async save(): Promise<void> {
    const edge = (p: Place) => this.edgeBlur[p] ?? 0;
    if (
      await this.calibration.send({
        action: 'SAVE_FOCUS',
        focus_record: focusRecordJson({
          realtimeNs: 0,
          focusM: this.optics.focusM,
          blurLimitPx: this.optics.limitPx,
          centreBlurPx: this.focusedBlur ?? 0,
          edgeBlurPx: EDGES.map(edge),
          nearBlurPx: this.nearBlur ?? 0,
          lockedBlurPx: this.lockedBlur ?? 0,
        }),
      })
    ) {
      this.saved = true;
      this.done.add('lock');
      this.publish();
    }
  }

  /** Ends the session.  Only what was saved is kept. */
  end(): void {
    this.reset();
    void this.calibration.send({action: 'FINISH'});
  }

  /** Whether the camera has a saved lens, so that the range in focus is known. */
  get lensSet(): boolean {
    return this.optics.hyperfocalM !== null;
  }

  /** Whether the measured lengths match the ones saved for the camera. */
  get printSet(): boolean {
    const session = this.session;
    return (
      !!session &&
      Math.abs(session.printAcross * 150 - Number(this.printA)) < 0.01 &&
      Math.abs(session.printDown * 150 - Number(this.printB)) < 0.01
    );
  }

  /** Formats the time a record was saved, or returns an empty string if there is none. */
  when(realtimeNs: number): string {
    return realtimeNs > 0 ? new Date(realtimeNs / 1e6).toLocaleString() : '';
  }
}
