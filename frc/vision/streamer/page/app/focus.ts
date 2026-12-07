import {Component, DoCheck, Input} from '@angular/core';

import {Session, SessionStatus} from '../lib/calibration.js';
import {
  blurAt,
  CORNERS,
  facing,
  FocusTarget,
  focusRecordJson,
  Place,
  placeOf,
  printVerdict,
  sides,
  targetDistanceM,
} from '../lib/focus.js';
import {hyperfocalM, inFocus} from '../lib/optics.js';
import {numberOrNull, strings} from '../lib/page_state.js';
import {CalibrationSession} from './calibration';
import {CameraStreams} from './streams';

export type Step = 'lens' | 'print' | 'focus' | 'parallel' | 'near' | 'lock';

/** The last this many blurs, at 5 Hz: 20 seconds. */
const TRACE = 100;

/**
 * The Focus tab: walks someone through focusing a camera's lens on a printed target before it's
 * glued and calibrated.  Where to focus (its hyperfocal distance, by default), the target
 * printed and measured, the lens turned to the least blur, checked square from targets in the
 * corners, checked at the near limit, then locked and checked again, and kept for the camera.
 * calibration_server measures the targets (a FOCUSING session); camera_streamer draws each one's
 * outline and blur circle into the video.
 */
@Component({
  selector: 'focus-panel',
  templateUrl: './focus.ng.html',
})
export class FocusPanel implements DoCheck {
  @Input({required: true}) cameras: number[] = [];

  readonly steps: {key: Step; name: string; sub: string}[] = [
    {key: 'lens', name: 'Lens and range', sub: 'where to focus'},
    {key: 'print', name: 'Print and measure', sub: 'the target, with a ruler'},
    {key: 'focus', name: 'Focus', sub: 'a target in the middle'},
    {key: 'parallel', name: 'Parallel', sub: 'targets in the corners'},
    {key: 'near', name: 'Near limit', sub: 'a target up close'},
    {key: 'lock', name: 'Lock and recheck', sub: 'glue or lock ring'},
  ];
  readonly corners = CORNERS;
  readonly sheets = [1, 2, 3, 4, 5];
  camera: number | null = null;
  step: Step = 'lens';
  readonly done = new Set<Step>();
  /** The measuring marks, as measured, mm. */
  printA = 150;
  printB = 150;
  private printFrom = '';
  /** The middle target's blur, newest last. */
  trace: number[] = [];
  private traced: SessionStatus | null = null;
  /** Each corner's latest blur, and what was recorded along the way. */
  readonly cornerBlur: Partial<Record<Place, number>> = {};
  focusedBlur: number | null = null;
  nearBlur: number | null = null;
  lockedBlur: number | null = null;
  saved = false;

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
    const part = this.calibration.pageState['focus'];
    const p = (typeof part === 'object' && part !== null ? part : {}) as Record<
      string,
      unknown
    >;
    const known = (s: unknown): s is Step =>
      this.steps.some((step) => step.key === s);
    if (part === undefined) {
      // A new session: start over, with nothing measured.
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

  /** Keeps where this page is with the session, for every page to show. */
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

  get session(): Session | null {
    const session = this.calibration.session;
    return session && session.sessionId === this.status?.sessionId
      ? session
      : null;
  }

  stream(camera: number): MediaStream | null {
    return this.streams.videoFor(camera).stream;
  }

  stoppedMs(camera: number): number {
    return this.streams.videoFor(camera).stoppedMs;
  }

  /** The blur allowed, the hyperfocal distance, and the range in focus, from the lens as kept. */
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

  /** Each target, where it is in the picture, and how to set it. */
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

  /** The target in the middle, or the only one. */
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

  /** Keeps the middle's blur, and each corner's, as new Statuses come. */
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
      if (place && place !== 'middle') this.cornerBlur[place] = t.blurPx;
    }
    if (middle !== null) {
      this.trace = [...this.trace.slice(-(TRACE - 1)), middle];
    }
  }

  get sides() {
    void this.targets;
    return sides(this.cornerBlur);
  }

  /** The measured print, from the session until edited. */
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

  /** The blur against distance with the lens focused as kept, for a chart 300 x 120. */
  get chart(): {
    curve: string;
    band: {x: number; width: number} | null;
    limitY: number;
    targetX: number | null;
    ticks: {x: number; label: string}[];
  } | null {
    const o = this.optics;
    if (o.hyperfocalM === null) {
      return null;
    }
    const H = o.hyperfocalM;
    const x = (m: number) =>
      ((Math.log10(m) - Math.log10(0.3)) / (Math.log10(30) - Math.log10(0.3))) *
      300;
    const y = (px: number) => 110 - (Math.min(px, 6) / 6) * 100;
    let curve = '';
    for (let i = 0; i <= 120; i++) {
      const m = 10 ** (Math.log10(0.3) + (i / 120) * 2);
      curve += `${i ? 'L' : 'M'}${x(m).toFixed(1)},${y(blurAt(m, o.focusM, H, o.limitPx)).toFixed(1)}`;
    }
    const near = o.nearM;
    const far = o.farM;
    return {
      curve,
      band:
        near !== null
          ? {x: x(near), width: (far !== null ? x(far) : 300) - x(near)}
          : null,
      limitY: y(o.limitPx),
      targetX: o.targetM !== null && o.targetM <= 30 ? x(o.targetM) : null,
      ticks: [0.5, 1, 2, 5, 10, 20].map((m) => ({x: x(m), label: `${m} m`})),
    };
  }

  /** The trace, as an SVG polyline 300 x 80, with the limit's and the best's heights. */
  get traceChart(): {points: string; limitY: number; bestY: number | null} {
    // Tall enough for the blurriest shown, and three times the limit.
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

  /** What to say while turning the lens. */
  get turning(): {say: string; why: string; good: boolean} {
    const m = this.middle;
    const limit = this.optics.limitPx;
    if (!m) {
      return {
        say: 'Put a target in the middle of the picture.',
        why: `${this.optics.targetM !== null ? this.optics.targetM.toFixed(2) + ' m away, ' : ''}square to the camera.`,
        good: false,
      };
    }
    if (m.blurPx === null) {
      return {
        say: "Can't measure the blur.",
        why: 'Is the star lit evenly, and all in view?',
        good: false,
      };
    }
    const best = m.bestBlurPx ?? m.blurPx;
    if (this.atBest && m.blurPx <= limit) {
      return {
        say: 'In focus. Stop here.',
        why: `The best seen, within the ${limit} px allowed.`,
        good: true,
      };
    }
    if (this.sharpestItGets) {
      return {
        say: 'As sharp as it gets. Stop here.',
        why:
          `The best seen, ${best.toFixed(2)} px, is over the ${limit} px allowed, so less is ` +
          'in focus than planned. To plan for it, set Blur allowed on the Lens step to this.',
        good: true,
      };
    }
    if (m.blurPx > best * 1.15) {
      return {
        say: 'Past the best: turn back.',
        why: `The best seen is ${best.toFixed(2)} px.`,
        good: false,
      };
    }
    return {
      say: 'Turn the lens slowly, one way.',
      why: 'Watch the blur fall, bottom out, and rise. Then come back to the bottom.',
      good: false,
    };
  }

  /** The middle target is as sharp as it's been. */
  get atBest(): boolean {
    const m = this.middle;
    if (!m || m.blurPx === null) {
      return false;
    }
    return m.blurPx <= (m.bestBlurPx ?? m.blurPx) * 1.05;
  }

  /**
   * The lens has been turned through its best and back: the trace was at the best, then well
   * past it, and now it's at the best again.  So the best is as sharp as this lens gets.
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

  next(from: Step): void {
    this.done.add(from);
    const i = this.steps.findIndex((s) => s.key === from);
    this.step = this.steps[Math.min(i + 1, this.steps.length - 1)]!.key;
    this.publish();
  }

  /** Back to the first step, with nothing measured: for a new session. */
  private reset(): void {
    this.step = 'lens';
    this.done.clear();
    this.trace = [];
    for (const place of Object.keys(this.cornerBlur) as Place[]) {
      delete this.cornerBlur[place];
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

  setPrint(): void {
    void this.calibration.send({
      action: 'SET_PRINT_SCALE',
      print_a_mm: Number(this.printA),
      print_b_mm: Number(this.printB),
    });
  }

  resetBest(): void {
    this.trace = [];
    void this.calibration.send({action: 'RESET_BEST'});
  }

  recordFocus(): void {
    const m = this.middle;
    this.focusedBlur = m?.blurPx ?? null;
    this.next('focus');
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
   * After locking: still as sharp, near enough, and within the limit, unless focusing couldn't
   * get within it either.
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

  async save(): Promise<void> {
    const corner = (p: Place) => this.cornerBlur[p] ?? 0;
    if (
      await this.calibration.send({
        action: 'SAVE_FOCUS',
        focus_record: focusRecordJson({
          realtimeNs: 0,
          focusM: this.optics.focusM,
          blurLimitPx: this.optics.limitPx,
          centreBlurPx: this.focusedBlur ?? 0,
          cornerBlurPx: CORNERS.map(corner),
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

  finish(): void {
    this.reset();
    void this.calibration.send({action: 'FINISH'});
  }

  cancel(): void {
    this.reset();
    void this.calibration.send({action: 'CANCEL'});
  }

  /** Whether the lens is kept for the camera, so the range is known. */
  get lensSet(): boolean {
    return this.optics.hyperfocalM !== null;
  }

  /** Whether the measured print is the one kept for the camera. */
  get printSet(): boolean {
    const session = this.session;
    return (
      !!session &&
      Math.abs(session.printAcross * 150 - Number(this.printA)) < 0.01 &&
      Math.abs(session.printDown * 150 - Number(this.printB)) < 0.01
    );
  }

  /** When a record was kept, for people. */
  when(realtimeNs: number): string {
    return realtimeNs > 0 ? new Date(realtimeNs / 1e6).toLocaleString() : '';
  }
}
