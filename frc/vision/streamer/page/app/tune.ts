import {Component, DoCheck, EventEmitter, Input, Output} from '@angular/core';

import {
  BLACK_TOO_BRIGHT,
  COLOR_CHECKER,
  colorVerdict,
  DEFAULT_BLACK,
  deltaEWord,
  GAIN_TARGET,
  gainOfCode,
  gainVerdict,
  histogramBars,
  longestShutterMs,
  motionBlurPx,
  NOISE_FILTERS,
  parseTagIds,
  plainGainVerdict,
  pressCode,
  SATURATED,
  settingsJson,
  shutterText,
  srgbEncode,
  Tag,
  tagCast,
  tagSheetUrl,
  tagWhiteOut,
  TuningSettings,
  TuningStatus,
  Verdict,
  WHITE_OUT,
} from '../lib/tuning.js';
import {numberOrNull, strings} from '../lib/page_state.js';
import {CalibrationSession} from './calibration';
import {CameraStreams} from './streams';

export type TuneStep =
  | 'tags'
  | 'shutter'
  | 'gain'
  | 'black'
  | 'wb'
  | 'color'
  | 'wl'
  | 'filters'
  | 'verify';

/** The step to show for each AutoStep in the robot's status. */
const AUTO_STEPS: Record<string, TuneStep> = {
  GAIN: 'gain',
  WHITE_BALANCE: 'wb',
  COLOR: 'color',
  WHITE_LEVEL: 'wl',
};

/** The most a moving tag may smear while the shutter is open, in pixels. */
const SMEAR_OK_PX = 2;

/**
 * How far the red and blue of a tag's white may be from its green and still count as neutral, as a
 * fraction.
 */
const NEUTRAL = 0.02;

/**
 * How long after changing the gain to wait before showing a verdict, in ms.  The robot has to
 * measure the tags again at the new gain first.  See kSettle in tuning_session.cc.
 */
const GAIN_SETTLES_MS = 1500;

/**
 * How long to show that the robot is looking for a chart, in ms.  It looks for 5 seconds, and its
 * status takes a moment to arrive.
 */
const CHART_SEARCH_MS = 6000;

/** The focal length to assume when nothing better is known, in pixels. */
const USUAL_FOCAL_PX = 1100;

/** The width of an AprilTag's black border in meters, which is 6.5 inches, and in modules. */
const TAG_M = 0.1651;
const TAG_MODULES = 8;

/** How many frames Verify measures.  This has to match kVerifyFrames in tuning_session.cc. */
const VERIFY_FRAMES = 200;

/**
 * The steps which Next skips.  The usual black level is right, and a bad measurement would make it
 * worse.  The list of steps can still open them.
 */
const NEXT_SKIPS = new Set<TuneStep>(['black']);

/** The steps which need raw frames from the camera.  The others use its processed frames. */
const RAW_STEPS = new Set<TuneStep>([
  'tags',
  'shutter',
  'gain',
  'black',
  'wb',
  'color',
  'wl',
]);

/**
 * The Exposure tab, which sets up one camera's picture from the AprilTags it sees.
 *
 * A camera which only has a shutter and a gain gets steps for those two.  They are measured in its
 * normal pictures.
 *
 * A KAYETON camera also gets steps for its black level, white balance, color, white level and
 * filters.  These are measured in raw Bayer frames, and color also needs a 24 patch chart.  The
 * shutter and analog gain are shared by all of the robot's cameras.  The rest is saved for each
 * camera.
 *
 * calibration_server measures and solves in a TUNING session.  camera_streamer shows the camera
 * with the settings being tried, at the 'tune' quality.
 */
@Component({
  selector: 'tune-panel',
  templateUrl: './tune.ng.html',
})
export class TunePanel implements DoCheck {
  @Input({required: true}) cameras: number[] = [];
  /**
   * Sent when a session starts or ends, so that the app can change which cameras are streamed and
   * how.
   */
  @Output() readonly viewChange = new EventEmitter<void>();

  /** Every step, in the order light goes through the camera.  isp_strip.ts draws the same order. */
  private readonly allSteps: {key: TuneStep; name: string; sub: string}[] = [
    {key: 'tags', name: 'Tags', sub: ''},
    {key: 'shutter', name: 'Shutter', sub: ''},
    {key: 'gain', name: 'Analog gain', sub: ''},
    {key: 'black', name: 'Black level', sub: 'advanced'},
    {key: 'wb', name: 'White balance', sub: ''},
    {key: 'color', name: 'Color', sub: 'optional'},
    {key: 'wl', name: 'White level', sub: ''},
    {key: 'filters', name: 'Sharpen and denoise', sub: ''},
    {key: 'verify', name: 'Verify', sub: ''},
  ];
  /** The steps for a camera with only a shutter and a gain. */
  private readonly plainSteps = this.allSteps
    .filter((s) => ['tags', 'shutter', 'gain', 'verify'].includes(s.key))
    .map((s) => (s.key === 'gain' ? {...s, name: 'Gain'} : s));
  get steps(): {key: TuneStep; name: string; sub: string}[] {
    return this.plain ? this.plainSteps : this.allSteps;
  }
  /**
   * How much a tag may smear while the shutter is open, in pixels, and still have sharp corners.
   */
  readonly smearOkPx = SMEAR_OK_PX;
  readonly noiseFilters = NOISE_FILTERS;
  readonly checker = COLOR_CHECKER;
  readonly whiteOut = WHITE_OUT;
  readonly defaultBlack = DEFAULT_BLACK;
  /** The camera picked to tune, or null to use the first one. */
  camera: number | null = null;
  step: TuneStep = 'tags';
  /** The steps which have been visited. */
  readonly done = new Set<TuneStep>();
  /**
   * The inputs for working out the longest shutter: the robot's speed in m/s, and the distance to a
   * tag in meters.
   */
  speedMps = 3;
  distanceM = 3;
  /**
   * An index for each copy of the tag in the picture of the smear.  The copies are drawn over each
   * other.
   */
  readonly smearCopies = Array.from({length: 24}, (_, k) => k);
  /**
   * When the gain was last changed on this page, and when it last asked for a chart, in ms.  0 for
   * never.
   */
  private gainChangedAt = 0;
  private chartAskedAt = 0;
  /** The IDs of the tags to print, as typed, such as "1-4". */
  printIds = '1-4';
  private wasTuning = false;
  /** Whether Auto was pressed on this page, and the last AutoStep it showed. */
  private followingAuto = false;
  private autoShown = 'NONE';
  /** The CalibrationSession.pageVersion we last showed. */
  private pageShown = -1;

  constructor(
    readonly calibration: CalibrationSession,
    readonly streams: CameraStreams,
  ) {}

  /** Follows what the session does: Auto's steps, starting and ending, and its page state. */
  ngDoCheck(): void {
    this.followAuto();
    // Start over when a session ends, and tell the app when one starts or ends.
    const tuning = this.calibration.tuning;
    if (tuning !== this.wasTuning) {
      this.wasTuning = tuning;
      if (!tuning) {
        this.step = 'tags';
        this.done.clear();
        this.gainChangedAt = 0;
        this.chartAskedAt = 0;
      }
      this.viewChange.emit();
    }
    // Show the session's page state when it changes, either because another page changed it or
    // because a new session started.
    if (this.calibration.pageVersion !== this.pageShown) {
      this.pageShown = this.calibration.pageVersion;
      const part = this.calibration.pageState['tune'];
      const p = (
        typeof part === 'object' && part !== null ? part : {}
      ) as Record<string, unknown>;
      const known = (s: unknown): s is TuneStep =>
        this.steps.some((step) => step.key === s);
      this.step = known(p['step']) ? p['step'] : 'tags';
      this.done.clear();
      for (const s of strings(p['done'])) {
        if (known(s)) this.done.add(s);
      }
      this.speedMps = numberOrNull(p['speedMps']) ?? 3;
      this.distanceM = numberOrNull(p['distanceM']) ?? 3;
    }
  }

  /**
   * Sends the current step and what was entered to the session, so that every page shows the same.
   */
  publish(): void {
    this.calibration.setPage('tune', {
      step: this.step,
      done: [...this.done],
      speedMps: Number(this.speedMps),
      distanceM: Number(this.distanceM),
    });
  }

  get running(): boolean {
    return this.calibration.tuning;
  }

  get cameraChoice(): number | null {
    return this.camera ?? this.cameras[0] ?? null;
  }

  get tuning(): TuningStatus | null {
    return this.calibration.status?.tuning ?? null;
  }

  /** Whether the camera only has a shutter and a gain, like a ThriftyCam. */
  get plain(): boolean {
    return this.tuning?.plain ?? false;
  }

  get settings(): TuningSettings | null {
    return this.tuning?.settings ?? null;
  }

  stream(camera: number): MediaStream | null {
    return this.streams.videoFor(camera).stream;
  }

  stoppedMs(camera: number): number {
    return this.streams.videoFor(camera).stoppedMs;
  }

  async start(): Promise<void> {
    const camera = this.cameraChoice;
    if (camera === null) {
      return;
    }
    this.step = 'tags';
    this.done.clear();
    await this.calibration.start(camera, {tune: true});
  }

  /** Ends the session.  The camera goes back to its saved settings. */
  end(): void {
    void this.calibration.send({action: 'FINISH'});
  }

  /**
   * Goes to `step`, and marks the current one as done.  Switches the camera to raw or processed
   * frames if the step needs it.
   */
  go(step: TuneStep): void {
    this.done.add(this.step);
    this.step = step;
    this.publish();
    if (step === 'verify') {
      void this.calibration.send({action: 'VERIFY'});
      return;
    }
    const raw = RAW_STEPS.has(step);
    if (this.tuning !== null && !this.plain && this.tuning.raw !== raw) {
      void this.calibration.send({action: 'SET_TUNING_RAW', raw});
    }
  }

  /** The step which Next goes to, or undefined on the last step. */
  get nextStep(): {key: TuneStep; name: string} | undefined {
    const index = this.steps.findIndex((s) => s.key === this.step);
    return this.steps.slice(index + 1).find((s) => !NEXT_SKIPS.has(s.key));
  }

  next(): void {
    const next = this.nextStep;
    if (next) {
      this.go(next.key);
    }
  }

  /**
   * Sets everything it can from the tags: gain, white balance, white level, and color if a chart
   * was captured.  For a camera with only a shutter and a gain, this is just the gain.
   */
  auto(): void {
    if (this.plain) {
      this.go('gain');
      this.solveGain();
      return;
    }
    this.followingAuto = true;
    this.autoShown = 'NONE';
    void this.calibration.send({action: 'AUTO_TUNE'});
  }

  /**
   * Shows each step as Auto works on it, and then Verify at the end.  Only the page where Auto was
   * pressed does this.  Going to a step changes the session's page state, and the other pages
   * follow that.
   */
  private followAuto(): void {
    const step = this.tuning?.autoStep ?? 'NONE';
    if (!this.followingAuto || step === this.autoShown) {
      return;
    }
    this.autoShown = step;
    if (step === 'NONE') {
      this.followingAuto = false;
      this.go('verify');
      return;
    }
    const key = AUTO_STEPS[step];
    if (key !== undefined && key !== this.step) {
      this.go(key);
    }
  }

  action(action: string): void {
    void this.calibration.send({action});
  }

  /** Tries `settings` on the camera.  Settings which are left out don't change. */
  set(settings: Partial<TuningSettings>): void {
    void this.calibration.send({
      action: 'SET_TUNING',
      tuning: settingsJson(settings),
    });
  }

  // The shutter, which all of the robot's cameras share.

  get shutterMs(): number {
    return (this.settings?.shutterUs ?? 1500) / 1000;
  }

  setShutterMs(ms: number): void {
    if (Number.isFinite(ms) && ms > 0) {
      this.set({shutterUs: ms * 1000});
    }
  }

  /**
   * The lens's focal length in pixels, and where it came from.  This is from the camera's
   * calibration if it has one, or else the lens entered on the Focus tab, or else a typical value.
   */
  get focal(): {px: number; from: string} {
    const status = this.calibration.status;
    const session = this.calibration.session;
    if (session && session.sessionId === status?.sessionId) {
      if (session.current && session.current.fx > 0) {
        return {px: session.current.fx, from: "from this camera's calibration"};
      }
      const lens = session.lens;
      if (lens && lens.focalLengthMm > 0 && lens.pixelPitchUm > 0) {
        return {
          px: (1000 * lens.focalLengthMm) / lens.pixelPitchUm,
          from: 'from the Focus tab',
        };
      }
    }
    return {
      px: USUAL_FOCAL_PX,
      from: "a typical one. Enter this camera's lens on the Focus tab",
    };
  }

  /** How far a tag smears with the current shutter, in pixels. */
  get blurPx(): number {
    return motionBlurPx(
      Number(this.speedMps),
      Math.max(0.1, Number(this.distanceM)),
      this.settings?.shutterUs ?? 1500,
      this.focal.px,
    );
  }

  /** The longest shutter which keeps the smear within SMEAR_OK_PX, in ms.  Null if none does. */
  get longestShutterMs(): number | null {
    return longestShutterMs(
      Number(this.speedMps),
      Number(this.distanceM),
      this.focal.px,
      SMEAR_OK_PX,
    );
  }

  /**
   * The smear in modules of the tag, for drawing it.  Limited to 8, the width of the tag's black
   * border.
   */
  get smearModules(): number {
    const tagPx =
      (this.focal.px * TAG_M) / Math.max(0.1, Number(this.distanceM));
    return Math.min(8, this.blurPx / (tagPx / TAG_MODULES));
  }

  shutterText(us: number): string {
    return shutterText(us);
  }

  // The analog gain, which all of the robot's cameras share.

  /** Converts a gain register code to a multiplier. */
  gain(code: number | null | undefined): number | null {
    return code === null || code === undefined ? null : gainOfCode(code);
  }

  stepGain(direction: 1 | -1): void {
    const code = this.settings?.analogGainCode;
    if (code !== undefined) {
      this.gainChangedAt = Date.now();
      this.set({analogGainCode: pressCode(code, direction)});
    }
  }

  /**
   * The function which sets this step from the tags in view.  Null if the step can't be set from
   * tags.
   */
  get fromTags(): (() => void) | null {
    switch (this.step) {
      case 'gain':
        return this.setGain;
      case 'wb':
        return this.setWhiteBalance;
      case 'wl':
        return this.setWhiteLevelByTags;
      default:
        return null;
    }
  }
  private readonly setGain = () => this.solveGain();
  private readonly setWhiteBalance = () => this.action('SOLVE_WHITE_BALANCE');
  private readonly setWhiteLevelByTags = () => this.action('SOLVE_WHITE_LEVEL');

  solveGain(): void {
    this.gainChangedAt = Date.now();
    this.action('SOLVE_GAIN');
  }

  // The gain of a camera which only has a shutter and a gain, in the camera's own units.

  setPlainGain(value: number): void {
    if (Number.isFinite(value)) {
      this.gainChangedAt = Date.now();
      this.set({gain: value});
    }
  }

  /** The white of the brightest tag in view, from 0 to 255.  Null if there are no tags. */
  get plainWhite(): number | null {
    const tags = this.tuning?.tags ?? [];
    return tags.length === 0
      ? null
      : Math.max(...tags.map((tag) => tag.white[0].mean));
  }

  /** Whether that gain is good, and what to do about it. */
  get plainGainState(): Verdict {
    const t = this.tuning;
    return plainGainVerdict(
      this.plainWhite,
      Date.now() - this.gainChangedAt < GAIN_SETTLES_MS,
      t !== null && t.settings.gain >= t.gainMax,
    );
  }

  /** Whether the gain is at the sensor's maximum. */
  get gainAtMost(): boolean {
    const code = this.settings?.analogGainCode ?? 0;
    return pressCode(code, 1) === code;
  }

  /** Whether the analog gain is good, and what to do about it. */
  get gainState(): Verdict {
    const t = this.tuning;
    const robots = t?.robotMostGainCode ?? null;
    return gainVerdict(
      t?.tags.length ?? 0,
      this.whiteUse,
      Date.now() - this.gainChangedAt < GAIN_SETTLES_MS,
      this.gainAtMost,
      t !== null &&
        robots !== null &&
        gainOfCode(t.settings.analogGainCode) >= gainOfCode(robots),
    );
  }

  /** How much of the sensor's range the tags' white uses in its brightest channel, from 0 to 1. */
  get whiteUse(): number {
    return this.tuning ? Math.max(...this.tuning.whiteFraction) : 0;
  }

  get gainTarget(): number {
    return GAIN_TARGET;
  }

  /**
   * The histograms of the tags' white margins and black borders, as bar heights.  All three
   * channels have the same scale.
   */
  get bars(): {red: number[]; green: number[]; blue: number[]} | null {
    const h = this.tuning?.histogram;
    if (!h) {
      return null;
    }
    const tallest = Math.max(1, ...h.red, ...h.green, ...h.blue);
    return {
      red: histogramBars(h.red, tallest),
      green: histogramBars(h.green, tallest),
      blue: histogramBars(h.blue, tallest),
    };
  }

  /** Returns a histogram as the points of an SVG polyline, in a 640 × 100 box. */
  line(bars: number[]): string {
    return bars
      .map((v, i) => `${i * 10 + 5},${(100 - v * 96).toFixed(1)}`)
      .join(' ');
  }

  /** Returns where a 10 bit raw value is along the histogram's axis, which is 640 wide. */
  rawX(value: number): number {
    return (value / 1024) * 640;
  }

  /** The raw value which tags' white should reach. */
  get targetRaw(): number {
    const black = this.tuning?.black ?? DEFAULT_BLACK;
    return black + GAIN_TARGET * (SATURATED - black);
  }

  get saturatedRaw(): number {
    return SATURATED;
  }

  // The white balance, which each camera has its own of.

  /** The red and blue of the brightest tag's white, divided by its green, after white balance. */
  get cast(): {red: number; blue: number} | null {
    const t = this.tuning;
    const tag = this.brightest;
    return t && tag ? tagCast(tag, t.black, t.settings.whiteBalance) : null;
  }

  /** Whether the tag's white has as much red and blue as green, within NEUTRAL. */
  get neutral(): boolean {
    const c = this.cast;
    return (
      c !== null &&
      Math.abs(c.red - 1) <= NEUTRAL &&
      Math.abs(c.blue - 1) <= NEUTRAL
    );
  }

  /**
   * The color of the tag's white after white balance, scaled to full brightness so that it's easy
   * to see.
   */
  get castColor(): string {
    const c = this.cast;
    if (!c) {
      return 'transparent';
    }
    const most = Math.max(c.red, 1, c.blue);
    const channel = (v: number) => Math.round(255 * srgbEncode(v / most));
    return `rgb(${channel(c.red)}, ${channel(1)}, ${channel(c.blue)})`;
  }

  /** Sets the white balance of red (0) or blue (2). */
  setBalance(channel: 0 | 2, value: number): void {
    const wb = this.settings?.whiteBalance;
    if (wb && Number.isFinite(value) && value > 0) {
      const next: [number, number, number] = [wb[0], wb[1], wb[2]];
      next[channel] = value;
      this.set({whiteBalance: next});
    }
  }

  /** Turns white balance off.  64 is a gain of 1. */
  identity(): void {
    this.set({whiteBalance: [64, 64, 64]});
  }

  /** The tag with the brightest white, which the gain and white level are set from. */
  get brightest(): Tag | null {
    const t = this.tuning;
    if (!t || t.tags.length === 0) {
      return null;
    }
    return t.tags.reduce((a, b) =>
      Math.max(b.white[0].p999, b.white[1].p999, b.white[2].p999) >
      Math.max(a.white[0].p999, a.white[1].p999, a.white[2].p999)
        ? b
        : a,
    );
  }

  // The white level, which each camera has its own of.

  /** How bright the tag's white is in the finished picture now, from 0 to 255. */
  get whiteOutNow(): number | null {
    const t = this.tuning;
    const tag = this.brightest;
    return t && tag ? tagWhiteOut(tag, t.black, t.settings) : null;
  }

  /** Whether that is within 10 of WHITE_OUT, where it should be. */
  get whiteLevelOk(): boolean {
    const now = this.whiteOutNow;
    return now !== null && Math.abs(now - WHITE_OUT) <= 10;
  }

  /** Returns where a value from 0 to 255 is along the white level's ramp, which is 300 wide. */
  rampX(value: number): number {
    return (Math.max(0, Math.min(255, value)) / 255) * 300;
  }

  /**
   * Rounds a value for a number input.  Angular's number pipe puts commas between the thousands,
   * and a number input doesn't accept those.
   */
  whole(value: number): number {
    return Math.round(value);
  }

  setWhiteLevel(value: number): void {
    if (Number.isFinite(value) && value > 0) {
      this.set({whiteLevel: value});
    }
  }

  // The black level.

  /** Whether the black level was measured, but is so high that light was probably getting in. */
  get blackTooBright(): boolean {
    const t = this.tuning;
    return t !== null && t.blackMeasured && t.black > BLACK_TOO_BRIGHT;
  }

  // The color correction, which each camera has its own of.

  /** Asks the robot to look for the color chart. */
  captureChart(): void {
    // Forget the last chart first, so that `chartCaptured` changes when the chart is found again.
    this.chartAskedAt = Date.now();
    void this.calibration
      .send({action: 'FORGET_CHART'})
      .then(() => this.calibration.send({action: 'CAPTURE_CHART'}));
  }

  forgetChart(): void {
    this.chartAskedAt = 0;
    this.action('FORGET_CHART');
  }

  /** Whether the robot is still looking for the chart. */
  get lookingForChart(): boolean {
    return (
      this.tuning?.chartCaptured === false &&
      Date.now() - this.chartAskedAt < CHART_SEARCH_MS
    );
  }

  /** How good the colors are, and what to do about it. */
  get colorState(): Verdict {
    const looking = this.lookingForChart;
    return colorVerdict(
      looking,
      !looking && this.chartAskedAt > 0 && this.tuning?.chartCaptured === false,
      this.meanDeltaE,
      this.settings?.colorMatrix != null,
    );
  }

  /** Goes back to the camera's factory color matrix. */
  factoryMatrix(): void {
    this.set({colorMatrix: null});
  }

  /** The 3x3 color matrix by rows.  Null for the factory one. */
  get matrixRows(): number[][] | null {
    const m = this.settings?.colorMatrix;
    return m ? [m.slice(0, 3), m.slice(3, 6), m.slice(6, 9)] : null;
  }

  /** The average color error (ΔE) over the chart's patches.  Null without a chart. */
  get meanDeltaE(): number | null {
    const e = this.tuning?.chartError ?? [];
    return e.length === 0 ? null : e.reduce((a, b) => a + b, 0) / e.length;
  }

  deltaEWord(deltaE: number): string {
    return deltaEWord(deltaE);
  }

  rgb(c: [number, number, number]): string {
    return `rgb(${c[0]}, ${c[1]}, ${c[2]})`;
  }

  /** Whether a tag's white is more than 10 from WHITE_OUT, where it should be. */
  whiteOff(rgb: [number, number, number]): boolean {
    return Math.abs(Math.max(...rgb) - WHITE_OUT) > 10;
  }

  // Sharpening and noise reduction.

  get filtersOff(): boolean {
    const s = this.settings;
    return s !== null && s.noiseFilter === 0 && s.sharpness === 0;
  }

  get noiseName(): string {
    const s = this.settings;
    return NOISE_FILTERS.find((n) => n.value === s?.noiseFilter)?.name ?? '';
  }

  setNoiseFilter(value: number): void {
    this.set({
      noiseFilter: (value === 1 || value === 2 ? value : 0) as 0 | 1 | 2,
    });
  }

  setSharpness(value: number): void {
    if (Number.isFinite(value)) {
      this.set({sharpness: Math.max(0, Math.min(255, Math.round(value)))});
    }
  }

  // The tags in view, and Verify.

  /** Converts a raw value to a fraction of the sensor's range above black. */
  use(raw: number): number {
    const black = this.tuning?.black ?? DEFAULT_BLACK;
    return Math.max(0, (raw - black) / (SATURATED - black));
  }

  /**
   * How much of the sensor's range a tag's white uses in its brightest channel, from its 99.9th
   * percentile.
   */
  whiteOf(tag: Tag): number {
    return this.use(Math.max(...tag.white.map((w) => w.p999)));
  }

  /** Whether Verify is still measuring. */
  get measuring(): boolean {
    return (this.tuning?.verify?.frames ?? 0) < VERIFY_FRAMES;
  }

  /** How far along Verify is, from 0 to 1. */
  get verifyDone(): number {
    return Math.min(1, (this.tuning?.verify?.frames ?? 0) / VERIFY_FRAMES);
  }

  /** The sheets to print for the tag IDs which were typed. */
  get printSheets(): {id: number; url: string; file: string}[] {
    return parseTagIds(this.printIds).map((id) => {
      const url = tagSheetUrl(id);
      return {id, url, file: url.slice(url.lastIndexOf('/') + 1)};
    });
  }

  trackTag(_index: number, tag: Tag): number {
    return tag.id;
  }

  save(): void {
    void this.calibration.send({action: 'SAVE_TUNING'});
  }
}
