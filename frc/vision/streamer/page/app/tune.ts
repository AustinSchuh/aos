import {Component, DoCheck, EventEmitter, Input, Output} from '@angular/core';

import {
  COLOR_CHECKER,
  DEFAULT_BLACK,
  deltaEWord,
  GAIN_TARGET,
  gainOfCode,
  histogramBars,
  NOISE_FILTERS,
  parseTagIds,
  SATURATED,
  settingsJson,
  shutterText,
  stepCode,
  Tag,
  tagCast,
  tagSheetUrl,
  tagWhiteOut,
  TuningSettings,
  TuningStatus,
  WHITE_OUT,
} from '../lib/tuning.js';
import {numberOrNull, strings} from '../lib/page_state.js';
import {CalibrationSession} from './calibration';
import {CameraStreams} from './streams';

export type TuneStep =
  | 'tags'
  | 'shutter'
  | 'black'
  | 'gain'
  | 'wb'
  | 'wl'
  | 'color'
  | 'filters'
  | 'verify';

/** Steps that look at raw frames; the rest at the camera's processed ones. */
/** The step showing each of Auto's. */
const AUTO_STEPS: Record<string, TuneStep> = {
  GAIN: 'gain',
  WHITE_BALANCE: 'wb',
  WHITE_LEVEL: 'wl',
  COLOR: 'color',
};

const RAW_STEPS = new Set<TuneStep>([
  'tags',
  'shutter',
  'black',
  'gain',
  'wb',
  'wl',
  'color',
]);

/**
 * The Exposure tab: one KAYETON camera at a time, its exposure, gain, white balance, white level and
 * color, from its AprilTags (and, for color, a 24 patch chart) in raw Bayer frames.  The shutter
 * and analog gain are the robot's, shared by its cameras; the rest is the camera's own.
 * calibration_server measures and solves (a TUNING session); camera_streamer shows the camera at
 * the tune quality, with what's being tried applied.
 */
@Component({
  selector: 'tune-panel',
  templateUrl: './tune.ng.html',
})
export class TunePanel implements DoCheck {
  @Input({required: true}) cameras: number[] = [];
  /** The stream to show changed: the app picks the tune quality for the camera being tuned. */
  @Output() readonly viewChange = new EventEmitter<void>();

  readonly steps: {key: TuneStep; name: string; sub: string}[] = [
    {key: 'tags', name: 'Tags', sub: 'where it will see them'},
    {key: 'shutter', name: 'Shutter', sub: "the robot's, from blur"},
    {key: 'black', name: 'Black', sub: 'optional'},
    {key: 'gain', name: 'Analog gain', sub: "the robot's, raw"},
    {key: 'wb', name: 'White balance', sub: 'from the tags, raw'},
    {key: 'wl', name: 'White level', sub: `tag white at ${WHITE_OUT}`},
    {key: 'color', name: 'Color', sub: 'optional, from the chart'},
    {key: 'filters', name: 'Sharpen and denoise', sub: 'off by default'},
    {key: 'verify', name: 'Verify and save', sub: 'processed'},
  ];
  readonly noiseFilters = NOISE_FILTERS;
  readonly checker = COLOR_CHECKER;
  readonly whiteOut = WHITE_OUT;
  readonly defaultBlack = DEFAULT_BLACK;
  camera: number | null = null;
  step: TuneStep = 'tags';
  readonly done = new Set<TuneStep>();
  /** For moving the car: how fast, how far, the lens's focal length in pixels. */
  speedMps = 3;
  distanceM = 3;
  focalPx = 1100;
  /** The tags to print, as typed. */
  printIds = '1-4';
  private wasTuning = false;
  /** Pressed Auto here, and the step of it last shown. */
  private followingAuto = false;
  private autoShown = 'NONE';
  /** The page state shown, by CalibrationSession.pageVersion. */
  private pageShown = -1;

  constructor(
    readonly calibration: CalibrationSession,
    readonly streams: CameraStreams,
  ) {}

  ngDoCheck(): void {
    this.followAuto();
    // Starting or finishing changes what the app streams.
    const tuning = this.calibration.tuning;
    if (tuning !== this.wasTuning) {
      this.wasTuning = tuning;
      if (!tuning) {
        this.step = 'tags';
        this.done.clear();
      }
      this.viewChange.emit();
    }
    // The session's page state, when it's another page's, or a new session's.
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
      this.focalPx = numberOrNull(p['focalPx']) ?? 1100;
    }
  }

  /** Keeps where this page is with the session, for every page to show. */
  publish(): void {
    this.calibration.setPage('tune', {
      step: this.step,
      done: [...this.done],
      speedMps: Number(this.speedMps),
      distanceM: Number(this.distanceM),
      focalPx: Number(this.focalPx),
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

  finish(): void {
    void this.calibration.send({action: 'FINISH'});
  }

  cancel(): void {
    void this.calibration.send({action: 'CANCEL'});
  }

  /** Goes to `step`, with the camera raw or processed as it needs. */
  go(step: TuneStep): void {
    this.done.add(this.step);
    this.step = step;
    this.publish();
    if (step === 'verify') {
      void this.calibration.send({action: 'VERIFY'});
      return;
    }
    const raw = RAW_STEPS.has(step);
    if (this.tuning !== null && this.tuning.raw !== raw) {
      void this.calibration.send({action: 'SET_TUNING_RAW', raw});
    }
  }

  next(): void {
    const index = this.steps.findIndex((s) => s.key === this.step);
    const next = this.steps[index + 1];
    if (next) {
      this.go(next.key);
    }
  }

  get stepIndex(): number {
    return this.steps.findIndex((s) => s.key === this.step);
  }

  /** Gain, white balance, white level, and color if a chart was captured, from the tags. */
  auto(): void {
    this.followingAuto = true;
    this.autoShown = 'NONE';
    void this.calibration.send({action: 'AUTO_TUNE'});
  }

  /**
   * Shows Auto's steps as it goes, checking each off, and Verify at the end.  Only on the page
   * which pressed Auto: the others follow it, as they do every step.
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

  set(settings: Partial<TuningSettings>): void {
    void this.calibration.send({
      action: 'SET_TUNING',
      tuning: settingsJson(settings),
    });
  }

  // The robot's shutter.

  get shutterMs(): number {
    return (this.settings?.shutterUs ?? 1500) / 1000;
  }

  setShutterMs(ms: number): void {
    if (Number.isFinite(ms) && ms > 0) {
      this.set({shutterUs: ms * 1000});
    }
  }

  get blurPx(): number {
    return (
      ((this.speedMps * (this.settings?.shutterUs ?? 1500)) /
        1e6 /
        Math.max(0.1, this.distanceM)) *
      this.focalPx
    );
  }

  shutterText(us: number): string {
    return shutterText(us);
  }

  // The robot's analog gain.

  gain(code: number | null | undefined): number | null {
    return code === null || code === undefined ? null : gainOfCode(code);
  }

  stepGain(direction: 1 | -1): void {
    const code = this.settings?.analogGainCode;
    if (code !== undefined) {
      this.set({analogGainCode: stepCode(code, direction)});
    }
  }

  /** The most the gain may be: this camera's, and every other tuned camera's. */
  get gainLimit(): number | null {
    const t = this.tuning;
    if (!t) {
      return null;
    }
    const codes = [t.mostGainCode, t.robotMostGainCode].filter(
      (c): c is number => c !== null,
    );
    return codes.length === 0 ? null : Math.min(...codes.map(gainOfCode));
  }

  /** How much of the range tag white's brightest channel uses, 0 to 1. */
  get whiteUse(): number {
    return this.tuning ? Math.max(...this.tuning.whiteFraction) : 0;
  }

  get gainTarget(): number {
    return GAIN_TARGET;
  }

  /** The tags' histogram, as bars, for the SVG. */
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

  /** A histogram as an SVG polyline over 640 × 100. */
  line(bars: number[]): string {
    return bars
      .map((v, i) => `${i * 10 + 5},${(100 - v * 96).toFixed(1)}`)
      .join(' ');
  }

  /** Where a raw value sits on the histogram's 640 wide axis. */
  rawX(value: number): number {
    return (value / 1024) * 640;
  }

  get targetRaw(): number {
    const black = this.tuning?.black ?? DEFAULT_BLACK;
    return black + GAIN_TARGET * (SATURATED - black);
  }

  get saturatedRaw(): number {
    return SATURATED;
  }

  // The camera's white balance.

  get cast(): {red: number; blue: number} | null {
    const t = this.tuning;
    const tag = this.brightest;
    return t && tag ? tagCast(tag, t.black, t.settings.whiteBalance) : null;
  }

  setBalance(channel: 0 | 2, value: number): void {
    const wb = this.settings?.whiteBalance;
    if (wb && Number.isFinite(value) && value > 0) {
      const next: [number, number, number] = [wb[0], wb[1], wb[2]];
      next[channel] = value;
      this.set({whiteBalance: next});
    }
  }

  identity(): void {
    this.set({whiteBalance: [64, 64, 64]});
  }

  /** The tag whose white is brightest: what the gain and white level are set from. */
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

  // The camera's white level.

  get whiteOutNow(): number | null {
    const t = this.tuning;
    const tag = this.brightest;
    return t && tag ? tagWhiteOut(tag, t.black, t.settings) : null;
  }

  setWhiteLevel(value: number): void {
    if (Number.isFinite(value) && value > 0) {
      this.set({whiteLevel: value});
    }
  }

  // The camera's color.

  factoryMatrix(): void {
    this.set({colorMatrix: null});
  }

  get matrixRows(): number[][] | null {
    const m = this.settings?.colorMatrix;
    return m ? [m.slice(0, 3), m.slice(3, 6), m.slice(6, 9)] : null;
  }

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

  /** Tag white more than 10 from where the white level should put it. */
  whiteOff(rgb: [number, number, number]): boolean {
    return Math.abs(Math.max(...rgb) - WHITE_OUT) > 10;
  }

  // Filters.

  setNoiseFilter(value: number): void {
    this.set({noiseFilter: (value === 1 || value === 2 ? value : 0) as 0 | 1 | 2});
  }

  setSharpness(value: number): void {
    if (Number.isFinite(value)) {
      this.set({sharpness: Math.max(0, Math.min(255, Math.round(value)))});
    }
  }

  // Tags.

  /** A channel's p99.9 as a fraction of the range. */
  use(raw: number): number {
    const black = this.tuning?.black ?? DEFAULT_BLACK;
    return Math.max(0, (raw - black) / (SATURATED - black));
  }

  /** The brighter green's p99.9, as a fraction of the range. */
  greenUse(tag: Tag): number {
    return this.use(Math.max(tag.white[0].p999, tag.white[3].p999));
  }

  /** The sheets of the tags typed, to print. */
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

  get settingsLine(): string {
    const s = this.settings;
    if (!s) {
      return '';
    }
    const matrix = s.colorMatrix ? 'fitted' : 'factory';
    const nr = NOISE_FILTERS.find((n) => n.value === s.noiseFilter)?.name;
    return (
      `${shutterText(s.shutterUs)} · ${gainOfCode(s.analogGainCode).toFixed(2)}× · ` +
      `WB ${s.whiteBalance.join('/')} · white ${s.whiteLevel.toFixed(0)} · ` +
      `${matrix} matrix · denoise ${nr} · sharpen ${s.sharpness === 0 ? 'off' : s.sharpness}`
    );
  }
}
