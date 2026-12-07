import {Component, Input} from '@angular/core';

import {LensSpec, lensJson, Session} from '../lib/calibration.js';
import {
  boardFill,
  fieldOfViewDeg,
  hyperfocalM,
  imagePitch,
  inFocus,
  Sensor,
  SENSORS,
} from '../lib/optics.js';
import {CalibrationSession} from './calibration';

/** Where the lens is focused, as chosen: its hyperfocal distance, infinity, or a distance. */
export type FocusChoice = 'hyperfocal' | 'infinity' | 'distance';

/**
 * A camera's lens and sensor, for the Focus and Intrinsics tabs: what it is, how much blur is
 * allowed, and where it's focused, and so the range of distances in focus.  Kept for the camera
 * by calibration_server (SET_LENS).
 */
@Component({
  selector: 'lens-card',
  templateUrl: './lens_card.ng.html',
})
export class LensCard {
  @Input({required: true}) session!: Session;

  readonly sensors = SENSORS;
  /** The lens being edited, and the session's lens it was taken from. */
  lensForm: LensSpec | null = null;
  private lensFrom: LensSpec | null | undefined = undefined;
  /** How the image's pixel size was worked out, if from a sensor. */
  pitchNote = '';
  /** Where it's focused: the hyperfocal distance unless there's a reason not to. */
  focusChoice: FocusChoice = 'hyperfocal';

  constructor(readonly calibration: CalibrationSession) {}

  /** The sensor this image's size looks like, if any. */
  private sensorFor(width: number, height: number): Sensor | null {
    return (
      SENSORS.find(
        (s) =>
          Math.abs(width - s.width) <= 0.03 * s.width &&
          Math.abs(height - s.height) <= 0.03 * s.height,
      ) ?? null
    );
  }

  /** The editor follows the session's lens, unless it's being edited. */
  get lens(): LensSpec | null {
    const session = this.session;
    const lens = session.lens;
    const changed =
      this.lensFrom === undefined ||
      JSON.stringify(lens) !== JSON.stringify(this.lensFrom);
    if (changed) {
      this.lensFrom = lens;
      if (lens) {
        this.lensForm = {...lens};
        this.pitchNote = '';
        const H = hyperfocalM(
          lens.focalLengthMm,
          lens.fNumber,
          lens.pixelPitchUm,
          lens.blurPx,
        );
        this.focusChoice = !(lens.focusM > 0)
          ? 'infinity'
          : H !== null && Math.abs(lens.focusM - H) < 0.01 * H
            ? 'hyperfocal'
            : 'distance';
      } else {
        const sensor = this.sensorFor(session.imageWidth, session.imageHeight);
        this.lensForm = {
          fNumber: 0,
          focalLengthMm: 0,
          sensor: sensor?.name ?? '',
          pixelPitchUm: 0,
          blurPx: 2,
          focusM: 0,
        };
        this.focusChoice = 'hyperfocal';
        if (sensor) {
          this.chooseSensor(sensor.name);
        }
      }
    }
    return this.lensForm;
  }

  chooseSensor(name: string): void {
    const session = this.session;
    if (!this.lensForm) {
      return;
    }
    this.lensForm.sensor = name;
    const sensor = SENSORS.find((s) => s.name === name);
    if (!sensor) {
      this.pitchNote = '';
      return;
    }
    const {pitchUm, how} = imagePitch(
      sensor,
      session.imageWidth,
      session.imageHeight,
    );
    this.lensForm.pixelPitchUm = Math.round(pitchUm * 1000) / 1000;
    this.pitchNote =
      how === 'full'
        ? `${session.imageWidth}×${session.imageHeight} is the ${name}'s whole array: its own ${sensor.pitchUm} µm pixels.`
        : how === 'scaled'
          ? `${session.imageWidth}×${session.imageHeight} is the ${name}'s ${sensor.width}×${sensor.height} scaled down, so its pixels are ${this.lensForm.pixelPitchUm} µm. If it's cropped instead, use ${sensor.pitchUm}.`
          : `${session.imageWidth}×${session.imageHeight} is a crop of the ${name}'s ${sensor.width}×${sensor.height}: its own ${sensor.pitchUm} µm pixels. If it's scaled instead, they're larger.`;
  }

  /** The hyperfocal distance of the lens being edited, meters. */
  get hyperfocal(): number | null {
    const l = this.lensForm;
    return l
      ? hyperfocalM(l.focalLengthMm, l.fNumber, l.pixelPitchUm, l.blurPx)
      : null;
  }

  /** Where the lens being edited is focused, meters, 0 for infinity, from the choice. */
  get focusM(): number {
    const H = this.hyperfocal;
    switch (this.focusChoice) {
      case 'hyperfocal':
        return H !== null ? Math.round(H * 1000) / 1000 : 0;
      case 'infinity':
        return 0;
      case 'distance':
        return this.lensForm?.focusM ?? 0;
    }
  }

  get lensValid(): boolean {
    const l = this.lensForm;
    return (
      !!l &&
      l.fNumber >= 0.5 &&
      l.fNumber <= 32 &&
      l.focalLengthMm >= 0.5 &&
      l.focalLengthMm <= 100 &&
      l.pixelPitchUm >= 0.5 &&
      l.pixelPitchUm <= 20 &&
      l.blurPx >= 0.5 &&
      l.blurPx <= 10 &&
      (this.focusChoice !== 'distance' || (l.focusM > 0 && l.focusM <= 1000))
    );
  }

  /** What the lens being edited means for a target or the board. */
  get optics(): {
    hyperfocalM: number | null;
    inFocusM: number | null;
    inFocusFarM: number | null;
    fill: number | null;
    pinholeFovDeg: number | null;
    measuredFovDeg: number | null;
    measuredDiagonalDeg: number | null;
    measuredMm: number | null;
    measuredPx: number | null;
  } {
    const l = this.lensForm;
    const session = this.session;
    const board = session.board;
    const H = this.hyperfocal;
    const range = H !== null ? inFocus(H, this.focusM) : null;
    const inFocusM = range?.nearM ?? null;
    const width = session.imageWidth;
    const measuredPx = session.estimatedFocalPx ?? null;
    return {
      hyperfocalM: H,
      inFocusM,
      inFocusFarM: range && Number.isFinite(range.farM) ? range.farM : null,
      fill:
        l && board && inFocusM && width > 0
          ? boardFill(
              l.focalLengthMm,
              l.pixelPitchUm,
              board.squaresX * board.squareLength,
              inFocusM,
              width,
            )
          : null,
      measuredFovDeg: session.estimatedFovHDeg ?? null,
      measuredDiagonalDeg: session.estimatedFovDDeg ?? null,
      pinholeFovDeg:
        l && l.focalLengthMm > 0 && l.pixelPitchUm > 0 && width > 0
          ? fieldOfViewDeg(l.focalLengthMm / (l.pixelPitchUm / 1000), width)
          : null,
      measuredMm:
        l && measuredPx !== null && l.pixelPitchUm > 0
          ? (measuredPx * l.pixelPitchUm) / 1000
          : null,
      measuredPx,
    };
  }

  /** Whether what's entered is what's kept for the camera. */
  get isSet(): boolean {
    const lens = this.session.lens;
    const form = this.lensForm;
    if (!lens || !form) {
      return false;
    }
    const near = (a: number, b: number) =>
      Math.abs(Number(a) - Number(b)) <=
      1e-3 * Math.max(1, Math.abs(Number(b)));
    return (
      lens.sensor === form.sensor &&
      near(form.fNumber, lens.fNumber) &&
      near(form.focalLengthMm, lens.focalLengthMm) &&
      near(form.pixelPitchUm, lens.pixelPitchUm) &&
      near(form.blurPx, lens.blurPx) &&
      near(this.focusM, lens.focusM)
    );
  }

  setLens(): void {
    if (this.lensForm && this.lensValid) {
      void this.calibration.send({
        action: 'SET_LENS',
        lens: lensJson({...this.lensForm, focusM: this.focusM}),
      });
    }
  }
}
