import {Component, Input} from '@angular/core';

import {LensSpec, lensJson, Session} from '../lib/calibration.js';
import {
  fieldOfViewDeg,
  hyperfocalM,
  imagePitch,
  inFocus,
  Sensor,
  SENSORS,
} from '../lib/optics.js';
import {CalibrationSession} from './calibration';

/**
 * Where the lens is focused: at its hyperfocal distance, at infinity, or at a distance which was
 * typed.
 */
export type FocusChoice = 'hyperfocal' | 'infinity' | 'distance';

/**
 * The card on the Focus tab where a camera's lens and sensor are entered.  From those, how much
 * blur is allowed, and where the lens is focused, it works out the range of distances which are in
 * focus.  The Focus tab charts that range beside it.  calibration_server saves the lens for the
 * camera (SET_LENS).
 */
@Component({
  selector: 'lens-card',
  templateUrl: './lens_card.ng.html',
})
export class LensCard {
  @Input({required: true}) session!: Session;

  readonly sensors = SENSORS;
  /** The lens being edited. */
  lensForm: LensSpec | null = null;
  /**
   * The session's lens when `lensForm` was last copied from it.  Undefined before the first time.
   */
  private lensFrom: LensSpec | null | undefined = undefined;
  /**
   * The image's size when `lens` was last read.  The Session can come before the first frame, and
   * then the size isn't known yet.
   */
  private sizeFrom = '';
  /** Explains how the pixel size was worked out, if it came from a sensor. */
  pitchNote = '';
  /**
   * How the focus distance is chosen.  Use the hyperfocal distance unless there is a reason not
   * to.
   */
  focusChoice: FocusChoice = 'hyperfocal';

  constructor(readonly calibration: CalibrationSession) {}

  /** The sensor whose size is within 3% of the image's, or null if there isn't one. */
  private sensorFor(width: number, height: number): Sensor | null {
    return (
      SENSORS.find(
        (s) =>
          Math.abs(width - s.width) <= 0.03 * s.width &&
          Math.abs(height - s.height) <= 0.03 * s.height,
      ) ?? null
    );
  }

  /**
   * The lens in the editor.  It follows the session's lens, unless the user has edited it.
   *
   * There are two times this updates the editor.  One is when the session's lens changes.  The
   * editor then gets a copy of it, or an empty lens with a guess at the sensor if none is set.
   * The other is when the first frame arrives, which gives the image size needed to guess the
   * sensor.
   */
  get lens(): LensSpec | null {
    const session = this.session;
    const lens = session.lens;
    const size = `${session.imageWidth}x${session.imageHeight}`;
    const sized = size !== this.sizeFrom;
    this.sizeFrom = size;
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
    } else if (
      sized &&
      !lens &&
      this.lensForm &&
      !this.lensForm.sensor &&
      !this.lensForm.pixelPitchUm
    ) {
      // The image size is now known.  Guess the sensor from it, unless a sensor was already picked
      // or a pixel size was already typed.
      const sensor = this.sensorFor(session.imageWidth, session.imageHeight);
      if (sensor) {
        this.chooseSensor(sensor.name);
      }
    }
    return this.lensForm;
  }

  /** Picks the sensor called `name`, and works out the size of the image's pixels from it. */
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

  /**
   * The hyperfocal distance of the lens being edited, in meters, or null if the lens isn't filled
   * in.
   */
  get hyperfocal(): number | null {
    const l = this.lensForm;
    return l
      ? hyperfocalM(l.focalLengthMm, l.fNumber, l.pixelPitchUm, l.blurPx)
      : null;
  }

  /** Where the lens being edited is focused, in meters.  0 is infinity. */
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

  /** Whether every value is filled in and within a reasonable range. */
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

  /** What the lens being edited works out to, and the measurements to check it against. */
  get optics(): {
    hyperfocalM: number | null;
    inFocusM: number | null;
    inFocusFarM: number | null;
    pinholeFovDeg: number | null;
    measuredFovDeg: number | null;
    measuredDiagonalDeg: number | null;
    measuredMm: number | null;
    measuredPx: number | null;
  } {
    const l = this.lensForm;
    const session = this.session;
    const H = this.hyperfocal;
    const range = H !== null ? inFocus(H, this.focusM) : null;
    const inFocusM = range?.nearM ?? null;
    const width = session.imageWidth;
    const measuredPx = session.estimatedFocalPx ?? null;
    return {
      hyperfocalM: H,
      inFocusM,
      inFocusFarM: range && Number.isFinite(range.farM) ? range.farM : null,
      measuredFovDeg: session.estimatedFovHDeg ?? null,
      measuredDiagonalDeg: session.estimatedFovDDeg ?? null,
      // The field of view for the measured focal length, if the lens had no distortion.
      pinholeFovDeg:
        measuredPx !== null && measuredPx > 0 && width > 0
          ? fieldOfViewDeg(measuredPx, width)
          : null,
      measuredMm:
        l && measuredPx !== null && l.pixelPitchUm > 0
          ? (measuredPx * l.pixelPitchUm) / 1000
          : null,
      measuredPx,
    };
  }

  /** Whether the lens being edited matches the one saved for the camera. */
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
