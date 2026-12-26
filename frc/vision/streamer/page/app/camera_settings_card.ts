import {Component, OnDestroy} from '@angular/core';

import {
  EXPOSURE_SLIDER_STEPS,
  exposureMsText,
  exposureSlider,
  sliderExposure,
} from '../lib/format.js';
import {Robot} from './robot';

/**
 * How long to show the exposure which was dragged to, in ms, instead of the one the robot
 * reports.  The robot takes a moment to catch up.
 */
const HOLD_MS = 2500;
/** The least time between sending exposures while dragging, in ms. */
const SEND_EVERY_MS = 150;
/** The highest analog gain a KAYETON camera's sensor can do. */
export const MOST_ANALOG_GAIN = 14.6;
/**
 * The manual exposure to start from when auto is turned off and none was set, in units of 100 us.
 * This is 10 ms.
 */
const DEFAULT_MANUAL_100US = 100;

/**
 * Sets the exposure and gain, which every camera shares.  The exposure is sent while the slider is
 * being dragged, so the video shows the change right away.  field_side_exposure_adjuster saves
 * what is sent, so it is kept across restarts.
 */
@Component({
  selector: 'camera-settings-card',
  templateUrl: './camera_settings_card.ng.html',
})
export class CameraSettingsCard implements OnDestroy {
  readonly steps = EXPOSURE_SLIDER_STEPS;
  readonly mostGain = MOST_ANALOG_GAIN;

  /**
   * The exposure which was dragged to, in units of 100 us.  It is shown until HOLD_MS after it was
   * last changed or sent.
   */
  private held: number | null = null;
  private heldAt = 0;
  /** The last manual exposure, in units of 100 us, to return to when auto is turned off. */
  private manual: number | null = null;
  private sendTimer: ReturnType<typeof setTimeout> | null = null;
  private lastSentAt = 0;

  constructor(readonly robot: Robot) {}

  ngOnDestroy(): void {
    if (this.sendTimer !== null) {
      clearTimeout(this.sendTimer);
    }
  }

  /**
   * Whether the robot's constants have loaded.  They have the settings to start from, so there is
   * nothing to show or change before then.
   */
  get known(): boolean {
    return this.robot.settings !== null;
  }

  /** The exposure to show, in units of 100 us.  0 is auto. */
  get exposure(): number {
    if (this.held !== null && Date.now() - this.heldAt < HOLD_MS) {
      return this.held;
    }
    return this.robot.exposure;
  }

  get auto(): boolean {
    return this.exposure <= 0;
  }

  /** The slider's position.  In auto, it stays at the last manual exposure. */
  get slider(): number {
    const exposure = this.exposure;
    return exposureSlider(exposure > 0 ? exposure : this.manualExposure());
  }

  get exposureText(): string {
    return this.known ? exposureMsText(this.exposure) : '–';
  }

  get gain(): number | null {
    return this.robot.gain;
  }

  /** Describes the exposure and gain in the robot's constants. */
  get defaults(): string {
    const settings = this.robot.settings;
    if (settings === null) {
      return 'loading';
    }
    const gain = settings?.gain;
    return (
      `exposure ${exposureMsText(settings?.exposure100us ?? 0)}, ` +
      `gain ${gain === undefined ? 'the driver default' : settings.kayeton ? gain.toFixed(2) + '×' : gain}`
    );
  }

  slide(event: Event): void {
    const exposure = sliderExposure(
      Number((event.target as HTMLInputElement).value),
    );
    this.manual = exposure;
    this.hold(exposure);
  }

  setAuto(event: Event): void {
    const auto = (event.target as HTMLInputElement).checked;
    this.hold(auto ? 0 : this.manualExposure());
  }

  /** Sends the gain which was typed, or puts the old one back if it isn't valid. */
  setGain(event: Event): void {
    const input = event.target as HTMLInputElement;
    const gain = Number(input.value);
    const allowed = this.robot.kayeton
      ? gain >= 1 && gain <= MOST_ANALOG_GAIN
      : Number.isInteger(gain) && gain >= 0;
    if (input.value === '' || !allowed) {
      input.value = this.gain === null ? '' : String(this.gain);
      return;
    }
    void this.robot.setCameraSettings({gain});
  }

  /** Goes back to the exposure and gain in the robot's constants. */
  useConstants(): void {
    this.held = null;
    this.manual = null;
    void this.robot.useConstantsSettings();
  }

  private manualExposure(): number {
    return (
      this.manual ??
      (this.robot.settings?.exposure100us || DEFAULT_MANUAL_100US)
    );
  }

  /**
   * Shows `exposure` right away, and sends it at most once every SEND_EVERY_MS.  If a send is
   * already waiting, it will send the newest exposure.
   */
  private hold(exposure: number): void {
    this.held = exposure;
    this.heldAt = Date.now();
    if (this.sendTimer !== null) {
      return;
    }
    const wait = Math.max(0, this.lastSentAt + SEND_EVERY_MS - Date.now());
    this.sendTimer = setTimeout(() => {
      this.sendTimer = null;
      this.lastSentAt = Date.now();
      this.heldAt = Date.now();
      void this.robot.setCameraSettings({exposure100us: this.held ?? 0});
    }, wait);
  }
}
