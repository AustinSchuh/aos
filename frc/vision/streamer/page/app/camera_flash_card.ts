import {Component, Input, NgZone, OnDestroy, OnInit} from '@angular/core';

import {FieldOfView, fieldOfView, imageSize} from '../lib/distortion.js';
import {
  CameraFlash,
  flashMatches,
  parseCameraFlash,
  StoredCalibration,
} from '../lib/flash.js';
import {Calibration} from '../lib/intrinsics.js';
import {Robot} from './robot';

/** How often to ask what each camera says its flash holds, in ms. */
const POLL_MS = 1000;

/**
 * What each KAYETON camera keeps in its own flash, as camera_reader read it back when it started
 * or last wrote it, beside whether it's the robot's calibration for that camera: to check a flash
 * took, and that a camera moved between robots brought the right calibration with it.
 */
@Component({
  selector: 'camera-flash-card',
  templateUrl: './camera_flash_card.ng.html',
})
export class CameraFlashCard implements OnInit, OnDestroy {
  @Input({required: true}) cameras: number[] = [];

  /** Each camera's, by number, once it's said. */
  flashes = new Map<number, CameraFlash>();
  private timer: ReturnType<typeof setTimeout> | null = null;
  private destroyed = false;

  constructor(
    readonly robot: Robot,
    private readonly zone: NgZone,
  ) {}

  ngOnInit(): void {
    void this.poll();
  }

  ngOnDestroy(): void {
    this.destroyed = true;
    if (this.timer !== null) {
      clearTimeout(this.timer);
    }
  }

  /** The robot's calibration for `camera`, if it has one. */
  robotCalibration(camera: number): Calibration | null {
    return this.robot.calibrations.find((c) => c.camera === camera) ?? null;
  }

  /** What `c` takes in, at the robot's image size (or as if centered). */
  fov(c: StoredCalibration): FieldOfView {
    const [w, h] = imageSize(
      c,
      this.robot.settings?.imageWidth ?? null,
      this.robot.settings?.imageHeight ?? null,
    );
    return fieldOfView(c, w, h);
  }

  matches(camera: number): boolean | null {
    const flash = this.flashes.get(camera);
    return flash ? flashMatches(flash, this.robotCalibration(camera)) : null;
  }

  private async poll(): Promise<void> {
    const next = new Map<number, CameraFlash>();
    for (const camera of this.cameras) {
      const query = new URLSearchParams({
        name: `/camera${camera}`,
        type: 'frc.vision.CameraStatus',
        max_vector_size: '100',
      });
      try {
        const response = await fetch(`/api/latest?${query}`);
        if (response.ok) {
          const latest = (await response.json()) as {message: unknown};
          const flash = parseCameraFlash(latest.message);
          if (flash !== null) {
            next.set(camera, flash);
          }
        }
      } catch {
        // Not answering: shown as not heard from.
      }
    }
    if (this.destroyed) {
      return;
    }
    // In the zone, so it shows: see CameraStreams.
    this.zone.run(() => (this.flashes = next));
    this.timer = setTimeout(() => void this.poll(), POLL_MS);
  }
}
