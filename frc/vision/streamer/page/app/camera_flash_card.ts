import {Component, Input, NgZone, OnDestroy, OnInit} from '@angular/core';

import {FieldOfView, fieldOfView, imageSize} from '../lib/distortion.js';
import {
  CameraFlash,
  DetectorCalibration,
  flashMatches,
  parseCameraFlash,
  parseDetectorCalibration,
  StoredCalibration,
} from '../lib/flash.js';
import {Calibration} from '../lib/intrinsics.js';
import {Robot} from './robot';

/** How often to ask what each camera says its flash holds, in ms. */
const POLL_MS = 1000;

/**
 * How much older than its camera's status a detector's word on its calibration may be and still be
 * running: it says each second.
 */
const DETECTOR_STALE_NS = 3e9;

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
  /** What each camera's detector says it's using; null when it's not running. */
  detectors = new Map<number, DetectorCalibration | null>();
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

  /** What the detector's using, in words, with where it came from. */
  detectorText(camera: number): string {
    if (!this.detectors.has(camera)) {
      return 'not heard from';
    }
    const d = this.detectors.get(camera);
    if (!d) {
      return 'not running';
    }
    const which = `${d.cameraId || 'no id'}${
      d.date ? ', calibrated ' + d.date.toISOString().slice(0, 16).replace('T', ' ') + ' UTC' : ''
    }`;
    return d.source === 'flash'
      ? `the camera's own calibration, from its flash (${which})`
      : `the robot's constants (${which}): ${d.why}`;
  }

  private async latest(
    camera: number,
    type: string,
  ): Promise<{message: unknown; monotonic_event_time_ns?: number} | null> {
    const query = new URLSearchParams({
      name: `/camera${camera}`,
      type,
      max_vector_size: '100',
    });
    try {
      const response = await fetch(`/api/latest?${query}`);
      return response.ok
        ? ((await response.json()) as {
            message: unknown;
            monotonic_event_time_ns?: number;
          })
        : null;
    } catch {
      // Not answering: shown as not heard from.
      return null;
    }
  }

  private async poll(): Promise<void> {
    const next = new Map<number, CameraFlash>();
    const detectors = new Map<number, DetectorCalibration | null>();
    for (const camera of this.cameras) {
      const status = await this.latest(camera, 'frc.vision.CameraStatus');
      const flash = status ? parseCameraFlash(status.message) : null;
      if (flash !== null) {
        next.set(camera, flash);
      }
      const detector = await this.latest(
        camera,
        'frc.vision.DetectorCalibration',
      );
      const parsed = detector ? parseDetectorCalibration(detector.message) : null;
      if (parsed !== null) {
        // Said a while before the camera's latest status: it's stopped.
        const stale =
          status?.monotonic_event_time_ns !== undefined &&
          detector?.monotonic_event_time_ns !== undefined &&
          status.monotonic_event_time_ns - detector.monotonic_event_time_ns >
            DETECTOR_STALE_NS;
        detectors.set(camera, stale ? null : parsed);
      }
    }
    if (this.destroyed) {
      return;
    }
    // In the zone, so it shows: see CameraStreams.
    this.zone.run(() => {
      this.flashes = next;
      this.detectors = detectors;
    });
    this.timer = setTimeout(() => void this.poll(), POLL_MS);
  }
}
