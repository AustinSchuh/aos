import {Component, Input, NgZone, OnDestroy, OnInit} from '@angular/core';

import {fieldOfView, imageSize} from '../lib/distortion.js';
import {
  CameraFlash,
  DetectorCalibration,
  flashMatches,
  parseCameraFlash,
  parseDetectorCalibration,
  StoredCalibration,
} from '../lib/flash.js';
import {Calibration, REPROJECTION_WARNING_PX} from '../lib/intrinsics.js';
import {modelName} from '../lib/setup.js';
import {Robot} from './robot';
import {RobotSetup} from './robot_setup';

/** How often to poll each camera's status, in ms. */
const POLL_MS = 1000;

/**
 * A detector sends its DetectorCalibration once a second.  If its last one is this much older than
 * the camera's last status, the detector has stopped.
 */
const DETECTOR_STALE_NS = 3e9;

/** One place a camera's calibration is stored, which is one column of its table. */
interface Column {
  title: string;
  checkedIn: boolean;
  /** Whether the camera's detector is using it. */
  used: boolean;
  calibration: StoredCalibration | null;
}

/** One line of the table. */
interface Row {
  name: string;
  cells: {text: string; warn: boolean}[];
  /** Whether the columns have different values. */
  differs: boolean;
}

/** Formats two numbers with one decimal place. */
function pair(a: number, b: number): string {
  return `${a.toFixed(1)}, ${b.toFixed(1)}`;
}

/**
 * Puts two values on each line, so that the same distortion is laid out the same way in each
 * column.
 */
function pairs(values: string[]): string {
  const lines: string[] = [];
  for (let i = 0; i < values.length; i += 2) {
    lines.push(values.slice(i, i + 2).join(', '));
  }
  return lines.join('\n');
}

/** Formats a date to the minute, in UTC. */
function when(date: Date | null): string {
  return date ? date.toISOString().slice(0, 16).replace('T', ' ') : 'unknown';
}

/**
 * Shows a card for each camera with its calibrations side by side: the one which is checked in, and
 * the one in the camera's own flash.  It also shows which one the camera's detector is using.
 *
 * Use it to check that flashing a calibration worked, or that a camera which was moved between
 * robots has the right calibration.
 */
@Component({
  selector: 'camera-calibrations',
  templateUrl: './camera_calibrations.ng.html',
})
export class CameraCalibrations implements OnInit, OnDestroy {
  @Input({required: true}) cameras: number[] = [];
  /** The scale for the distortion maps, in pixels, which every camera shares. */
  @Input() distortionScale: number | null = null;

  /** What each camera reports about its flash, by camera number. */
  flashes = new Map<number, CameraFlash>();
  /**
   * Which calibration each camera's detector reports it is using, by camera number.  Null when the
   * detector isn't running.
   */
  detectors = new Map<number, DetectorCalibration | null>();
  private timer: ReturnType<typeof setTimeout> | null = null;
  private destroyed = false;

  constructor(
    readonly robot: Robot,
    readonly setup: RobotSetup,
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

  readonly byNumber = (_: number, camera: number): number => camera;
  readonly byIndex = (index: number): number => index;

  /** Every camera which is streaming, has a calibration, or is expected by robot_setup. */
  get shown(): number[] {
    const all = new Set([
      ...this.cameras,
      ...this.robot.calibrations.map((c) => c.camera),
      ...(this.setup.status?.cameras ?? []).map((c) => c.camera),
    ]);
    return [...all].sort((a, b) => a - b);
  }

  /**
   * The camera's model name, "Not connected", or empty if robot_setup hasn't reported the camera.
   */
  modelText(camera: number): string {
    const c = this.setup.status?.cameras.find((c) => c.camera === camera);
    return !c ? '' : c.connected ? modelName(c.model) : 'Not connected';
  }

  /**
   * Whether the constants have this camera's position on the robot.  Null until robot_setup
   * reports the camera.
   */
  position(camera: number): {set: boolean} | null {
    const c = this.setup.status?.cameras.find((c) => c.camera === camera);
    return c ? {set: c.hasPosition} : null;
  }

  /** The camera's calibration in the robot's constants, or null. */
  private checkedIn(camera: number): Calibration | null {
    return this.robot.calibrations.find((c) => c.camera === camera) ?? null;
  }

  /** Whether the camera is connected.  Assumed to be true until robot_setup reports the camera. */
  private connected(camera: number): boolean {
    const c = this.setup.status?.cameras.find((c) => c.camera === camera);
    return c?.connected ?? true;
  }

  /**
   * The columns of the camera's table.  There is only one for the flash if the camera has flash.
   */
  columns(camera: number): Column[] {
    const flash = this.flashes.get(camera);
    const source = this.connected(camera)
      ? this.detectors.get(camera)?.source
      : undefined;
    const columns: Column[] = [
      {
        title: 'Checked in',
        checkedIn: true,
        used: source === 'constants',
        calibration: this.checkedIn(camera),
      },
    ];
    if (flash?.hasFlash) {
      columns.push({
        title: 'In the camera',
        checkedIn: false,
        used: source === 'flash',
        calibration: flash.calibration,
      });
    }
    return columns;
  }

  /** The lines of the table.  If no column has a calibration, there is only the ID line. */
  rows(columns: Column[]): Row[] {
    const row = (
      name: string,
      text: (c: StoredCalibration) => string,
      none = '',
      warn: (c: StoredCalibration) => boolean = () => false,
    ): Row => {
      const cells = columns.map(({calibration: c}) => ({
        text: c ? text(c) : none,
        warn: c ? warn(c) : none !== '',
      }));
      return {
        name,
        cells,
        differs:
          columns.every((c) => c.calibration !== null) &&
          cells.some((cell) => cell.text !== cells[0]!.text),
      };
    };
    const first = row('ID', (c) => c.cameraId || 'none', 'No calibration');
    if (columns.every((c) => c.calibration === null)) {
      return [first];
    }
    return [
      first,
      row('Date, UTC', (c) => when(c.date)),
      row('Focal, px', (c) => pair(c.fx, c.fy)),
      row('Center, px', (c) => pair(c.cx, c.cy)),
      row('View', (c) => {
        const fov = fieldOfView(c, ...this.size(c));
        const deg = (v: number | null) =>
          v === null ? '?' : `${v.toFixed(0)}°`;
        return `${deg(fov.horizontal)} × ${deg(fov.vertical)}`;
      }),
      row(
        'Error',
        (c) =>
          c.reprojectionError === null
            ? 'unknown'
            : `${c.reprojectionError.toFixed(3)} px`,
        '',
        (c) => (c.reprojectionError ?? 0) > REPROJECTION_WARNING_PX,
      ),
      row('Model', (c) => (c.kannalaBrandt ? 'Kannala-Brandt' : 'OpenCV')),
      row(
        'Distortion',
        (c) => pairs(c.dist.map((d) => d.toFixed(4))) || 'none',
      ),
    ];
  }

  /**
   * Says which calibration the camera's detector is using, and warns if something is wrong with
   * it.  Null if the camera isn't connected.
   */
  useText(camera: number): {text: string; warn: boolean} | null {
    if (!this.connected(camera)) {
      return null;
    }
    if (this.columns(camera).every((c) => c.calibration === null)) {
      return {text: 'It finds no tags until it has a calibration.', warn: true};
    }
    const flash = this.flashes.get(camera);
    const detector = this.detectors.get(camera);
    if (!detector) {
      return {text: "Tag detection isn't running.", warn: true};
    }
    const own = flash?.calibration ?? null;
    if (detector.source === 'flash') {
      if (own && own.date?.getTime() !== detector.date?.getTime()) {
        return {
          text: 'Flashed since tag detection started. Restart to use the new one.',
          warn: true,
        };
      }
      const matches = flash
        ? flashMatches(flash, this.checkedIn(camera))
        : null;
      return matches === false
        ? {
            text: "Using the camera's own, which differs from the checked in one.",
            warn: true,
          }
        : {text: "Using the camera's own calibration.", warn: false};
    }
    return own
      ? {text: `Using the checked in calibration: ${detector.why}.`, warn: true}
      : {text: 'Using the checked in calibration.', warn: false};
  }

  /**
   * The calibration to draw the distortion map of.  This is the one in use, or the first one there
   * is.
   */
  mapped(camera: number): StoredCalibration | null {
    const columns = this.columns(camera).filter((c) => c.calibration !== null);
    return (columns.find((c) => c.used) ?? columns[0])?.calibration ?? null;
  }

  /**
   * The robot's image size.  If it isn't known, this guesses a size with the optical center in the
   * middle.
   */
  size(c: StoredCalibration): [number, number] {
    const [w, h] = imageSize(
      c,
      this.robot.settings?.imageWidth ?? null,
      this.robot.settings?.imageHeight ?? null,
    );
    return [w, h];
  }

  /** Gets the latest message of `type` on the camera's channel, or null if there isn't one. */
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
      // The robot didn't answer.  Treat that the same as having no message.
      return null;
    }
  }

  /** Fetches every camera's flash and detector status, then schedules the next poll. */
  private async poll(): Promise<void> {
    const next = new Map<number, CameraFlash>();
    const detectors = new Map<number, DetectorCalibration | null>();
    for (const camera of this.shown) {
      const status = await this.latest(camera, 'frc.vision.CameraStatus');
      const flash = status ? parseCameraFlash(status.message) : null;
      if (flash !== null) {
        // Keep the old object if nothing changed, so that Angular doesn't redraw the distortion
        // map.
        const last = this.flashes.get(camera);
        next.set(
          camera,
          JSON.stringify(last) === JSON.stringify(flash) ? last! : flash,
        );
      }
      const detector = await this.latest(
        camera,
        'frc.vision.DetectorCalibration',
      );
      const parsed = detector
        ? parseDetectorCalibration(detector.message)
        : null;
      if (parsed !== null) {
        // If this is much older than the camera's latest status, the detector has stopped.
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
    // Angular only redraws for changes made inside its zone.  See CameraStreams.
    this.zone.run(() => {
      this.flashes = next;
      this.detectors = detectors;
    });
    this.timer = setTimeout(() => void this.poll(), POLL_MS);
  }
}
