import {Component, DoCheck, HostListener, NgZone, OnInit} from '@angular/core';

import {fixedWidth, sizeText, streamSizeText, tileLine} from '../lib/format.js';
import {sharedMax} from '../lib/distortion.js';
import {Stamp, parseStamp, stampLine} from '../lib/stamp.js';
import {CalibrationSession} from './calibration';
import {NODE, Robot} from './robot';
import {CameraStreams} from './streams';

type Tab =
  | 'feeds'
  | 'focus'
  | 'calibrate'
  | 'tune'
  | 'settings'
  | 'field'
  | 'starter';

/**
 * The vision page: the cameras' feeds, and their settings and calibrations; and, embedded, the
 * robot's own field map (the localizer's /field.html) and starter status (/starter.html).
 */
@Component({
  selector: 'vision-app',
  templateUrl: './app.ng.html',
})
export class App implements OnInit, DoCheck {
  tab: Tab = 'feeds';
  /** The one camera Feeds shows filling the page, or null for all of them. */
  solo: number | null = null;
  readonly node = NODE;
  /** What the page, and the robot's programs deployed with it, were built from. */
  stamp: Stamp | null = null;
  private distortionKey = '';
  private distortionMax = 0;

  constructor(
    readonly streams: CameraStreams,
    readonly robot: Robot,
    readonly calibration: CalibrationSession,
    private readonly zone: NgZone,
  ) {}

  ngOnInit(): void {
    this.updateWatching();
    void this.loadStamp();
  }

  /** stamp.json, beside the page; without it, the page just doesn't say. */
  private async loadStamp(): Promise<void> {
    try {
      const response = await fetch('/vision/stamp.json');
      if (!response.ok) {
        return;
      }
      const stamp = parseStamp(await response.json());
      // In the zone, so it shows: see CameraStreams.
      this.zone.run(() => (this.stamp = stamp));
    } catch {
      // Not there, or not JSON: nothing to show.
    }
  }

  get stampLine(): string | null {
    return this.stamp === null ? null : stampLine(this.stamp);
  }

  show(tab: Tab): void {
    this.tab = tab;
    this.updateWatching();
  }

  /** Shows `camera` alone in Feeds, at full size, or all of them again. */
  toggleSolo(camera: number): void {
    this.solo = this.solo === camera ? null : camera;
    this.updateWatching();
  }

  /**
   * Stream while the page is visible, whichever tab shows, so going back to the feeds doesn't
   * set up the connection again; only a hidden page stops it.  Poll only for the feeds.
   */
  @HostListener('document:visibilitychange')
  updateWatching(): void {
    const visible = document.visibilityState === 'visible';
    this.streams.setWatching(visible);
    this.updateView();
    this.robot.setPolling(visible && this.tab === 'feeds');
    this.robot.setWatchingSettings(visible && this.tab === 'settings');
    this.calibration.setActive(
      visible &&
        (this.tab === 'calibrate' ||
          this.tab === 'focus' ||
          this.tab === 'tune'),
    );
  }

  /**
   * Which cameras to stream, at what quality.  Checked each change detection too, since a
   * session starting or ending changes it (setView ignores no change).
   */
  private updateView(): void {
    const session = this.calibration.running
      ? (this.calibration.status?.camera ?? null)
      : null;
    if (this.tab === 'tune' && this.calibration.tuning && session !== null) {
      // The camera being tuned, alone, at the best quality: see camera_streamer.
      this.streams.setView([session], 'tune');
    } else if (
      session !== null &&
      ((this.tab === 'calibrate' &&
        !this.calibration.tuning &&
        !this.calibration.focusing) ||
        (this.tab === 'focus' && this.calibration.focusing))
    ) {
      // The camera being calibrated or focused, alone, full size: the board's
      // markers in the corners are small.
      this.streams.setView([session], 'single');
    } else if (this.tab === 'feeds' && this.solo !== null) {
      this.streams.setView([this.solo], 'single');
    } else {
      this.streams.setView(null, 'grid');
    }
  }

  ngDoCheck(): void {
    this.updateView();
  }

  /** The tab the running session belongs on. */
  get sessionTab(): Tab {
    return this.calibration.focusing
      ? 'focus'
      : this.calibration.tuning
        ? 'tune'
        : 'calibrate';
  }

  get sessionWord(): string {
    return this.calibration.focusing
      ? 'Focusing'
      : this.calibration.tuning
        ? 'Tuning'
        : 'Calibrating';
  }

  cancelCalibration(): void {
    void this.calibration.send({action: 'CANCEL'});
  }

  get connected(): boolean {
    return this.streams.status === 'connected';
  }

  get size(): string {
    return sizeText(this.robot.settings);
  }

  /** One scale for every camera's distortion map, so they can be compared. */
  get distortionScale(): number {
    const width = this.robot.settings?.imageWidth ?? null;
    const height = this.robot.settings?.imageHeight ?? null;
    const lenses = this.robot.calibrations;
    const key = JSON.stringify([
      width,
      height,
      lenses.map((c) => [c.k, c.dist]),
    ]);
    if (key !== this.distortionKey) {
      this.distortionKey = key;
      this.distortionMax = sharedMax(lenses, width, height);
    }
    return this.distortionMax;
  }

  get cameras(): number[] {
    this.robot.setCameras(this.streams.cameras);
    return this.streams.cameras;
  }

  /** The size camera_streamer sends `camera` at. */
  streamSize(camera: number): string {
    const video = this.streams.videoFor(camera);
    return streamSizeText(video.width, video.height);
  }

  line(camera: number): string {
    const video = this.streams.videoFor(camera);
    return tileLine({
      robotFps: this.robot.robotFps.get(camera) ?? null,
      drawnFps: video.rates?.fps ?? null,
      kbps: video.rates?.kbps ?? null,
      delayMs: this.robot.delayMs.get(camera) ?? null,
      tags: this.robot.tags.get(camera) ?? null,
    });
  }

  /** All the cameras' video together, in a fixed width. */
  get totalLine(): string | null {
    const total = this.totalKbps;
    return total === null ? null : `${fixedWidth(total, 5)} kbit/s`;
  }

  /** All the cameras' video together, against the link's budget. */
  get totalKbps(): number | null {
    let total = 0;
    let any = false;
    for (const camera of this.streams.cameras) {
      const kbps = this.streams.videoFor(camera).rates?.kbps;
      if (kbps !== undefined) {
        total += kbps;
        any = true;
      }
    }
    return any ? total : null;
  }
}
