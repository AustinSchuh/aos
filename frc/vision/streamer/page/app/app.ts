import {Component, DoCheck, HostListener, NgZone, OnInit} from '@angular/core';

import {fixedWidth, sizeText, streamSizeText, tileLine} from '../lib/format.js';
import {sharedMax} from '../lib/distortion.js';
import {Stamp, parseStamp, stampLine} from '../lib/stamp.js';
import {CalibrationSession} from './calibration';
import {toggleHelp} from './help_box';
import {Robot} from './robot';
import {RobotSetup} from './robot_setup';
import {CameraStreams} from './streams';

type Tab =
  | 'feeds'
  | 'focus'
  | 'calibrate'
  | 'tune'
  | 'settings'
  | 'field'
  | 'starter'
  | 'logs';

/**
 * The vision page.  It has a tab for each job: the cameras' feeds, their settings, and the steps
 * to focus, tune and calibrate them.  Three more tabs embed pages the robot already serves: the
 * localizer's field map (/field.html), the starter status (/starter.html) and the robot's logs
 * (/logs.html).
 */
@Component({
  selector: 'vision-app',
  templateUrl: './app.ng.html',
})
export class App implements OnInit, DoCheck {
  tab: Tab = 'feeds';
  /** The camera which fills the Feeds tab, or null to show all of them. */
  solo: number | null = null;
  /**
   * The branch and commit this page was built from.  The robot's programs are deployed with it, so
   * they were built from the same commit.
   */
  stamp: Stamp | null = null;
  /** Whether the first tab has been chosen.  A robot with no name starts on Settings. */
  private started = false;
  /**
   * The tab which was clicked while a session was running.  The page asks whether to quit the
   * session before going there.  Null when it isn't asking.
   */
  leavingFor: Tab | null = null;
  /** Whether we've asked the robot to quit the session, and it hasn't ended yet. */
  quitting = false;
  private distortionKey = '';
  private distortionMax = 0;

  constructor(
    readonly streams: CameraStreams,
    readonly robot: Robot,
    readonly setup: RobotSetup,
    readonly calibration: CalibrationSession,
    private readonly zone: NgZone,
  ) {}

  ngOnInit(): void {
    this.updateWatching();
    void this.loadStamp();
  }

  /**
   * Loads stamp.json, which is served beside the page.  If that fails, the page doesn't show a
   * stamp.
   */
  private async loadStamp(): Promise<void> {
    try {
      const response = await fetch('/vision/stamp.json');
      if (!response.ok) {
        return;
      }
      const stamp = parseStamp(await response.json());
      // Angular only redraws for changes made inside its zone.  See CameraStreams.
      this.zone.run(() => (this.stamp = stamp));
    } catch {
      // The file is missing or isn't JSON, so there is nothing to show.
    }
  }

  get stampLine(): string | null {
    return this.stamp === null ? null : stampLine(this.stamp);
  }

  /** Shows `tab`.  If a running session locks it, asks whether to quit the session instead. */
  show(tab: Tab): void {
    this.leavingFor = null;
    if (this.locked(tab)) {
      this.leavingFor = tab;
      return;
    }
    this.started = true;
    this.tab = tab;
    this.updateWatching();
  }

  /** Each tab's name, as the page shows it. */
  readonly tabNames: Record<Tab, string> = {
    feeds: 'Feeds',
    settings: 'Settings',
    focus: 'Focus',
    tune: 'Exposure',
    calibrate: 'Intrinsics',
    field: 'Field',
    starter: 'Starter',
    logs: 'Logs',
  };

  /** What the running session is doing, and what is lost by quitting it. */
  get leaving(): {doing: string; loses: string} {
    const status = this.calibration.status;
    const camera = `camera ${status?.camera ?? ''}`;
    switch (this.sessionTab) {
      case 'focus':
        return {
          doing: `You're still focusing ${camera}.`,
          loses: 'Quitting keeps anything you saved.',
        };
      case 'tune':
        return {
          doing: `You're still tuning ${camera}.`,
          loses: status?.tuning?.saved
            ? 'Your settings are saved.'
            : "Quitting throws away the changes you haven't saved.",
        };
      default: {
        const captures = status?.captures ?? 0;
        return {
          doing: `You're still calibrating ${camera}.`,
          loses:
            captures > 0
              ? `Quitting throws away your ${captures} captures. A calibration you saved is kept.`
              : 'Nothing has been captured yet.',
        };
      }
    }
  }

  /** Quits the session.  ngDoCheck shows the tab that was asked for once the session has ended. */
  async quit(): Promise<void> {
    this.quitting = true;
    if (!(await this.calibration.send({action: 'FINISH'}))) {
      this.quitting = false;
    }
  }

  stay(): void {
    this.leavingFor = null;
  }

  /**
   * Whether a running session keeps `tab` from being shown.  The page stays on the session's own
   * tab until the session ends, even if the page is reloaded.
   */
  locked(tab: Tab): boolean {
    return this.calibration.running && tab !== this.sessionTab;
  }

  /**
   * Whether `tab` is the one shown.  No tab is shown until we know whether a session is running.
   */
  showing(tab: Tab): boolean {
    return this.calibration.checked && this.tab === tab;
  }

  @HostListener('document:keydown', ['$event'])
  onKey(event: KeyboardEvent): void {
    toggleHelp(event);
  }

  /**
   * Shows only `camera` on Feeds, at full size.  If it is already alone, shows every camera again.
   */
  toggleSolo(camera: number): void {
    this.solo = this.solo === camera ? null : camera;
    this.updateWatching();
  }

  /**
   * Starts and stops the video and the polling, based on which tab is shown and whether the page is
   * visible.
   *
   * Video keeps streaming on every tab, so that going back to Feeds doesn't have to set up the
   * connection again.  It only stops when the page is hidden.  The other data is polled more
   * often on the tabs which show it.
   */
  @HostListener('document:visibilitychange')
  updateWatching(): void {
    const visible = document.visibilityState === 'visible';
    this.streams.setWatching(visible);
    this.updateView();
    this.robot.setPolling(visible && this.tab === 'feeds');
    this.robot.setWatchingSettings(visible && this.tab === 'settings');
    this.setup.setWatching(visible && this.tab === 'settings');
    this.calibration.setActive(
      visible &&
        (this.tab === 'calibrate' ||
          this.tab === 'focus' ||
          this.tab === 'tune'),
    );
  }

  /**
   * Picks which cameras to stream, and at what quality.  This also runs on each change detection,
   * because a session starting or ending changes the answer.  setView does nothing if the view is
   * the same.
   */
  private updateView(): void {
    const session = this.calibration.running
      ? (this.calibration.status?.camera ?? null)
      : null;
    if (this.tab === 'tune' && this.calibration.tuning && session !== null) {
      // Stream only the camera being tuned, at the best quality.  See StreamQuality.
      this.streams.setView([session], 'tune');
    } else if (
      session !== null &&
      ((this.tab === 'calibrate' &&
        !this.calibration.tuning &&
        !this.calibration.focusing) ||
        (this.tab === 'focus' && this.calibration.focusing))
    ) {
      // Stream only the camera being calibrated or focused, at full size.  The board's markers are
      // small in the corners of the image, so they need the resolution.
      this.streams.setView([session], 'single');
    } else if (this.tab === 'feeds' && this.solo !== null) {
      this.streams.setView([this.solo], 'single');
    } else {
      this.streams.setView(null, 'grid');
    }
  }

  ngDoCheck(): void {
    if (!this.started && this.setup.status !== null) {
      this.started = true;
      if (this.setup.status.source === 'NONE') {
        this.show('settings');
      }
    }
    if (!this.calibration.running && this.leavingFor !== null) {
      // The session ended, either because we quit it or because another page did.
      this.quitting = false;
      this.show(this.leavingFor);
    }
    // Follow a running session to its tab.  The page isn't always there already: it may have been
    // reloaded, or another browser may have started the session.
    if (this.locked(this.tab)) {
      this.show(this.sessionTab);
    } else {
      this.updateView();
    }
  }

  /** The tab for the running session. */
  get sessionTab(): Tab {
    return this.calibration.focusing
      ? 'focus'
      : this.calibration.tuning
        ? 'tune'
        : 'calibrate';
  }

  get connected(): boolean {
    return this.streams.status === 'connected';
  }

  get size(): string {
    return sizeText(this.robot.settings);
  }

  /**
   * The largest distortion of any camera, in pixels.  Every distortion map uses it as its scale,
   * so that they can be compared.  It is only computed again when a calibration or the image size
   * changes, instead of on every change detection.
   */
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

  /** The size of the video camera_streamer sends for `camera`. */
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

  /** The bit rate of all the cameras' video together, padded to a fixed width. */
  get totalLine(): string | null {
    const total = this.totalKbps;
    return total === null ? null : `${fixedWidth(total, 5)} kbit/s`;
  }

  /**
   * The bit rate of all the cameras' video together, in kbit/s, or null if no camera has one yet.
   */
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
