import {Injectable, NgZone, OnDestroy} from '@angular/core';

import {parseSetup, SetupStatus} from '../lib/setup.js';
import {latest, Robot} from './robot';

/** How often to poll, in ms.  robot_setup reports once a second. */
const POLL_MS = 1000;

/** The robot's name and camera model as robot_setup reports them, and how to change them. */
@Injectable({providedIn: 'root'})
export class RobotSetup implements OnDestroy {
  status: SetupStatus | null = null;
  /** The name we are saving.  Null once the robot has restarted with it, or has refused it. */
  private pending: string | null = null;
  /**
   * Whether `pending` has been sent.  Any status which is fetched after that is about the new
   * name.
   */
  private sent = false;
  /** Why the last save couldn't be sent, or empty. */
  sendError = '';

  /** The monotonic event time of the last status, to skip ones we've seen. */
  private seenNs = 0;
  private watching = true;
  private readonly timer: ReturnType<typeof setInterval>;

  constructor(
    private readonly robot: Robot,
    private readonly zone: NgZone,
  ) {
    void this.poll();
    this.timer = setInterval(() => {
      if (this.watching || this.status === null) {
        void this.poll();
      }
    }, POLL_MS);
  }

  ngOnDestroy(): void {
    clearInterval(this.timer);
  }

  /** Sets whether to keep polling.  Without it, polling stops after the first status. */
  setWatching(watching: boolean): void {
    this.watching = watching;
  }

  /** Whether a save is in progress. */
  get busy(): boolean {
    return this.pending !== null || (this.status?.restarting ?? false);
  }

  /** Why the last save failed, or empty. */
  get error(): string {
    return this.sendError || (this.status?.error ?? '');
  }

  /** Saves the robot's name and camera model.  The robot then restarts its cameras. */
  async save(name: string, model: string): Promise<void> {
    this.pending = name;
    this.sent = false;
    this.sendError = '';
    const query = new URLSearchParams({
      name: '/robot_setup',
      type: 'frc.vision.RobotSetup',
    });
    let error = '';
    try {
      const response = await fetch(`/api/send?${query}`, {
        method: 'POST',
        body: JSON.stringify({robot_name: name, camera_model: model}),
      });
      if (!response.ok) {
        const body = (await response.json().catch(() => ({}))) as {
          error?: string;
        };
        error = body.error ?? `HTTP ${response.status}`;
      }
    } catch (e) {
      error = String(e);
    }
    this.zone.run(() => {
      this.sendError = error;
      if (error) {
        this.pending = null;
      } else {
        this.sent = true;
      }
    });
  }

  /** Fetches robot_setup's status, and checks whether a save has finished. */
  private async poll(): Promise<void> {
    // Read this before fetching.  A status only counts if the name was sent before we asked for
    // it.
    const afterSent = this.sent;
    const message = await latest('/robot_setup', 'frc.vision.RobotSetupStatus');
    if (message === null || message.monotonic_event_time_ns === this.seenNs) {
      return;
    }
    this.seenNs = message.monotonic_event_time_ns;
    this.zone.run(() => {
      this.status = parseSetup(message.message);
      // The save is finished once the status has the new name or an error.  Don't wait to see
      // `restarting`, because the restart can be too quick to be seen.
      if (
        this.status === null ||
        this.status.restarting ||
        this.pending === null ||
        !afterSent ||
        (this.status.name !== this.pending && !this.status.error)
      ) {
        return;
      }
      this.pending = null;
      this.robot.reloadConstants();
    });
  }
}
