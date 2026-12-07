import {Injectable, NgZone, OnDestroy} from '@angular/core';

import {
  Command,
  newSessionId,
  parseSession,
  parseStatus,
  Session,
  SessionStatus,
} from '../lib/calibration.js';
import {
  PageState,
  parsePageState,
  takeKept,
  withPart,
} from '../lib/page_state.js';

const COMMANDS = {
  name: '/calibration',
  type: 'frc.vision.calibration.Command',
};

/** How long a new capture is shown for. */
const CAPTURED_SHOWN_MS = 1500;

/** How long after a change to the page state it's sent, so a burst goes as one, in ms. */
const PAGE_SEND_MS = 150;
/**
 * How long a change sent is waited for before the robot's page state is taken over it, in ms:
 * Session goes out at most once a second.
 */
const PAGE_ECHO_MS = 2500;

/** How long without a new Status before calibration_server counts as stopped. */
const ALIVE_MS = 2500;

/**
 * The robot's calibration session: calibration_server's Status, polled with /api/latest (5 Hz
 * while the Intrinsics tab shows, 1 Hz otherwise, for the banner), and its Session, fetched when
 * Status says there's a new one.  Commands go through robot_server's /api/send, which starts and
 * stops calibration_server and the AprilTag detectors around a session.
 */
@Injectable({providedIn: 'root'})
export class CalibrationSession implements OnDestroy {
  status: SessionStatus | null = null;
  session: Session | null = null;
  /** The last command's error, from robot_server or calibration_server. */
  error = '';
  /** A command is on its way. */
  busy = false;
  /** The capture just taken, by number from 1, for a moment after it's taken; else null. */
  justCaptured: number | null = null;
  /**
   * Where the page is in the session's workflow, kept with the session so every page mirrors
   * it: each panel's part by its key.  `pageVersion` counts the times it was taken from the
   * robot, for panels to know to show it.
   */
  pageState: PageState = {v: 0};
  pageVersion = 0;
  private pageSession = '';
  /** The session the page's own changes are for. */
  private pageEditedFor = '';
  private pageTimer: ReturnType<typeof setTimeout> | null = null;
  private pageSentAt = 0;

  private active = false;
  private timer: ReturnType<typeof setTimeout> | null = null;
  private lastStatusNs = -1;
  private lastChangeMs = 0;
  private fetchedSequence = -1;
  private destroyed = false;
  private polling = false;
  private flashTimer: ReturnType<typeof setTimeout> | null = null;

  constructor(private readonly zone: NgZone) {
    void this.poll();
  }

  ngOnDestroy(): void {
    this.destroyed = true;
    if (this.timer !== null) {
      clearTimeout(this.timer);
    }
    if (this.flashTimer !== null) {
      clearTimeout(this.flashTimer);
    }
  }

  /** Whether the Intrinsics tab is showing: poll faster. */
  setActive(active: boolean): void {
    if (active !== this.active) {
      this.active = active;
      if (active) {
        if (this.timer !== null) {
          clearTimeout(this.timer);
        }
        void this.poll();
      }
    }
  }

  /** calibration_server is running, and saying so. */
  get alive(): boolean {
    return this.status !== null && Date.now() - this.lastChangeMs < ALIVE_MS;
  }

  /** A session is running: the AprilTag detectors are off. */
  get running(): boolean {
    return this.alive && this.status?.state !== 'IDLE';
  }

  private async poll(): Promise<void> {
    if (this.destroyed || this.polling) {
      return;
    }
    this.polling = true;
    if (this.timer !== null) {
      clearTimeout(this.timer);
      this.timer = null;
    }
    try {
      // Its longest vector is tuning's histogram, 192 bins.
      const status = await latest(
        '/calibration',
        'frc.vision.calibration.Status',
        256,
      );
      if (status !== null) {
        const parsed = parseStatus(status.message);
        if (status.monotonic_event_time_ns !== this.lastStatusNs) {
          this.lastStatusNs = status.monotonic_event_time_ns;
          this.lastChangeMs = Date.now();
        }
        this.zone.run(() => {
          this.noticeCapture(this.status, parsed);
          this.status = parsed;
        });
        if (
          parsed !== null &&
          this.alive &&
          parsed.sessionSequence !== this.fetchedSequence
        ) {
          const session = await latest(
            '/calibration',
            'frc.vision.calibration.Session',
            100000,
          );
          if (session !== null) {
            this.fetchedSequence = parsed.sessionSequence;
            this.zone.run(() => {
              this.session = parseSession(session.message);
              this.followPage(this.session);
            });
          }
        }
      }
    } finally {
      this.polling = false;
      if (!this.destroyed) {
        this.timer = setTimeout(
          () => void this.poll(),
          this.active || this.running ? 200 : 1000,
        );
      }
    }
  }

  /**
   * Shows a new capture for a moment: calibration_server says CAPTURED for a tenth of a second,
   * less than a poll, so a capture is noticed by the count going up.
   */
  private noticeCapture(
    last: SessionStatus | null,
    next: SessionStatus | null,
  ): void {
    if (
      last === null ||
      next === null ||
      next.sessionId !== last.sessionId ||
      next.captures <= last.captures
    ) {
      return;
    }
    this.justCaptured = next.captures;
    if (this.flashTimer !== null) {
      clearTimeout(this.flashTimer);
    }
    this.flashTimer = setTimeout(
      () => this.zone.run(() => (this.justCaptured = null)),
      CAPTURED_SHOWN_MS,
    );
  }

  /**
   * Starts a session on `camera`, stopping the AprilTag detectors: calibrating, or with `focus`,
   * focusing.
   */
  start(
    camera: number,
    options: {targetCaptures?: number; focus?: boolean; tune?: boolean} = {},
  ): Promise<boolean> {
    // A new session's Session must be fetched, whatever its sequence.
    this.fetchedSequence = -1;
    return this.send({
      action: 'START',
      session_id: newSessionId(),
      camera,
      ...(options.targetCaptures
        ? {target_captures: options.targetCaptures}
        : {}),
      ...(options.focus ? {focus: true} : {}),
      ...(options.tune ? {tune: true} : {}),
    });
  }

  /** A tuning session is running. */
  get tuning(): boolean {
    return this.running && this.status?.state === 'TUNING';
  }

  /** A focusing session is running. */
  get focusing(): boolean {
    return this.running && this.status?.state === 'FOCUSING';
  }

  /**
   * Changes `panel`'s part of the page state, here and, shortly, on the robot, for every other
   * page showing the session.
   */
  setPage(panel: string, part: unknown): void {
    if (JSON.stringify(this.pageState[panel]) === JSON.stringify(part)) {
      return;
    }
    this.pageState = withPart(this.pageState, panel, part);
    this.pageEditedFor = this.status?.sessionId ?? '';
    this.pageSentAt = Date.now();
    if (this.pageTimer === null) {
      this.pageTimer = setTimeout(() => {
        this.pageTimer = null;
        this.pageSentAt = Date.now();
        void fetch(`/api/send?${new URLSearchParams(COMMANDS)}`, {
          method: 'POST',
          body: JSON.stringify({
            action: 'SET_PAGE_STATE',
            session_id: this.status?.sessionId ?? '',
            camera: this.status?.camera ?? 0,
            page_state: JSON.stringify(this.pageState),
          } satisfies Command),
        }).catch(() => undefined);
      }, PAGE_SEND_MS);
    }
  }

  /** Takes the robot's page state, for a new session or when it's another page's change. */
  private followPage(session: Session | null): void {
    if (session === null) {
      return;
    }
    const kept = parsePageState(session.pageState);
    const sending =
      this.pageTimer !== null || Date.now() - this.pageSentAt < PAGE_ECHO_MS;
    // A new session's state, unless this page has changed it already: moved
    // on a step before the session's first Session came.
    const mine =
      session.sessionId === this.pageEditedFor &&
      !takeKept(kept, this.pageState, sending);
    if (session.sessionId !== this.pageSession && mine) {
      this.pageSession = session.sessionId;
      return;
    }
    if (
      session.sessionId !== this.pageSession ||
      takeKept(kept, this.pageState, sending)
    ) {
      this.pageSession = session.sessionId;
      this.pageState = kept;
      ++this.pageVersion;
    }
  }

  /** Sends `command` to the running session. */
  send(command: Command): Promise<boolean> {
    const full: Command = {
      session_id: this.status?.sessionId ?? '',
      camera: this.status?.camera ?? 0,
      ...command,
    };
    return this.post(full);
  }

  private async post(command: Command): Promise<boolean> {
    this.busy = true;
    this.error = '';
    const query = new URLSearchParams(COMMANDS);
    try {
      const response = await fetch(`/api/send?${query}`, {
        method: 'POST',
        body: JSON.stringify(command),
      });
      if (!response.ok) {
        const body = (await response.json().catch(() => ({}))) as {
          error?: string;
        };
        this.zone.run(
          () => (this.error = body.error ?? `HTTP ${response.status}`),
        );
        return false;
      }
      // What calibration_server made of it shows in the next Status.
      setTimeout(() => void this.poll(), 50);
      return true;
    } catch (error) {
      this.zone.run(() => (this.error = String(error)));
      return false;
    } finally {
      this.zone.run(() => (this.busy = false));
    }
  }
}

interface Latest {
  monotonic_event_time_ns: number;
  message: unknown;
}

async function latest(
  name: string,
  type: string,
  maxVectorSize: number,
): Promise<Latest | null> {
  const query = new URLSearchParams({
    name,
    type,
    max_vector_size: String(maxVectorSize),
  });
  try {
    const response = await fetch(`/api/latest?${query}`);
    return response.ok ? ((await response.json()) as Latest) : null;
  } catch {
    return null;
  }
}
