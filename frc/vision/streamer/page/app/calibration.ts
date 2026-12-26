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

/** How long to show that a capture was just taken, in ms. */
const CAPTURED_SHOWN_MS = 1500;

/**
 * How long to wait after the page state changes before sending it, in ms.  Changes made in a burst
 * then go in one message.
 */
const PAGE_SEND_MS = 150;
/**
 * How long to wait for the robot to send back a page state we sent, in ms.  Until then, our own
 * state wins over a different one with the same version.  The Session is usually sent right away,
 * but a burst of changes can delay it by a second.
 */
const PAGE_ECHO_MS = 2500;

/** How old the latest Status can be before treating calibration_server as stopped, in ms. */
const ALIVE_MS = 2500;

/**
 * The robot's calibration, focusing or tuning session.
 *
 * This polls calibration_server's Status with /api/latest.  It polls as fast as it can while
 * captures are being collected, at 5 Hz while a session is running or one of the session tabs is
 * shown, and at 1 Hz otherwise.  The slow polling finds sessions which another browser started.
 * The Session message is bigger, so it is only fetched when Status says there is a new one.
 *
 * Commands are sent with robot_server's /api/send.  robot_server starts and stops
 * calibration_server and the AprilTag detectors around a session.
 */
@Injectable({providedIn: 'root'})
export class CalibrationSession implements OnDestroy {
  status: SessionStatus | null = null;
  session: Session | null = null;
  /** The last command's error, or empty. */
  error = '';
  /** Whether a command is being sent. */
  busy = false;
  /** Whether we've asked the robot for its Status at least once, so `running` can be trusted. */
  checked = false;
  /**
   * The number of the capture which was just taken, counting from 1.  Null again after
   * CAPTURED_SHOWN_MS.
   */
  justCaptured: number | null = null;
  /**
   * Where the page is in the session's workflow, with a part for each panel.  The robot keeps it
   * with the session, so that every page shows the same thing.
   */
  pageState: PageState = {v: 0};
  /**
   * Counts how many times `pageState` was replaced by the robot's.  Panels watch it to know when
   * to update.
   */
  pageVersion = 0;
  /** The session `pageState` belongs to. */
  private pageSession = '';
  /** The session this page last changed `pageState` for. */
  private pageEditedFor = '';
  private pageTimer: ReturnType<typeof setTimeout> | null = null;
  /** When `pageState` was last changed here or sent, in ms. */
  private pageSentAt = 0;

  private active = false;
  private timer: ReturnType<typeof setTimeout> | null = null;
  /** When calibration_server sent `status`, by this browser's clock. */
  private statusSentMs = 0;
  /** The Status.session_sequence that `session` was fetched for. */
  private fetchedSequence = -1;
  private destroyed = false;
  private polling = false;
  private flashTimer: ReturnType<typeof setTimeout> | null = null;

  /** Sends a pending page state before the page is closed or reloaded, so that it isn't lost. */
  private readonly leave = () => this.sendPage(true);

  constructor(private readonly zone: NgZone) {
    window.addEventListener('pagehide', this.leave);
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
    window.removeEventListener('pagehide', this.leave);
  }

  /** Sets whether the Focus, Exposure or Intrinsics tab is showing, which makes it poll faster. */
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

  /** Whether calibration_server is running and sending Status. */
  get alive(): boolean {
    return this.status !== null && Date.now() - this.statusSentMs < ALIVE_MS;
  }

  /** Whether a session is running.  The AprilTag detectors are stopped during one. */
  get running(): boolean {
    return this.alive && this.status?.state !== 'IDLE';
  }

  /**
   * Whether captures are being collected on the tab being shown.  Someone is moving the board and
   * watching this page to see where to put it, so it has to poll as fast as it can.
   */
  private get collecting(): boolean {
    const state = this.status?.state;
    return (
      this.active &&
      (state === 'COLLECTING' || state === 'SOLVED') &&
      this.alive
    );
  }

  /** Fetches the latest Status, and the Session if it is new, then schedules the next poll. */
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
      // max_vector_size has to be at least 192, for the tuning histogram's bins.
      const status = await latest(
        '/calibration',
        'frc.vision.calibration.Status',
        256,
      );
      if (status !== null) {
        const parsed = parseStatus(status.message);
        // The robot keeps the last Status after calibration_server stops.  So use its age, or a
        // page which was just opened would show a session that is already over.
        this.statusSentMs = Date.now() - status.age_ns / 1e6;
        // Fetch the Session before showing the new Status, so that they change together.
        // Otherwise, a reloaded page would show the first step before it jumped to the current one.
        const session =
          parsed !== null &&
          Date.now() - this.statusSentMs < ALIVE_MS &&
          parsed.sessionSequence !== this.fetchedSequence
            ? await latest(
                '/calibration',
                'frc.vision.calibration.Session',
                100000,
              )
            : null;
        this.zone.run(() => {
          this.noticeCapture(this.status, parsed);
          this.status = parsed;
          if (session !== null && parsed !== null) {
            this.fetchedSequence = parsed.sessionSequence;
            this.session = parseSession(session.message);
            this.followPage(this.session);
          }
        });
      }
    } finally {
      this.polling = false;
      if (!this.checked) {
        this.zone.run(() => (this.checked = true));
      }
      if (!this.destroyed) {
        this.timer = setTimeout(
          () => void this.poll(),
          this.collecting ? 25 : this.active || this.running ? 200 : 1000,
        );
      }
    }
  }

  /**
   * Sets `justCaptured` for a moment when the number of captures goes up.  The CAPTURED verdict
   * can't be used for this.  It only lasts about a tenth of a second, so a poll can miss it.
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
   * Starts a session on `camera`, which stops the AprilTag detectors.  It is a calibration session
   * unless `focus` or `tune` is set.  `hold` starts a calibration session without taking captures,
   * until a COLLECT command.
   */
  start(
    camera: number,
    options: {
      targetCaptures?: number;
      focus?: boolean;
      tune?: boolean;
      hold?: boolean;
    } = {},
  ): Promise<boolean> {
    // Fetch the new session's Session even if its sequence number matches the last one.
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
      ...(options.hold ? {hold: true} : {}),
    });
  }

  /** Whether a tuning session is running. */
  get tuning(): boolean {
    return this.running && this.status?.state === 'TUNING';
  }

  /** Whether a focusing session is running. */
  get focusing(): boolean {
    return this.running && this.status?.state === 'FOCUSING';
  }

  /**
   * Changes `panel`'s part of the page state.  It is sent to the robot PAGE_SEND_MS later, for the
   * other pages which show this session.
   */
  setPage(panel: string, part: unknown): void {
    if (JSON.stringify(this.pageState[panel]) === JSON.stringify(part)) {
      return;
    }
    this.pageState = withPart(this.pageState, panel, part);
    this.pageEditedFor = this.status?.sessionId ?? '';
    this.pageSentAt = Date.now();
    if (this.pageTimer === null) {
      this.pageTimer = setTimeout(() => this.sendPage(), PAGE_SEND_MS);
    }
  }

  /**
   * Sends the page state if a change is waiting to be sent.  `leaving` lets the request finish
   * after the page is closed.
   */
  private sendPage(leaving = false): void {
    if (this.pageTimer === null) {
      return;
    }
    clearTimeout(this.pageTimer);
    this.pageTimer = null;
    this.pageSentAt = Date.now();
    void fetch(`/api/send?${new URLSearchParams(COMMANDS)}`, {
      method: 'POST',
      keepalive: leaving,
      body: JSON.stringify({
        action: 'SET_PAGE_STATE',
        session_id: this.status?.sessionId ?? '',
        camera: this.status?.camera ?? 0,
        page_state: JSON.stringify(this.pageState),
      } satisfies Command),
    }).catch(() => undefined);
  }

  /**
   * Decides whether to replace our page state with the one in `session`.
   *
   * There are two reasons to replace it.  Either this is a session we haven't seen before, or
   * another page changed the state, which takeKept decides.
   *
   * There is one exception for a new session.  The user can move on a step before the first
   * Session arrives.  Then our state is newer than the robot's, so we keep ours.
   */
  private followPage(session: Session | null): void {
    if (session === null) {
      return;
    }
    const kept = parsePageState(session.pageState);
    const sending =
      this.pageTimer !== null || Date.now() - this.pageSentAt < PAGE_ECHO_MS;
    // Whether our state is for this session, and is at least as new as the robot's.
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

  /** Sends `command` to the running session.  Returns whether it was accepted. */
  send(command: Command): Promise<boolean> {
    const full: Command = {
      session_id: this.status?.sessionId ?? '',
      camera: this.status?.camera ?? 0,
      ...command,
    };
    return this.post(full);
  }

  /** Posts `command` to robot_server.  Sets `error` and returns false if it fails. */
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
      // Poll soon, because the next Status has the command's result.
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
  /** How long ago it was sent, by the robot's clock. */
  age_ns: number;
  message: unknown;
}

/**
 * Gets the latest message on a channel as JSON, or null if there isn't one or the request fails.
 */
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
