import {Injectable, NgZone, OnDestroy} from '@angular/core';
import {ByteBuffer} from 'flatbuffers';

import {Connection} from '../../../../../aos/network/www/proxy';
import {TurboJpegDecoderStatus} from '../../../turbojpeg_decoder_status_ts_fbs/frc/vision';
import {calibrations, Calibration} from '../lib/intrinsics.js';
import {settingsOf, streamSettings, StreamSettings} from '../lib/format.js';
import {detectionDelayMs, robotFps, tagCount} from '../lib/rates.js';

/** A response from /api/latest. */
export interface Latest {
  monotonic_event_time_ns: number;
  message: unknown;
}

/**
 * Gets the latest message on a channel as JSON, or null if there isn't one or the request fails.
 * Vectors longer than `maxVectorSize` are left out.
 */
export async function latest(
  name: string,
  type: string,
  maxVectorSize = 100,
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

/**
 * Where robot_server serves the settings which were changed on the robot.
 * field_side_exposure_adjuster writes this file with its --www_file flag, and only while there are
 * any changed settings.
 */
const OWN_SETTINGS_PATH = '/camera_settings/camera_settings.json';

/** The name of the robot's node in the constants, to show the calibrations for. */
export const NODE = 'orin';

/**
 * What the robot reports about its cameras, other than their video:
 *
 * - Calibrations and default settings.  These are from the constants, fetched with /api/latest.
 * - Frame rates.  These are from each decoder's status, which is sent at 1 Hz.  They come over
 *   web_proxy's WebRTC data channels, which is how the localizer's page gets its data.
 * - Exposure and gain, which every camera shares.  This is the last value sent to a camera, or the
 *   constants' if there isn't one.  Setting them posts a CameraStreamSettings to /camera_settings,
 *   and field_side_exposure_adjuster saves it.
 * - The number of tags each camera sees, and how long its detector takes.  The latest TargetMap is
 *   fetched three times a second while `polling`.  web_proxy would send all 60 a second from each
 *   camera, which is too much of the network to use for a count.
 */
@Injectable({providedIn: 'root'})
export class Robot implements OnDestroy {
  /** The camera settings in the constants, or null until they load. */
  settings: StreamSettings | null = null;
  calibrations: Calibration[] = [];
  /** How many frames a second the robot decodes from each camera, by camera number. */
  readonly robotFps = new Map<number, number | null>();
  /** How many tags each camera's detector found in its latest frame. */
  readonly tags = new Map<number, number | null>();
  /** How long each camera's detector took on its latest frame, in ms. */
  readonly delayMs = new Map<number, number | null>();
  /** The settings last sent to the cameras.  Empty if none have been. */
  sent: StreamSettings = {};
  /** Why the last change of exposure or gain failed, or empty. */
  settingsError = '';
  /**
   * Where to download the settings which were changed on the robot, to check them in to
   * constants.json.  Null while nothing has been changed.
   */
  ownSettingsPath: string | null = null;

  private polling = true;
  private watchingSettings = false;
  private readonly settingsTimer: ReturnType<typeof setInterval>;
  private readonly tagTimer: ReturnType<typeof setInterval>;
  private constantsTimer: ReturnType<typeof setTimeout> | null = null;
  private cameras: number[] = [];

  constructor(private readonly zone: NgZone) {
    void this.loadConstants();
    this.tagTimer = setInterval(() => void this.pollTags(), 333);
    this.settingsTimer = setInterval(() => void this.pollSettings(), 1000);
    this.connectProxy();
  }

  ngOnDestroy(): void {
    clearInterval(this.tagTimer);
    clearInterval(this.settingsTimer);
    if (this.constantsTimer !== null) {
      clearTimeout(this.constantsTimer);
    }
  }

  setCameras(cameras: number[]): void {
    this.cameras = cameras;
  }

  setPolling(polling: boolean): void {
    this.polling = polling;
  }

  /**
   * Sets whether to poll the exposure and gain.  They only have to be up to date while they are
   * shown.
   */
  setWatchingSettings(watching: boolean): void {
    this.watchingSettings = watching;
    if (watching) {
      void this.pollSettings();
    }
  }

  /** The exposure every camera uses, in units of 100 us.  0 is auto. */
  get exposure(): number {
    return this.sent.exposure100us ?? this.settings?.exposure100us ?? 0;
  }

  /** The gain every camera uses, or null for the driver's default. */
  get gain(): number | null {
    return this.sent.gain ?? this.settings?.gain ?? null;
  }

  /**
   * Whether the exposure and gain are a KAYETON camera's own shutter and analog gain.  These have
   * no auto exposure, and the gain is a multiplier.
   */
  get kayeton(): boolean {
    return this.sent.kayeton ?? this.settings?.kayeton ?? false;
  }

  /**
   * Sets every camera's exposure (in units of 100 us, 0 for auto), gain, or both.  They are saved
   * on the robot, so they are kept across restarts.  An empty `change` forgets what was saved.
   */
  async setCameraSettings(change: {
    exposure100us?: number;
    gain?: number;
  }): Promise<void> {
    const message: Record<string, unknown> = {};
    const nothing =
      change.exposure100us === undefined && change.gain === undefined;
    if (this.kayeton && !nothing) {
      // A KAYETON camera uses the settings in `kayeton` in place of the general ones, so changing
      // the general ones would do nothing.
      const own: Record<string, number> = {};
      if (change.exposure100us !== undefined) {
        own['shutter_us'] = Math.round(change.exposure100us * 100);
      }
      if (change.gain !== undefined) {
        own['analog_gain'] = change.gain;
      }
      message['kayeton'] = own;
    } else {
      if (change.exposure100us !== undefined) {
        message['exposure_100us'] = Math.round(change.exposure100us);
      }
      if (change.gain !== undefined) {
        message['gain'] = Math.round(change.gain);
      }
    }
    const query = new URLSearchParams({
      name: '/camera_settings',
      type: 'frc.vision.CameraStreamSettings',
    });
    let error = '';
    try {
      const response = await fetch(`/api/send?${query}`, {
        method: 'POST',
        body: JSON.stringify(message),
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
      this.settingsError = error;
      if (!error) {
        this.sent = {...this.sent, ...change};
      }
    });
  }

  /**
   * Fetches the settings last sent to the cameras.  Every camera has the same exposure and gain,
   * so the first camera with an answer is enough.
   */
  private async pollSettings(): Promise<void> {
    if (!this.watchingSettings) {
      return;
    }
    void this.pollOwnSettings();
    const cameras = this.cameras.length > 0 ? this.cameras : [0, 1, 2, 3];
    for (const camera of cameras) {
      const sent = await latest(
        `/camera${camera}`,
        'frc.vision.CameraStreamSettings',
        0,
      );
      const settings = settingsOf(sent?.message);
      if (settings === null) {
        continue;
      }
      this.zone.run(() => (this.sent = settings));
      return;
    }
  }

  /** Checks whether there is a file of settings which were changed on the robot. */
  private async pollOwnSettings(): Promise<void> {
    let own: string | null = null;
    try {
      const response = await fetch(OWN_SETTINGS_PATH, {
        method: 'HEAD',
        cache: 'no-store',
      });
      own = response.ok ? OWN_SETTINGS_PATH : null;
    } catch {
      own = null;
    }
    this.zone.run(() => (this.ownSettingsPath = own));
  }

  /** Forgets the exposure and gain saved on the robot, which goes back to the constants'. */
  useConstantsSettings(): Promise<void> {
    return this.setCameraSettings({}).then(() => this.pollSettings());
  }

  /** Loads the constants again, for when the robot has new ones. */
  reloadConstants(): void {
    if (this.constantsTimer !== null) {
      clearTimeout(this.constantsTimer);
      this.constantsTimer = null;
    }
    void this.loadConstants();
  }

  /** Loads the constants.  Tries again every 5 seconds until the robot has them. */
  private async loadConstants(): Promise<void> {
    // There can be 14 distortion coefficients, so max_vector_size has to be at least that.
    const constants = await latest(
      '/constants',
      'frc.vision.CameraConstants',
      16,
    );
    if (!constants) {
      this.constantsTimer = setTimeout(() => void this.loadConstants(), 5000);
      return;
    }
    // Angular only redraws for changes made inside its zone.  See CameraStreams.
    this.zone.run(() => {
      this.settings = streamSettings(constants.message);
      this.calibrations = calibrations(constants.message, NODE);
    });
  }

  /** Fetches each camera's latest TargetMap, for the number of tags and the detector's time. */
  private async pollTags(): Promise<void> {
    if (!this.polling) {
      return;
    }
    await Promise.all(
      this.cameras.map(async (camera) => {
        const map = await latest(
          `/camera${camera}/gray`,
          'frc.vision.TargetMap',
          0,
        );
        this.zone.run(() => {
          this.tags.set(camera, map ? tagCount(map.message) : null);
          this.delayMs.set(camera, detectionDelayMs(map));
        });
      }),
    );
  }

  /** Subscribes to each camera's decoder status through web_proxy, to compute `robotFps`. */
  private connectProxy(): void {
    const connection = new Connection();
    connection.addConfigHandler((config) => {
      for (let i = 0; i < config.channelsLength(); ++i) {
        const channel = config.channels(i);
        const match = /^\/camera(\d+)\/gray$/.exec(channel?.name() ?? '');
        if (!match || channel?.type() !== 'frc.vision.TurboJpegDecoderStatus') {
          continue;
        }
        const camera = Number(match[1]);
        connection.addHandler(channel.name()!, channel.type()!, (data) => {
          const status = TurboJpegDecoderStatus.getRootAsTurboJpegDecoderStatus(
            new ByteBuffer(data),
          );
          const fps = robotFps(status.successfulDecodes(), status.periodNs());
          this.zone.run(() => this.robotFps.set(camera, fps));
        });
      }
    });
    connection.connect();
  }
}
