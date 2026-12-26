// Frame rates and bit rates, computed from successive samples of counters.

/** The counters that the rates use, from the `inbound-rtp` WebRTC stats of one video track. */
export interface InboundSample {
  /** When it was sampled, in ms. */
  timestampMs: number;
  framesDecoded: number;
  bytesReceived: number;
  frameWidth: number | null;
  frameHeight: number | null;
}

export interface StreamRates {
  fps: number;
  kbps: number;
}

/**
 * Returns the rates between two samples.  Returns null if no time passed between them, or if they
 * are from different tracks.
 */
export function streamRates(
  previous: InboundSample,
  next: InboundSample,
): StreamRates | null {
  const seconds = (next.timestampMs - previous.timestampMs) / 1000;
  const frames = next.framesDecoded - previous.framesDecoded;
  const bytes = next.bytesReceived - previous.bytesReceived;
  // A new track's counters start again from 0, so they go backwards.
  if (!(seconds > 0) || frames < 0 || bytes < 0) {
    return null;
  }
  return {fps: frames / seconds, kbps: (bytes * 8) / 1000 / seconds};
}

/**
 * Computes a track's rates over about the last `windowMs`, from samples taken more often than that.
 *
 * This lets the page update often without the jitter of a short window.  At 30 fps, one frame more
 * or less in 0.4 s is 8%.
 */
export class RateWindow {
  private samples: InboundSample[] = [];

  constructor(private readonly windowMs = 1000) {}

  /**
   * Adds a sample.  Returns the rates from the start of the window to this sample, or null if it's
   * the track's first.
   */
  add(sample: InboundSample): StreamRates | null {
    const newest = this.samples[this.samples.length - 1];
    if (
      newest &&
      (sample.framesDecoded < newest.framesDecoded ||
        sample.bytesReceived < newest.bytesReceived)
    ) {
      // This is a new track, because its counters started again.
      this.samples = [];
    }
    this.samples.push(sample);
    // Drop samples until the first one is the newest that's at least windowMs old.  That's the
    // start of the window.
    while (
      this.samples.length > 2 &&
      sample.timestampMs - this.samples[1]!.timestampMs >= this.windowMs
    ) {
      this.samples.shift();
    }
    return this.samples.length < 2
      ? null
      : streamRates(this.samples[0]!, sample);
  }
}

/**
 * Measures how long a track has gone without a new frame, from samples of its `framesDecoded`.
 *
 * camera_streamer has nothing to send when a camera is unplugged, or when its camera_reader stops.
 * The video then keeps showing its last frame, as if nothing happened.
 */
export class FrameWatch {
  private decoded: number | null = null;
  private lastFrameMs = 0;

  /**
   * Adds a sample.  Returns how long it's been since the last new frame, in ms.  That's 0 while
   * they are coming.
   */
  add(framesDecoded: number, timestampMs: number): number {
    // Any change means there was a new frame.  If the count went down, it's from a new track.
    if (framesDecoded !== this.decoded) {
      this.decoded = framesDecoded;
      this.lastFrameMs = timestampMs;
      return 0;
    }
    return Math.max(0, timestampMs - this.lastFrameMs);
  }
}

/**
 * Returns the frame rate that the robot decodes a camera at.  These are from its decoder's
 * TurboJpegDecoderStatus: how many frames it decoded, and how long that took.
 */
export function robotFps(successfulDecodes: number, periodNs: bigint): number {
  return successfulDecodes / (Number(periodNs) / 1e9);
}

/**
 * Returns how long the detector took with a frame, in ms.  `latest` is a TargetMap as /api/latest
 * gives it.  This is from when the frame was captured, the TargetMap's monotonic_timestamp_ns, to
 * when the TargetMap was sent.  Both are on the robot's monotonic clock.  Returns null if either is
 * missing.
 */
export function detectionDelayMs(latest: unknown): number | null {
  if (typeof latest !== 'object' || latest === null) {
    return null;
  }
  const l = latest as Record<string, unknown>;
  const sent = l['monotonic_event_time_ns'];
  const message = l['message'];
  if (
    typeof sent !== 'number' ||
    typeof message !== 'object' ||
    message === null
  ) {
    return null;
  }
  const captured = (message as Record<string, unknown>)[
    'monotonic_timestamp_ns'
  ];
  if (typeof captured !== 'number' || captured <= 0 || sent < captured) {
    return null;
  }
  return (sent - captured) / 1e6;
}

/** Returns how many tags are in a TargetMap from /api/latest. */
export function tagCount(targetMap: unknown): number {
  if (typeof targetMap !== 'object' || targetMap === null) {
    return 0;
  }
  const poses = (targetMap as Record<string, unknown>)['target_poses'];
  return Array.isArray(poses) ? poses.length : 0;
}
