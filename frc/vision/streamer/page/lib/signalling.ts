// camera_streamer's signalling messages, sent over wss://<robot>/cameras/ws.  They are described in
// frc/vision/streamer/signalling.rs.

export type FromStreamer =
  | {type: 'cameras'; cameras: number[]}
  | {type: 'offer'; sdp: string; cameras: number[]}
  | {type: 'ice'; candidate: string; sdpMLineIndex: number}
  | {type: 'error'; message: string};

/**
 * How the page shows the cameras it watches, which decides how camera_streamer encodes them:
 *
 *   'grid' is for several small cameras.
 *   'single' is for one camera filling the page, at full size and a higher bitrate.
 *   'tune' is for a camera being tuned, at full size and nearly lossless, but only a few
 *   frames per second.
 */
export type StreamQuality = 'grid' | 'single' | 'tune';

export type ToStreamer =
  | {type: 'watch'; cameras: number[]; quality?: StreamQuality}
  | {type: 'answer'; sdp: string}
  | {type: 'ice'; candidate: string; sdpMLineIndex: number};

function isCameras(value: unknown): value is number[] {
  return (
    Array.isArray(value) && value.every((v) => Number.isInteger(v) && v >= 0)
  );
}

/** Parses a websocket message from camera_streamer.  Returns null if it isn't a valid one. */
export function parseFromStreamer(text: string): FromStreamer | null {
  let value: unknown;
  try {
    value = JSON.parse(text);
  } catch {
    return null;
  }
  if (typeof value !== 'object' || value === null) {
    return null;
  }
  const m = value as Record<string, unknown>;
  switch (m['type']) {
    case 'cameras':
      return isCameras(m['cameras'])
        ? {type: 'cameras', cameras: m['cameras']}
        : null;
    case 'offer':
      return typeof m['sdp'] === 'string' && isCameras(m['cameras'])
        ? {type: 'offer', sdp: m['sdp'], cameras: m['cameras']}
        : null;
    case 'ice':
      return typeof m['candidate'] === 'string' &&
        typeof m['sdpMLineIndex'] === 'number'
        ? {
            type: 'ice',
            candidate: m['candidate'],
            sdpMLineIndex: m['sdpMLineIndex'],
          }
        : null;
    case 'error':
      return typeof m['message'] === 'string'
        ? {type: 'error', message: m['message']}
        : null;
    default:
      return null;
  }
}

/**
 * Returns the camera that a track carries, or null if there is none.  `index` is the index of the
 * track's transceiver.  An offer's `cameras` is in the order of its m-lines, and the transceivers
 * made from it are in the same order.
 */
export function cameraForTransceiver(
  offerCameras: number[],
  index: number,
): number | null {
  return index >= 0 && index < offerCameras.length
    ? offerCameras[index]!
    : null;
}

/**
 * Whether an answer refuses every track.  A browser does that by setting each m-line's port to 0,
 * when it can't decode anything in the offer.  The connection then stays 'connecting' forever.
 */
export function rejectsEveryTrack(answerSdp: string): boolean {
  const mLines = answerSdp
    .split(/\r?\n/)
    .filter((line) => line.startsWith('m='));
  return (
    mLines.length > 0 && mLines.every((line) => line.split(' ')[1] === '0')
  );
}
