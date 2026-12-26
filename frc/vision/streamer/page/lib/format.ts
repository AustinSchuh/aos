// Text for the camera page's settings and rates, and the exposure slider's scale.

/** A camera's settings.  These come from CameraStreamSettings in camera_settings.fbs. */
export interface StreamSettings {
  imageWidth?: number;
  imageHeight?: number;
  /** The manual exposure, in units of 100 us.  camera_reader uses auto exposure if it's absent. */
  exposure100us?: number;
  gain?: number;
  /**
   * Whether the exposure and gain are a KAYETON camera's own shutter and analog gain.  Those
   * override the normal settings.  They have finer steps, and no auto exposure.
   */
  kayeton?: boolean;
}

function numberField(
  object: Record<string, unknown>,
  name: string,
): number | undefined {
  const value = object[name];
  return typeof value === 'number' ? value : undefined;
}

/** Parses the default stream settings in a CameraConstants message from /api/latest. */
export function streamSettings(constants: unknown): StreamSettings | null {
  if (typeof constants !== 'object' || constants === null) {
    return null;
  }
  return settingsOf(
    (constants as Record<string, unknown>)['default_camera_stream_settings'],
  );
}

/** Parses a CameraStreamSettings from /api/latest. */
export function settingsOf(settings: unknown): StreamSettings | null {
  if (typeof settings !== 'object' || settings === null) {
    return null;
  }
  const s = settings as Record<string, unknown>;
  const result: StreamSettings = {};
  const width = numberField(s, 'image_width');
  const height = numberField(s, 'image_height');
  const exposure = numberField(s, 'exposure_100us');
  const gain = numberField(s, 'gain');
  if (width !== undefined) result.imageWidth = width;
  if (height !== undefined) result.imageHeight = height;
  if (exposure !== undefined) result.exposure100us = exposure;
  if (gain !== undefined) result.gain = gain;
  const kayeton = s['kayeton'];
  if (typeof kayeton === 'object' && kayeton !== null) {
    const shutter = numberField(
      kayeton as Record<string, unknown>,
      'shutter_us',
    );
    const analog = numberField(
      kayeton as Record<string, unknown>,
      'analog_gain',
    );
    if (shutter !== undefined) result.exposure100us = shutter / 100;
    if (analog !== undefined) result.gain = Math.round(analog * 100) / 100;
    if (shutter !== undefined || analog !== undefined) result.kayeton = true;
  }
  return result;
}

/** "6.0 ms (60)", or "auto". */
export function exposureText(settings: StreamSettings | null): string {
  if (!settings || settings.exposure100us === undefined) {
    return 'auto';
  }
  return `${(settings.exposure100us / 10).toFixed(1)} ms (${settings.exposure100us})`;
}

/** "0", or "driver default" when constants don't set it. */
export function gainText(settings: StreamSettings | null): string {
  if (!settings || settings.gain === undefined) {
    return 'driver default';
  }
  return `${settings.gain}`;
}

/** "1600×1304", or "camera default" when constants don't set it. */
export function sizeText(settings: StreamSettings | null): string {
  if (
    settings?.imageWidth === undefined ||
    settings.imageHeight === undefined
  ) {
    return 'camera default';
  }
  return `${settings.imageWidth}×${settings.imageHeight}`;
}

/** A figure space is as wide as a digit, in a font with tabular digits. */
const FIGURE_SPACE = '\u2007';

/**
 * Formats `value` with `decimals` places, or as a dash if it isn't known.  The result is padded
 * with figure spaces to `width` characters, so that the digits don't move as the number changes.
 */
export function fixedWidth(
  value: number | null,
  width: number,
  decimals = 0,
): string {
  const text =
    value === null || !Number.isFinite(value) ? '–' : value.toFixed(decimals);
  return text.padStart(width, FIGURE_SPACE);
}

/** What a camera tile's header says about its stream. */
export interface TileRates {
  /** Frames per second that the robot decodes.  Null if it isn't known. */
  robotFps: number | null;
  /** Frames per second that this browser draws.  Null if there are none. */
  drawnFps: number | null;
  kbps: number | null;
  /** How long the detector took with its latest frame, in ms.  Null if it isn't running. */
  delayMs: number | null;
  /** How many AprilTags the detector found in its latest frame.  Null if it isn't running. */
  tags: number | null;
}

/**
 * Formats a tile's header, like " 60.0 →  30.0 FPS · 1040 kbit/s ·  12 ms ·  2 tags".  Each number
 * has a fixed width, so in a monospaced font the line doesn't move as they change.
 */
export function tileLine(rates: TileRates): string {
  return [
    `${fixedWidth(rates.robotFps, 5, 1)} → ${fixedWidth(rates.drawnFps, 5, 1)} FPS`,
    `${fixedWidth(rates.kbps, 4)} kbit/s`,
    `${fixedWidth(rates.delayMs, 3)} ms`,
    `${fixedWidth(rates.tags, 2)} tags`,
  ].join(' · ');
}

/** "800×652", or "–" until the stream's size is known. */
export function streamSizeText(
  width: number | null,
  height: number | null,
): string {
  return width !== null && height !== null ? `${width}×${height}` : '–';
}

/**
 * The exposure slider's range, in camera_reader's units of 100 us.  It goes from 0.1 ms, the
 * smallest value those units have, to 33.3 ms, a frame at 30 Hz.  Each camera uses the nearest
 * exposure it can.
 *
 * The slider is logarithmic.  That gives the short exposures that a bright field needs as much of
 * the slider as the long ones.
 */
export const EXPOSURE_MIN_100US = 1;
export const EXPOSURE_MAX_100US = 333;
/** The slider's positions go from 0 to this. */
export const EXPOSURE_SLIDER_STEPS = 1000;

/** Returns the exposure at a slider position, in units of 100 us. */
export function sliderExposure(position: number): number {
  const t = Math.min(Math.max(position / EXPOSURE_SLIDER_STEPS, 0), 1);
  const exposure =
    EXPOSURE_MIN_100US * Math.pow(EXPOSURE_MAX_100US / EXPOSURE_MIN_100US, t);
  return Math.min(
    Math.max(Math.round(exposure), EXPOSURE_MIN_100US),
    EXPOSURE_MAX_100US,
  );
}

/** Returns the slider position for an exposure in units of 100 us. */
export function exposureSlider(exposure100us: number): number {
  const clamped = Math.min(
    Math.max(exposure100us, EXPOSURE_MIN_100US),
    EXPOSURE_MAX_100US,
  );
  return Math.round(
    (Math.log(clamped / EXPOSURE_MIN_100US) /
      Math.log(EXPOSURE_MAX_100US / EXPOSURE_MIN_100US)) *
      EXPOSURE_SLIDER_STEPS,
  );
}

/**
 * Formats an exposure, like "6.0 ms".  camera_reader takes 0 as auto exposure, so that's "auto".
 */
export function exposureMsText(exposure100us: number): string {
  return exposure100us <= 0 ? 'auto' : `${(exposure100us / 10).toFixed(1)} ms`;
}

/**
 * How long a tile waits without a new frame before it says so.  That's several frames, even from a
 * slow camera.  It's also more than the 400 ms between the page's samples of the frame counts.
 */
export const STOPPED_MS = 1000;

/** "No image for 3 s" once a camera's frames have stopped.  Null while they are coming. */
export function stoppedText(stoppedMs: number): string | null {
  return stoppedMs < STOPPED_MS
    ? null
    : `No image for ${Math.floor(stoppedMs / 1000)} s`;
}
