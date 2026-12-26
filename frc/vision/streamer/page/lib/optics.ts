// A camera's optics.  This finds how near a board or target can be and stay in focus, from the
// sensor, the size of an image's pixels on it, and the lens's hyperfocal distance.

/** An image sensor: its name, its width and height in pixels, and the size of a pixel. */
export interface Sensor {
  name: string;
  width: number;
  height: number;
  pitchUm: number;
}

/** These are from the makers' product briefs. */
export const SENSORS: readonly Sensor[] = [
  {name: 'AR0234', width: 1920, height: 1200, pitchUm: 3.0},
  {name: 'OV2311', width: 1600, height: 1300, pitchUm: 3.0},
  {name: 'OV9281', width: 1280, height: 800, pitchUm: 3.0},
  {name: 'IMX296', width: 1456, height: 1088, pitchUm: 3.45},
];

/**
 * Returns the size that one of the image's pixels covers on `sensor`, in micrometers.
 *
 * A camera can make a smaller image by scaling or binning, or by cropping.  An image with the same
 * shape as the sensor was scaled, so its pixels are larger.  One with a different shape was
 * cropped, so its pixels are the sensor's own.
 */
export function imagePitch(
  sensor: Sensor,
  width: number,
  height: number,
): {pitchUm: number; how: 'full' | 'scaled' | 'cropped'} {
  if (width >= 0.97 * sensor.width) {
    return {pitchUm: sensor.pitchUm, how: 'full'};
  }
  const sameShape =
    Math.abs(width / height - sensor.width / sensor.height) <
    0.02 * (sensor.width / sensor.height);
  return sameShape
    ? {pitchUm: (sensor.pitchUm * sensor.width) / width, how: 'scaled'}
    : {pitchUm: sensor.pitchUm, how: 'cropped'};
}

/**
 * Returns the hyperfocal distance, in meters.  That's the nearest distance in focus with the lens
 * focused at infinity.  Returns null unless every argument is positive.
 *
 * It's f² / (N c) + f, where f is the focal length, N is the f-number, and c is the most blur that
 * counts as in focus.  `blurPx` is c in the image's pixels, which are `pitchUm` wide.
 */
export function hyperfocalM(
  focalMm: number,
  fNumber: number,
  pitchUm: number,
  blurPx: number,
): number | null {
  if (!(focalMm > 0 && fNumber > 0 && pitchUm > 0 && blurPx > 0)) {
    return null;
  }
  const cMm = (blurPx * pitchUm) / 1000;
  return ((focalMm * focalMm) / (fNumber * cMm) + focalMm) / 1000;
}

/** A distance beyond this counts as infinity, in meters.  The field is only about 16 m long. */
export const INFINITY_M = 20;

/**
 * Returns the range of distances in focus, in meters, with the lens focused at `focusM`.  A
 * `focusM` of 0 or less is infinity.  `hyperfocal` is the hyperfocal distance, in meters.
 *
 * With s for `focusM` and H for `hyperfocal`, the range is from H s / (H + s) to H s / (H - s).
 * The far end is infinite when s reaches H.  It's also returned as Infinity beyond INFINITY_M.
 */
export function inFocus(
  hyperfocal: number,
  focusM: number,
): {nearM: number; farM: number} {
  if (!(focusM > 0)) {
    return {nearM: hyperfocal, farM: Infinity};
  }
  const farM =
    focusM < hyperfocal
      ? (hyperfocal * focusM) / (hyperfocal - focusM)
      : Infinity;
  return {
    nearM: (hyperfocal * focusM) / (hyperfocal + focusM),
    farM: farM <= INFINITY_M ? farM : Infinity,
  };
}

/**
 * Returns the angle a pinhole camera's image spans, in degrees, from its width and focal length in
 * pixels.
 */
export function fieldOfViewDeg(focalPx: number, widthPx: number): number {
  return (2 * Math.atan(widthPx / 2 / focalPx) * 180) / Math.PI;
}
