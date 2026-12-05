// A camera's optics, for how near the board can be and stay in focus: the sensors the robots use,
// the size of an image's pixels on them, and the hyperfocal distance.

/** An image sensor: its full pixel array, and its pixels' size. */
export interface Sensor {
  name: string;
  width: number;
  height: number;
  pitchUm: number;
}

/** From the makers' product briefs. */
export const SENSORS: readonly Sensor[] = [
  {name: 'AR0234', width: 1920, height: 1200, pitchUm: 3.0},
  {name: 'OV2311', width: 1600, height: 1300, pitchUm: 3.0},
  {name: 'OV9281', width: 1280, height: 800, pitchUm: 3.0},
  {name: 'IMX296', width: 1456, height: 1088, pitchUm: 3.45},
];

/**
 * The size of an image's pixels on `sensor`: its own, if the image is nearly its whole width or
 * a crop of it (a different shape), or larger by as much as the image is smaller if it's the
 * same shape, binned or scaled down.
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
 * The nearest distance in focus, meters, with a lens focused at infinity: the hyperfocal
 * distance, f² / (N c) + f, c being `blurPx` of the image's pixels.  Null unless all are
 * positive.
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

/**
 * The distances in focus, meters, with the lens focused at `focusM` (0 or less for infinity),
 * `hyperfocal` being its hyperfocal distance H: from H s / (H + s) to H s / (H - s), or to
 * infinity once s reaches H.
 */
export function inFocus(
  hyperfocal: number,
  focusM: number,
): {nearM: number; farM: number} {
  if (!(focusM > 0)) {
    return {nearM: hyperfocal, farM: Infinity};
  }
  return {
    nearM: (hyperfocal * focusM) / (hyperfocal + focusM),
    farM:
      focusM < hyperfocal
        ? (hyperfocal * focusM) / (hyperfocal - focusM)
        : Infinity,
  };
}

/** How much of an image `widthPx` wide a board `boardM` wide fills, square on, `distanceM` away. */
export function boardFill(
  focalMm: number,
  pitchUm: number,
  boardM: number,
  distanceM: number,
  widthPx: number,
): number {
  const focalPx = focalMm / (pitchUm / 1000);
  return (focalPx * boardM) / distanceM / widthPx;
}

/** The field of view across an image `widthPx` wide, degrees, for a focal length in pixels. */
export function fieldOfViewDeg(focalPx: number, widthPx: number): number {
  return (2 * Math.atan(widthPx / 2 / focalPx) * 180) / Math.PI;
}
