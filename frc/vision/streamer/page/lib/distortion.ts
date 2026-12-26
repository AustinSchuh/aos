// How far a camera's lens moves each pixel.  Calibrations use OpenCV's distortion model, or
// Kannala-Brandt's for wide lenses.  Those models go from a direction to a pixel.  This mostly runs
// them backwards, from a pixel in the camera's image.

/** The terms of the camera matrix, in pixels, and the distortion coefficients. */
export interface Lens {
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  /**
   * With `kannalaBrandt`, its k1..k4.  Otherwise OpenCV's coefficients in its order: k1, k2, p1,
   * p2[, k3[, k4, k5, k6[, s1, s2, s3, s4[, τx, τy]]]].  τx and τy are ignored.
   */
  dist: number[];
  kannalaBrandt?: boolean;
}

/**
 * Applies the distortion model to a point.  (x, y) is where a pinhole camera would see it, in
 * normalized coordinates: pixels from (cx, cy), divided by the focal length.  Returns where the
 * lens puts it, in the same coordinates.
 */
export function distort(
  dist: number[],
  x: number,
  y: number,
  kannalaBrandt = false,
): [number, number] {
  const c = (i: number) => dist[i] ?? 0;
  if (kannalaBrandt) {
    // The distorted radius is a polynomial in θ, the angle from the lens's axis:
    //   θ (1 + k1 θ² + k2 θ⁴ + k3 θ⁶ + k4 θ⁸)
    const r = Math.hypot(x, y);
    if (r < 1e-12) {
      return [x, y];
    }
    const theta = Math.atan(r);
    const t2 = theta * theta;
    const scale =
      (theta * (1 + t2 * (c(0) + t2 * (c(1) + t2 * (c(2) + t2 * c(3)))))) / r;
    return [x * scale, y * scale];
  }
  // OpenCV's rational model.  The radial part is a ratio of polynomials in r².  The p terms are
  // tangential distortion, and the s terms are thin prism distortion.
  const r2 = x * x + y * y;
  const r4 = r2 * r2;
  const r6 = r4 * r2;
  const radial =
    (1 + c(0) * r2 + c(1) * r4 + c(4) * r6) /
    (1 + c(5) * r2 + c(6) * r4 + c(7) * r6);
  const [p1, p2] = [c(2), c(3)];
  return [
    x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x) + c(8) * r2 + c(9) * r4,
    y * radial +
      p1 * (r2 + 2 * y * y) +
      2 * p2 * x * y +
      c(10) * r2 +
      c(11) * r4,
  ];
}

/**
 * Finds the point that distort() takes to (xd, yd).  Both are in normalized coordinates.
 *
 * Returns null if this doesn't converge.  Far outside where the calibration has data, a high-order
 * model can fold back on itself, and then some points have no answer.
 */
export function undistort(
  dist: number[],
  xd: number,
  yd: number,
  kannalaBrandt = false,
): [number, number] | null {
  // Newton's method, starting from (xd, yd).  Each step solves J d = e for the 2x2 Jacobian J and
  // the error e, and subtracts d from the point.
  let [x, y] = [xd, yd];
  const h = 1e-7;
  for (let i = 0; i < 30; ++i) {
    const [fx, fy] = distort(dist, x, y, kannalaBrandt);
    const [ex, ey] = [fx - xd, fy - yd];
    if (Math.hypot(ex, ey) < 1e-10) {
      return [x, y];
    }
    // Estimate the Jacobian with finite differences.
    const [ax, ay] = distort(dist, x + h, y, kannalaBrandt);
    const [bx, by] = distort(dist, x, y + h, kannalaBrandt);
    const [j00, j10, j01, j11] = [
      (ax - fx) / h,
      (ay - fy) / h,
      (bx - fx) / h,
      (by - fy) / h,
    ];
    const det = j00 * j11 - j01 * j10;
    if (!Number.isFinite(det) || Math.abs(det) < 1e-12) {
      return null;
    }
    x -= (j11 * ex - j01 * ey) / det;
    y -= (j00 * ey - j10 * ex) / det;
    if (!Number.isFinite(x) || !Number.isFinite(y)) {
      return null;
    }
  }
  const [fx, fy] = distort(dist, x, y, kannalaBrandt);
  return Math.hypot(fx - xd, fy - yd) < 1e-6 ? [x, y] : null;
}

/**
 * Returns how far off the lens's axis the camera's pixel (u, v) looks, in degrees.  Returns null
 * where the model can't be inverted.
 */
export function offAxisDeg(lens: Lens, u: number, v: number): number | null {
  const point = undistort(
    lens.dist,
    (u - lens.cx) / lens.fx,
    (v - lens.cy) / lens.fy,
    lens.kannalaBrandt ?? false,
  );
  return point === null
    ? null
    : (Math.atan(Math.hypot(point[0], point[1])) * 180) / Math.PI;
}

/**
 * Returns how far the camera's pixel (u, v) is from where an ideal lens would put the same point,
 * in pixels.  Returns null where the model can't be inverted.
 *
 * For OpenCV's model, the ideal lens is a pinhole camera, which keeps straight lines straight.  For
 * Kannala-Brandt's, it's a fisheye whose radius is proportional to the angle from the axis.  A
 * pinhole's radius goes to infinity as a wide lens nears 90 degrees, so it would be thousands of
 * pixels off in the corners.
 */
export function displacement(
  lens: Lens,
  u: number,
  v: number,
): [number, number] | null {
  const point = undistort(
    lens.dist,
    (u - lens.cx) / lens.fx,
    (v - lens.cy) / lens.fy,
    lens.kannalaBrandt ?? false,
  );
  if (point === null) {
    return null;
  }
  // undistort() gives the pinhole's radius, tan θ.  For the ideal fisheye, scale that to θ.
  const r = Math.hypot(point[0], point[1]);
  const scale = lens.kannalaBrandt && r > 1e-12 ? Math.atan(r) / r : 1;
  return [
    point[0] * scale * lens.fx + lens.cx - u,
    point[1] * scale * lens.fy + lens.cy - v,
  ];
}

/** displacement() at the center of each cell in a `columns` by `rows` grid over the image. */
export interface DisplacementField {
  columns: number;
  rows: number;
  /**
   * The displacement of each cell in pixels, row by row.  NaN where the model can't be inverted.
   */
  dx: Float64Array;
  dy: Float64Array;
  /** The largest displacement, in pixels. */
  max: number;
}

export function displacementField(
  lens: Lens,
  width: number,
  height: number,
  columns: number,
  rows: number,
): DisplacementField {
  const dx = new Float64Array(columns * rows);
  const dy = new Float64Array(columns * rows);
  let max = 0;
  for (let row = 0; row < rows; ++row) {
    for (let column = 0; column < columns; ++column) {
      const d = displacement(
        lens,
        ((column + 0.5) * width) / columns,
        ((row + 0.5) * height) / rows,
      );
      const i = row * columns + column;
      dx[i] = d ? d[0] : NaN;
      dy[i] = d ? d[1] : NaN;
      if (d) {
        max = Math.max(max, Math.hypot(d[0], d[1]));
      }
    }
  }
  return {columns, rows, dx, dy, max};
}

/** How many cells across the distortion heatmaps are.  mapRows() gives how many down. */
export const MAP_COLUMNS = 160;

/** Returns how many rows make the cells of a map square, for `columns` across the image. */
export function mapRows(
  columns: number,
  width: number,
  height: number,
): number {
  return Math.max(1, Math.round((columns * height) / width));
}

/**
 * Returns the size of the image that `lens` is calibrated for.  If `width` or `height` isn't known,
 * this assumes that the principal point is in the middle.
 */
export function imageSize(
  lens: Lens,
  width: number | null,
  height: number | null,
): [number, number] {
  return [width ?? Math.round(2 * lens.cx), height ?? Math.round(2 * lens.cy)];
}

/**
 * Returns the largest displacement on any of the maps of `lenses`, in pixels, so that the maps can
 * share one scale.  Returns 0 if there are none.
 */
export function sharedMax(
  lenses: Lens[],
  width: number | null,
  height: number | null,
): number {
  let max = 0;
  for (const lens of lenses) {
    const [w, h] = imageSize(lens, width, height);
    if (w > 0 && h > 0) {
      max = Math.max(
        max,
        displacementField(lens, w, h, MAP_COLUMNS, mapRows(MAP_COLUMNS, w, h))
          .max,
      );
    }
  }
  return max;
}

/**
 * Returns the direction that the camera's pixel (u, v) looks, as a unit vector in the camera's
 * frame, with z out of the lens.  Returns null where the model can't be inverted.
 *
 * For Kannala-Brandt this solves for the angle directly, so it works past 90° from the lens's axis.
 * undistort() can't, because a pinhole camera doesn't see that far.
 */
export function ray(
  lens: Lens,
  u: number,
  v: number,
): [number, number, number] | null {
  const xd = (u - lens.cx) / lens.fx;
  const yd = (v - lens.cy) / lens.fy;
  if (lens.kannalaBrandt) {
    const rd = Math.hypot(xd, yd);
    if (rd < 1e-12) {
      return [0, 0, 1];
    }
    // Solve distort()'s polynomial for the angle θ whose distorted radius is rd.  This is Newton's
    // method, starting from rd.
    const c = (i: number) => lens.dist[i] ?? 0;
    let theta = rd;
    for (let i = 0; i < 50; ++i) {
      const t2 = theta * theta;
      const f =
        theta * (1 + t2 * (c(0) + t2 * (c(1) + t2 * (c(2) + t2 * c(3))))) - rd;
      const df =
        1 + t2 * (3 * c(0) + t2 * (5 * c(1) + t2 * (7 * c(2) + t2 * 9 * c(3))));
      if (!Number.isFinite(df) || Math.abs(df) < 1e-12) {
        return null;
      }
      theta -= f / df;
      if (Math.abs(f) < 1e-12) {
        break;
      }
    }
    if (!Number.isFinite(theta) || theta < 0 || theta > Math.PI) {
      return null;
    }
    const s = Math.sin(theta) / rd;
    return [xd * s, yd * s, Math.cos(theta)];
  }
  const point = undistort(lens.dist, xd, yd);
  if (point === null) {
    return null;
  }
  const n = Math.hypot(point[0], point[1], 1);
  return [point[0] / n, point[1] / n, 1 / n];
}

/** Returns the angle between the directions two pixels look, in degrees, or null. */
function angleDeg(
  lens: Lens,
  a: [number, number],
  b: [number, number],
): number | null {
  const ra = ray(lens, ...a);
  const rb = ray(lens, ...b);
  if (ra === null || rb === null) {
    return null;
  }
  const dot = ra[0] * rb[0] + ra[1] * rb[1] + ra[2] * rb[2];
  return (Math.acos(Math.min(1, Math.max(-1, dot))) * 180) / Math.PI;
}

/** The angles that an image spans from edge to edge, in degrees.  Null where unknown. */
export interface FieldOfView {
  horizontal: number | null;
  vertical: number | null;
  diagonal: number | null;
}

/**
 * Returns the field of view of the image that `lens` is calibrated for, including the lens's
 * distortion.  It's the angle between what the middles of opposite edges see, and between what
 * opposite corners see.
 */
export function fieldOfView(
  lens: Lens,
  width: number,
  height: number,
): FieldOfView {
  return {
    horizontal: angleDeg(lens, [0, lens.cy], [width, lens.cy]),
    vertical: angleDeg(lens, [lens.cx, 0], [lens.cx, height]),
    diagonal: angleDeg(lens, [0, 0], [width, height]),
  };
}
