// The cameras' calibrations, for the Intrinsics tab, from the robot's CameraConstants.

/** A calibration with a reprojection error above this gets a warning. */
export const REPROJECTION_WARNING_PX = 0.5;

export interface Calibration {
  camera: number;
  cameraId: string;
  node: string;
  team: number | null;
  /** When the camera was calibrated.  Null if the calibration doesn't say. */
  date: Date | null;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  /** The camera matrix, row by row. */
  k: number[];
  /** The distortion coefficients, without the zeros at the end. */
  dist: number[];
  /** Whether `dist` is Kannala-Brandt's k1..k4, instead of OpenCV's coefficients. */
  kannalaBrandt: boolean;
  reprojectionError: number | null;
}

/**
 * Removes the zeros at the end of `values`.  OpenCV has up to 14 distortion coefficients, and most
 * of them are usually unused.
 */
export function withoutTrailingZeros(values: number[]): number[] {
  let end = values.length;
  while (end > 0 && values[end - 1] === 0) {
    --end;
  }
  return values.slice(0, end);
}

function numbers(value: unknown): number[] | null {
  return Array.isArray(value) && value.every((v) => typeof v === 'number')
    ? (value as number[])
    : null;
}

/**
 * Returns the calibration of each camera on `node`, sorted by camera number.  `constants` is a
 * CameraConstants message from /api/latest.
 *
 * Calibrations without a full camera matrix are left out.  /api/latest shortens long vectors, so
 * the request's max_vector_size must be at least 14 to get all of the coefficients.
 */
export function calibrations(constants: unknown, node: string): Calibration[] {
  if (typeof constants !== 'object' || constants === null) {
    return [];
  }
  const list = (constants as Record<string, unknown>)['calibration'];
  if (!Array.isArray(list)) {
    return [];
  }
  const result: Calibration[] = [];
  for (const entry of list) {
    const calibration = parseCalibration(entry);
    if (calibration !== null && calibration.node === node) {
      result.push(calibration);
    }
  }
  return result.sort((a, b) => a.camera - b.camera);
}

/**
 * Parses a CameraCalibration from /api/latest.  Returns null if it doesn't have a full camera
 * matrix and a node name.
 */
export function parseCalibration(entry: unknown): Calibration | null {
  if (typeof entry !== 'object' || entry === null) {
    return null;
  }
  const c = entry as Record<string, unknown>;
  const k = numbers(c['intrinsics']);
  const node = c['node_name'];
  if (typeof node !== 'string' || k === null || k.length !== 9) {
    return null;
  }
  const timestamp = c['calibration_timestamp'];
  const error = c['reprojection_error'];
  const team = c['team_number'];
  return {
    camera: typeof c['camera_number'] === 'number' ? c['camera_number'] : 0,
    cameraId: typeof c['camera_id'] === 'string' ? c['camera_id'] : '',
    node,
    team: typeof team === 'number' ? team : null,
    date:
      typeof timestamp === 'number' && timestamp > 0
        ? new Date(timestamp / 1e6)
        : null,
    fx: k[0]!,
    cx: k[2]!,
    fy: k[4]!,
    cy: k[5]!,
    k,
    dist: withoutTrailingZeros(numbers(c['dist_coeffs']) ?? []),
    kannalaBrandt: c['distortion_model'] === 'KANNALA_BRANDT',
    reprojectionError: typeof error === 'number' ? error : null,
  };
}
