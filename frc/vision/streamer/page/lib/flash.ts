// What a KAYETON camera keeps in its own flash (StoredCameraInfo), as camera_reader reads it back
// and reports in its CameraStatus, for the Settings tab to show and check against the robot's.

import {Calibration, withoutTrailingZeros} from './intrinsics.js';

/** The calibration kept in a camera's flash: only the camera's and lens's own parts. */
export interface StoredCalibration {
  cameraId: string;
  date: Date | null;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  k: number[];
  dist: number[];
  kannalaBrandt: boolean;
  reprojectionError: number | null;
}

/** One camera's flash, as its CameraStatus says. */
export interface CameraFlash {
  /** Whether it has flash to keep it in: a KAYETON camera. */
  hasFlash: boolean;
  /** The id stored, '' if none. */
  cameraId: string;
  /** The calibration stored, if any. */
  calibration: StoredCalibration | null;
  /** When it was written, if it says. */
  written: Date | null;
  /** Why what's stored couldn't be read, '' if it could. */
  error: string;
}

function numbers(value: unknown): number[] | null {
  return Array.isArray(value) && value.every((v) => typeof v === 'number')
    ? (value as number[])
    : null;
}

function date(ns: unknown): Date | null {
  return typeof ns === 'number' && ns > 0 ? new Date(ns / 1e6) : null;
}

function str(value: unknown): string {
  return typeof value === 'string' ? value : '';
}

function parseStored(entry: unknown): StoredCalibration | null {
  if (typeof entry !== 'object' || entry === null) {
    return null;
  }
  const c = entry as Record<string, unknown>;
  const k = numbers(c['intrinsics']);
  if (k === null || k.length !== 9) {
    return null;
  }
  const error = c['reprojection_error'];
  return {
    cameraId: str(c['camera_id']),
    date: date(c['calibration_timestamp']),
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

/** A CameraStatus, as /api/latest gives it (ask for 14 elements or more), or null if it isn't. */
export function parseCameraFlash(message: unknown): CameraFlash | null {
  if (typeof message !== 'object' || message === null) {
    return null;
  }
  const kayeton = (message as Record<string, unknown>)['kayeton'];
  if (typeof kayeton !== 'object' || kayeton === null) {
    return {hasFlash: false, cameraId: '', calibration: null, written: null, error: ''};
  }
  const k = kayeton as Record<string, unknown>;
  const stored = k['stored'];
  const s =
    typeof stored === 'object' && stored !== null
      ? (stored as Record<string, unknown>)
      : {};
  return {
    hasFlash: true,
    cameraId: str(s['camera_id']),
    calibration: parseStored(s['calibration']),
    written: date(s['write_timestamp_ns']),
    error: str(k['stored_error']),
  };
}

/** Which calibration a camera's AprilTag detector is using (its DetectorCalibration). */
export interface DetectorCalibration {
  /** 'flash': the camera's own, from its flash; 'constants': the robot's. */
  source: 'flash' | 'constants';
  /** Why it's the constants', when it is. */
  why: string;
  cameraId: string;
  date: Date | null;
}

/** A DetectorCalibration, as /api/latest gives it, or null if it isn't one. */
export function parseDetectorCalibration(
  message: unknown,
): DetectorCalibration | null {
  if (typeof message !== 'object' || message === null) {
    return null;
  }
  const m = message as Record<string, unknown>;
  const c =
    typeof m['calibration'] === 'object' && m['calibration'] !== null
      ? (m['calibration'] as Record<string, unknown>)
      : {};
  return {
    // CONSTANTS is the default, so may be left out.
    source: m['source'] === 'CAMERA_FLASH' ? 'flash' : 'constants',
    why: str(m['why']),
    cameraId: str(c['camera_id']),
    date: date(c['calibration_timestamp']),
  };
}

/** How far apart two numbers may be and still be the same, stored as floats. */
function same(a: number, b: number): boolean {
  return Math.abs(a - b) <= 1e-4 * Math.max(1, Math.abs(a), Math.abs(b));
}

/**
 * Whether the camera's flash holds the robot's calibration for it: the same id, camera matrix
 * and distortion.  Null if there's nothing to compare.
 */
export function flashMatches(
  flash: CameraFlash,
  robot: Calibration | null,
): boolean | null {
  const stored = flash.calibration;
  if (stored === null || robot === null) {
    return null;
  }
  return (
    stored.cameraId === robot.cameraId &&
    stored.kannalaBrandt === robot.kannalaBrandt &&
    stored.k.length === robot.k.length &&
    stored.k.every((v, i) => same(v, robot.k[i]!)) &&
    stored.dist.length === robot.dist.length &&
    stored.dist.every((v, i) => same(v, robot.dist[i]!))
  );
}
