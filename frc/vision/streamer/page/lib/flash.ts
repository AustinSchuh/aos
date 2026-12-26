// What a KAYETON camera keeps in its own flash (StoredCameraInfo).  camera_reader reads it back and
// reports it in its CameraStatus.  The Settings tab shows it, and checks it against the robot's
// constants.

import {Calibration, withoutTrailingZeros} from './intrinsics.js';

/**
 * The calibration kept in a camera's flash.  It only has the parts about the camera and its lens,
 * not where the camera is on the robot.
 */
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

/** What a camera's CameraStatus says about its flash. */
export interface CameraFlash {
  /** Whether the camera has flash to store a calibration in.  Only KAYETON cameras do. */
  hasFlash: boolean;
  /** The camera ID stored, or '' if there is none. */
  cameraId: string;
  /** The calibration stored, or null if there is none. */
  calibration: StoredCalibration | null;
  /** When the flash was written, or null if it isn't known. */
  written: Date | null;
  /** Why the flash couldn't be read, or '' if it could. */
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

/**
 * Parses a CameraStatus from /api/latest.  Returns null if `message` isn't an object.  The
 * request's max_vector_size must be at least 14, or the calibration's coefficients are left out.
 */
export function parseCameraFlash(message: unknown): CameraFlash | null {
  if (typeof message !== 'object' || message === null) {
    return null;
  }
  const kayeton = (message as Record<string, unknown>)['kayeton'];
  if (typeof kayeton !== 'object' || kayeton === null) {
    return {
      hasFlash: false,
      cameraId: '',
      calibration: null,
      written: null,
      error: '',
    };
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

/** Which calibration a camera's AprilTag detector is using.  See detector_calibration.fbs. */
export interface DetectorCalibration {
  /** 'flash' is the calibration in the camera's own flash.  'constants' is the robot's. */
  source: 'flash' | 'constants';
  /** Why it isn't using the flash, when the source is 'constants'. */
  why: string;
  cameraId: string;
  date: Date | null;
}

/** Parses a DetectorCalibration from /api/latest.  Returns null if `message` isn't an object. */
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
    // CONSTANTS is the default value, so the JSON may leave it out.
    source: m['source'] === 'CAMERA_FLASH' ? 'flash' : 'constants',
    why: str(m['why']),
    cameraId: str(c['camera_id']),
    date: date(c['calibration_timestamp']),
  };
}

/** Whether two numbers are the same, within the precision of a float.  The flash stores floats. */
function same(a: number, b: number): boolean {
  return Math.abs(a - b) <= 1e-4 * Math.max(1, Math.abs(a), Math.abs(b));
}

/**
 * Whether the camera's flash holds the same calibration that the robot's constants have for it.
 * This compares the ID, camera matrix and distortion.  Returns null if either one is missing.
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
