// What the robot is set up as, for the Settings tab.  This comes from frc.vision.RobotSetupStatus.

export type NameSource = 'NONE' | 'SAVED' | 'ROBOTNAME_FILE';

export interface CameraSetup {
  camera: number;
  connected: boolean;
  /** A CameraModel's name. */
  model: string;
  hasCalibration: boolean;
  hasPosition: boolean;
}

export interface SetupStatus {
  team: number;
  name: string;
  source: NameSource;
  /** Whether constants.json has an entry for this robot. */
  committed: boolean;
  /**
   * The CameraModel whose settings the cameras use when constants.json has no entry for the robot.
   */
  model: string;
  cameras: CameraSetup[];
  restarting: boolean;
  error: string;
}

/** The CameraModels that are a specific camera, and the names people know them by. */
const MODELS: Record<string, string> = {
  THRIFTY_OV9281: 'ThriftyCam',
  ARDUCAM_OV9281: 'Arducam OV9281',
  ARDUCAM_OV2311: 'Arducam OV2311',
  ARDUCAM_OV9782: 'Arducam OV9782',
  INNOMAKER_OV9281: 'Innomaker OV9281',
  KAYETON_AR0234: 'KAYETON AR0234',
};

/** The models to choose from when USB doesn't say which one a camera is. */
export const MODEL_CHOICES: ReadonlyArray<{model: string; name: string}> =
  Object.entries(MODELS).map(([model, name]) => ({model, name}));

export function modelName(model: string): string {
  return MODELS[model] ?? (model === 'ARDUCAM_GENERIC' ? 'Arducam' : 'Unknown');
}

function str(value: unknown): string {
  return typeof value === 'string' ? value : '';
}

function parseCamera(entry: unknown): CameraSetup | null {
  if (typeof entry !== 'object' || entry === null) {
    return null;
  }
  const c = entry as Record<string, unknown>;
  // The JSON may leave out zeros and falses.
  return {
    camera: typeof c['camera_number'] === 'number' ? c['camera_number'] : 0,
    connected: c['connected'] === true,
    model: str(c['model']) || 'UNKNOWN',
    hasCalibration: c['has_calibration'] === true,
    hasPosition: c['has_position'] === true,
  };
}

/** Parses a RobotSetupStatus from /api/latest. */
export function parseSetup(message: unknown): SetupStatus | null {
  if (typeof message !== 'object' || message === null) {
    return null;
  }
  const m = message as Record<string, unknown>;
  const source = str(m['name_source']);
  const cameras = Array.isArray(m['cameras']) ? m['cameras'] : [];
  return {
    team: typeof m['team'] === 'number' ? m['team'] : 0,
    name: str(m['robot_name']),
    source: source === 'SAVED' || source === 'ROBOTNAME_FILE' ? source : 'NONE',
    committed: m['committed'] === true,
    model: str(m['camera_model']) || 'UNKNOWN',
    cameras: cameras
      .map(parseCamera)
      .filter((c): c is CameraSetup => c !== null),
    restarting: m['restarting'] === true,
    error: str(m['error']),
  };
}

/** Whether robot_setup would accept `name`.  This matches IsRobotName in robot_setup_lib.cc. */
export function isRobotName(name: string): boolean {
  return /^[A-Za-z0-9_-]{1,32}$/.test(name);
}

/** Whether a camera's USB IDs say which model it is. */
export function isIdentified(model: string): boolean {
  return model in MODELS;
}

/**
 * Whether to ask the user which model the cameras are.  That's when the constants don't have this
 * robot, and no connected camera's USB IDs say its model.
 */
export function asksModel(status: SetupStatus): boolean {
  return (
    !status.committed &&
    !status.cameras.some((c) => c.connected && isIdentified(c.model))
  );
}

/** Returns the next thing to do to set up the robot, in one line. */
export function guidance(status: SetupStatus): string {
  if (status.restarting) {
    return 'Restarting the cameras…';
  }
  if (status.source === 'NONE') {
    return 'Name this robot to get started.';
  }
  if (!status.committed) {
    return 'Video is ready. Calibrate each camera, then check in the constants.';
  }
  if (!status.cameras.every((c) => c.hasPosition)) {
    return 'Measure where each camera is on the robot.';
  }
  return 'This robot is set up.';
}

/** Returns a starting point for this robot's entry in constants.jinja2.json. */
export function constantsEntry(status: SetupStatus): string {
  const robot = `${status.team}-${status.name || 'name'}`;
  return `{
  "team": ${status.team},
  "robot_name": "${status.name || 'name'}",
  "data": {
    "calibration": [
      {% include 'frc/vision/constants/calibration_….json' %}
    ],
    "default_camera_stream_settings":
      {% include 'frc/vision/constants/camera_settings_${robot}.json' %}
  }
}`;
}
