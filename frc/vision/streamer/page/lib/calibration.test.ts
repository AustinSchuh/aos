import {strict as assert} from 'node:assert';
import {test} from 'node:test';

import {
  Board,
  boardProblem,
  Capture,
  coverage,
  directions,
  gainText,
  guidance,
  meterPosition,
  parseSession,
  parseStatus,
  pose,
  sameBoard,
  validationRows,
} from './calibration.js';

// What /api/latest gives for /calibration Status.
const STATUS = {
  session_id: 'test1',
  state: 'COLLECTING',
  camera: 2,
  verdict: 'TOO_FEW_CORNERS',
  corners: 0,
  min_corners: 15,
  captures: 0,
  target_captures: 70,
  error: '',
  session_sequence: 3,
};

const BOARD = {
  squares_x: 14,
  squares_y: 9,
  square_length: 0.04,
  marker_length: 0.03,
  dictionary: 'DICT_5X5_100',
}; // The board, and boards moved from it: outlines around from its origin's corner.
const W = 1456;
const SQUARE = [500, 400, 900, 400, 900, 650, 500, 650];
const shift = (xy: number[], dx: number, dy: number) =>
  xy.map((v, i) => v + (i % 2 ? dy : dx));
const grow = (xy: number[], k: number) => {
  const cx = (xy[0]! + xy[2]!) / 2;
  const cy = (xy[1]! + xy[5]!) / 2;
  return xy.map((v, i) => (i % 2 ? cy + (v - cy) * k : cx + (v - cx) * k));
};

test('a status says what to do', () => {
  const status = parseStatus({
    ...STATUS,
    uncertainty_px: 0.31,
    view_gain: 0.042,
    min_gain: 0.005,
    motion_px: 0.4,
    still: true,
    target_outline: shift(SQUARE, -300, -200),
    board_outline: SQUARE,
    on_target: 0.1,
  })!;
  assert.equal(status.state, 'COLLECTING');
  assert.equal(status.camera, 2);
  assert.equal(status.sessionSequence, 3);
  assert.equal(status.uncertaintyPx, 0.31);
  assert.equal(status.viewGain, 0.042);
  assert.equal(status.still, true);
  assert.equal(status.targetOutline?.length, 8);
  assert.equal(guidance(status, W).say, 'Show the camera the board.');
  assert.match(
    guidance({...status, corners: 9}, W).why,
    /Found 9 corners; need 15/,
  );
  // Toward the target, in words.
  assert.equal(
    guidance({...status, verdict: 'MOVE_TO_NEW_POSE', captures: 3}, W).say,
    'Move the board up and left on the screen.',
  );
  // The first capture says why it's tilted.
  assert.match(
    guidance({...status, verdict: 'MOVE_TO_NEW_POSE'}, W).why,
    /focal length/,
  );
  // On it: hold.
  assert.equal(
    guidance({...status, verdict: 'HOLD_STILL', onTarget: 0.9}, W).say,
    'Hold still.',
  );
  // Past the captures asked for, it goes on for where it's worst.
  const past = parseStatus({
    ...STATUS,
    verdict: 'MOVE_TO_NEW_POSE',
    captures: 74,
    target_outline: shift(SQUARE, -300, -200),
    board_outline: SQUARE,
    worst_uncertainty_px: 0.8,
    good_px: 0.2,
    max_captures: 500,
  })!;
  assert.equal(past.worstUncertaintyPx, 0.8);
  assert.equal(past.goodPx, 0.2);
  assert.equal(past.maxCaptures, 500);
  assert.match(guidance(past, W).why, /least known/);
  assert.match(
    guidance({...past, verdict: 'TARGET_REACHED'}, W).say,
    /worst of the image is good/,
  );
  assert.match(
    guidance({...past, verdict: 'TARGET_REACHED', captures: 500}, W).say,
    /the most a session takes/,
  );
  // The flash: what's stored on the camera, and how storing the solve went.
  const flashing = parseStatus({
    ...STATUS,
    flash_state: 'FAILED',
    flash_error: "didn't say",
    camera_has_flash: true,
    stored_camera_id: 'kayeton-26-01',
    stored_calibration_timestamp: 1796600000000000000,
  })!;
  assert.equal(flashing.flashState, 'FAILED');
  assert.equal(flashing.flashError, "didn't say");
  assert.equal(flashing.cameraHasFlash, true);
  assert.equal(flashing.storedCameraId, 'kayeton-26-01');
  assert.equal(flashing.storedCalibrationDate?.getTime(), 1796600000000);
  // Absent, they're null, not 0.
  const bare = parseStatus(STATUS)!;
  assert.equal(bare.flashState, 'NONE');
  assert.equal(bare.cameraHasFlash, false);
  assert.equal(bare.storedCalibrationDate, null);
  assert.equal(bare.worstUncertaintyPx, null);
  assert.equal(bare.uncertaintyPx, null);
  assert.equal(bare.viewGain, null);
  assert.equal(bare.targetOutline, null);
  assert.equal(parseStatus('nope'), null);
});

test('directions say which way, how near, and which edge to tilt', () => {
  assert.equal(directions(SQUARE, SQUARE, W), null);
  assert.equal(
    directions(SQUARE, shift(SQUARE, 300, 0), W),
    'Move the board right on the screen.',
  );
  assert.equal(
    directions(SQUARE, grow(SQUARE, 1.5), W),
    'Move the board closer.',
  );
  assert.equal(
    directions(SQUARE, grow(SQUARE, 0.6), W),
    'Move the board farther away.',
  );
  // Its top edge shorter: the top tipped away.
  const topAway = [550, 400, 850, 400, 900, 650, 500, 650];
  assert.equal(
    directions(SQUARE, topAway, W),
    'Tilt the top away from the camera.',
  );
  assert.equal(
    directions(SQUARE, shift(topAway, 0, 300), W),
    'Move the board down on the screen, and tilt the top away from the camera.',
  );
});

test('the meter and the live gain read in pixels and percent', () => {
  assert.equal(meterPosition(10), 0);
  assert.equal(meterPosition(100), 0);
  assert.equal(meterPosition(0.07), 1);
  assert.ok(meterPosition(0.1) > meterPosition(0.2));
  assert.equal(gainText(0.042), '−4.2%');
  assert.equal(gainText(0.25), '−25%');
  assert.equal(gainText(null), '–');
});

test('a session parses, solve and all', () => {
  const session = parseSession({
    session_id: 'test1',
    state: 'SOLVED',
    camera: 2,
    camera_id: '25-11',
    image_width: 1600,
    image_height: 1304,
    board: BOARD,
    board_image_path: '/calibration/board.png?v=1',
    boards: [{name: '14x9', board: BOARD, preset: true}],
    target_captures: 70,
    captures: [
      {
        monotonic_timestamp_ns: 5,
        corners: [{x: 10.5, y: 20.25, id: 3}],
        rvec: [0, 0, 0],
        tvec: [0, 0, 1],
        uncertainty_px: 2.5,
      },
    ],
    uncertainty_map: [1, 2, 3, 4, 5, 6],
    uncertainty_grid_x: 3,
    uncertainty_grid_y: 2,
    current: {
      node_name: 'orin',
      camera_number: 2,
      intrinsics: [1000, 0, 800, 0, 1000, 650, 0, 0, 1],
      dist_coeffs: [0.1, 0, 0, 0, 0],
    },
    solve: {
      calibration: {
        node_name: 'orin',
        camera_number: 2,
        intrinsics: [1001, 0, 801, 0, 1001, 651, 0, 0, 1],
      },
      reprojection_error: 0.3,
      capture_errors: [0.3],
      residuals: [{residuals: [{dx: 25, dy: -50}]}],
      valid: true,
      captures: 1,
    },
  })!;
  assert.equal(session.cameraId, '25-11');
  assert.deepEqual(session.board, {
    squaresX: 14,
    squaresY: 9,
    squareLength: 0.04,
    markerLength: 0.03,
    dictionary: 'DICT_5X5_100',
  });
  assert.equal(session.boards[0]!.preset, true);
  assert.deepEqual(session.captures[0]!.corners, [{x: 10.5, y: 20.25, id: 3}]);
  assert.equal(session.current!.fx, 1000);
  assert.equal(session.solve!.calibration!.fx, 1001);
  // Hundredths of a pixel.
  assert.deepEqual(session.solve!.residuals, [[{dx: 0.25, dy: -0.5}]]);
  assert.equal(session.solve!.valid, true);
  assert.equal(session.captures[0]!.uncertaintyPx, 2.5);
  assert.deepEqual(session.uncertaintyMap, [1, 2, 3, 4, 5, 6]);
  assert.equal(session.gridX, 3);
  assert.equal(session.gridY, 2);
});

test('boards are checked as calibration_server checks them', () => {
  const board: Board = {
    squaresX: 14,
    squaresY: 9,
    squareLength: 0.04,
    markerLength: 0.03,
    dictionary: 'DICT_5X5_100',
  };
  assert.equal(boardProblem(board), null);
  assert.match(boardProblem({...board, squaresX: 2})!, /3×3/);
  assert.match(boardProblem({...board, markerLength: 0.04})!, /smaller/);
  assert.match(boardProblem({...board, dictionary: 'DICT_9X9'})!, /No ArUco/);
  assert.match(
    boardProblem({...board, squaresX: 15, squaresY: 15})!,
    /112 markers/,
  );
  assert.ok(sameBoard(board, {...board}));
  assert.ok(!sameBoard(board, {...board, squaresX: 13}));
});

function capture(points: [number, number][], rvec = [0, 0, 0]): Capture {
  return {
    timestampNs: 0,
    corners: points.map(([x, y], id) => ({x, y, id})),
    rvec,
    tvec: [0, 0, 2],
    uncertaintyPx: 0,
  };
}

test('coverage counts captures, not corners', () => {
  const counts = coverage(
    [
      capture([
        [10, 10],
        [20, 20],
        [150, 90],
      ]),
      capture([[15, 15]]),
    ],
    200,
    100,
    2,
    1,
  );
  assert.deepEqual(counts, [2, 1]);
});

test('a pose has a distance and a tilt', () => {
  assert.deepEqual(pose(capture([])), {distance: 2, tiltDeg: 0});
  const tilted = pose(capture([], [Math.PI / 6, 0, 0]));
  assert.ok(Math.abs(tilted.tiltDeg - 30) < 1e-9);
});

test('validation lines up each measure across calibrations', () => {
  const result = (measure: string, median: number) => ({
    check: 'RIGIDITY',
    measure,
    frames: 10,
    median,
    worst: median * 2,
    columns: 2,
    rows: 1,
    means: [median, -1],
  });
  const session = parseSession({
    validation: [
      {name: 'current', results: [result('mm', 3), result('deg', 0.5)]},
      {name: 'solved', results: [result('mm', 1)]},
    ],
    checks: ['RIGIDITY'],
  })!;
  assert.deepEqual(session.checks, ['RIGIDITY']);
  const rows = validationRows(session.validation);
  assert.equal(rows.length, 2);
  assert.equal(rows[0]!.measure, 'mm');
  assert.equal(rows[0]!.byLens[0]!.median, 3);
  assert.equal(rows[0]!.byLens[1]!.median, 1);
  assert.equal(rows[1]!.byLens[1], null);
  assert.deepEqual(rows[0]!.byLens[0]!.means, [3, -1]);
});
