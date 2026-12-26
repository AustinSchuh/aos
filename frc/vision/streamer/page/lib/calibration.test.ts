import {strict as assert} from 'node:assert';
import {test} from 'node:test';

import {
  capturesToGo,
  finished,
  boardShape,
  boardShapeWords,
  uncertaintyAt,
  Board,
  boardProblem,
  Capture,
  coverage,
  directions,
  gainText,
  guidance,
  lightAdvice,
  meterPosition,
  parseSession,
  parseStatus,
  tiltLevel,
  pose,
  sameBoard,
} from './calibration.js';

// A /calibration Status, as /api/latest gives it.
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
};

// SQUARE is a board's outline, in order around it from its origin.  shift() and grow() move and
// scale an outline.  W is the image's width.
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
  // Say which way the target is.
  assert.equal(
    guidance({...status, verdict: 'MOVE_TO_NEW_POSE', captures: 3}, W).say,
    'Move up and left.',
  );
  // The first capture explains why the target is tilted.
  assert.match(
    guidance({...status, verdict: 'MOVE_TO_NEW_POSE'}, W).why,
    /focal length/,
  );
  const more = {
    ...status,
    verdict: 'MOVE_TO_NEW_POSE' as const,
    captures: 3,
  };
  assert.match(guidance(more, W).why, /^Match the tilt/);
  // Once the board is on the target, say to hold still.
  assert.equal(
    guidance({...status, verdict: 'HOLD_STILL', onTarget: 0.9}, W).say,
    'Hold still.',
  );
  // The board is nearly on the target.  Don't say that the pose is captured already.
  assert.equal(
    guidance(
      {
        ...status,
        verdict: 'MOVE_TO_NEW_POSE',
        captures: 3,
        onTarget: 0.7,
        targetOutline: status.boardOutline,
      },
      W,
    ).say,
    'Almost. Line up the edges.',
  );
  // After targetCaptures, it continues with the weakest spots.
  const past = parseStatus({
    ...STATUS,
    verdict: 'MOVE_TO_NEW_POSE',
    captures: 74,
    target_outline: shift(SQUARE, -300, -200),
    board_outline: SQUARE,
    worst_uncertainty_px: 0.8,
    good_px: 0.2,
    max_captures: 500,
    least_to_solve: 11,
    least_to_save: 21,
  })!;
  assert.equal(past.worstUncertaintyPx, 0.8);
  assert.equal(past.goodPx, 0.2);
  assert.equal(past.maxCaptures, 500);
  assert.equal(past.leastToSolve, 11);
  assert.equal(past.leastToSave, 21);
  assert.match(guidance(past, W).why, /weakest spots/);
  // A target that goes past the picture's edge is intentional, so explain why.
  assert.match(
    guidance({...past, targetOutline: shift(SQUARE, -900, 0)}, W).why,
    /out of the picture/,
  );
  // Once the calibration is good, say so, but keep guiding.
  const good = {...past, worstUncertaintyPx: 0.19};
  assert.match(guidance(good, W).why, /^Done\. Press Next, or keep going/);
  assert.equal(
    guidance(good, W, false, 1200, 'Save it').why,
    'Done. Save it, or keep going.',
  );
  assert.equal(guidance(good, W).say, guidance(past, W).say);
  assert.match(
    guidance({...good, verdict: 'TOO_FEW_CORNERS', corners: 0}, W).say,
    /^Done\. 74 captures/,
  );
  assert.match(
    guidance({...past, verdict: 'TARGET_REACHED', captures: 500}, W).why,
    /the most a session takes/,
  );
  // Check the camera's stored calibration, and the result of storing the solve.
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
  // Missing numbers are null, not 0.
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
  assert.equal(directions(SQUARE, shift(SQUARE, 300, 0), W), 'Move right.');
  assert.equal(directions(SQUARE, grow(SQUARE, 1.5), W), 'Move closer.');
  assert.equal(directions(SQUARE, grow(SQUARE, 0.6), W), 'Move farther away.');
  // The target's top edge is shorter, so its top is tilted away.
  const topAway = [550, 400, 850, 400, 900, 650, 500, 650];
  assert.equal(
    directions(SQUARE, topAway, W),
    'Tilt the top away from the camera.',
  );
  assert.equal(directions(SQUARE, shift(topAway, 0, 300), W), 'Move down.');
});

test('the tilt is by the poses, which the outlines hardly show', () => {
  const status = parseStatus({
    ...STATUS,
    verdict: 'HOLD_STILL',
    captures: 3,
    corners: 60,
    target_outline: SQUARE,
    board_outline: SQUARE,
    on_target: 0.7,
    tilt_right: 41,
    tilt_bottom: -15,
    in_focus_near_m: 0.83,
    nearest_m: 0.78,
  })!;
  const right = 'Tilt the right side away from the camera.';
  assert.equal(guidance(status, W).say, right);
  assert.equal(
    guidance(status, W, true).say,
    'Tilt the left side away from the camera.',
  );
  assert.equal(
    guidance({...status, tiltRight: 5}, W).say,
    'Tilt the top away from the camera.',
  );
  assert.equal(
    guidance({...status, tiltRight: 5, tiltBottom: 5}, W).say,
    'Hold still.',
  );
  // Moving to the target comes before tilting.
  assert.equal(
    guidance({...status, targetOutline: shift(SQUARE, 300, 0)}, W).say,
    'Move right.',
  );
  // The board is too close because its tilt is wrong, not because it's too near.
  const close = {...status, verdict: 'TOO_CLOSE' as const};
  assert.equal(guidance(close, W).say, `Too close. ${right}`);
  assert.equal(
    guidance({...close, onTarget: 0.2}, W).say,
    'Too close. Move the board back.',
  );
  assert.equal(
    guidance({...close, tiltRight: 0, tiltBottom: 0}, W).say,
    'Too close. Move the board back.',
  );
  assert.equal(parseStatus(STATUS)!.tiltRight, null);
});

test('the bubble is on the side to push back, and level when the words say so', () => {
  const status = parseStatus({
    ...STATUS,
    verdict: 'HOLD_STILL',
    captures: 3,
    corners: 60,
    target_outline: shift(SQUARE, -300, 0),
    board_outline: shift(SQUARE, -300, 0),
    on_target: 0.7,
    tilt_right: 30,
    tilt_bottom: -9,
  })!;
  const off = tiltLevel(status, W, 1088, false)!;
  assert.ok(Math.abs(off.x! - 30 / 45) < 1e-9);
  assert.ok(Math.abs(off.y! + 9 / 45) < 1e-9);
  assert.equal(off.level, false);
  assert.equal(off.text, 'Tilt the right side away from the camera.');
  // The target is up and to the left, so the level goes in the opposite corner.  Mirroring flips it
  // left to right.
  assert.equal(off.onRight, true);
  assert.equal(off.atBottom, true);
  const low = {...status, targetOutline: shift(SQUARE, -300, 300)};
  assert.equal(tiltLevel(low, W, 1088, false)!.atBottom, false);
  const flipped = tiltLevel(status, W, 1088, true)!;
  assert.ok(Math.abs(flipped.x! + 30 / 45) < 1e-9);
  assert.equal(flipped.y, off.y);
  assert.equal(flipped.onRight, false);
  // With a large error, the bubble is at the rim, in the same direction.
  const far = tiltLevel(
    {...status, tiltRight: 60, tiltBottom: 80},
    W,
    1088,
    false,
  )!;
  assert.ok(Math.abs(far.x! - 0.6) < 1e-9);
  assert.ok(Math.abs(far.y! - 0.8) < 1e-9);
  // The bubble is in the ring exactly when the guidance doesn't mention tilt.
  for (const [tiltRight, tiltBottom] of [
    [3, 4],
    [9, 7],
    [9, 9],
    [-12.1, 0],
    [0, 11.9],
  ]) {
    const s = {...status, tiltRight: tiltRight!, tiltBottom: tiltBottom!};
    const at = tiltLevel(s, W, 1088, false)!;
    assert.equal(at.level, Math.hypot(at.x!, at.y!) <= at.ring);
    assert.equal(at.level, !/^Tilt/.test(guidance(s, W).say));
  }
  // There's no bubble without a board, and no level without a target.
  assert.equal(
    tiltLevel({...status, tiltRight: null}, W, 1088, false)!.x,
    null,
  );
  assert.equal(
    tiltLevel({...status, targetOutline: null}, W, 1088, false),
    null,
  );
  // When the level is showing, the guidance refers to its marks.
  assert.match(
    guidance(status, W, false, 1200, 'Press Next', true).why,
    /every orange mark/,
  );
});

test('the level shows the turn and the distance, and says the worst of it', () => {
  const status = parseStatus({
    ...STATUS,
    verdict: 'HOLD_STILL',
    captures: 3,
    corners: 60,
    target_outline: SQUARE,
    board_outline: SQUARE,
    on_target: 0.7,
    tilt_right: 5,
    tilt_bottom: 0,
    turn: 25,
    away_m: -0.1,
    sharp_from_m: -0.2,
  })!;
  const at = (s = status, mirrored = false) => tiltLevel(s, W, 1088, mirrored)!;
  assert.equal(at().turn, 25);
  assert.equal(at().turned, false);
  assert.ok(Math.abs(at().away! + 0.25) < 1e-9);
  assert.equal(at().distant, false);
  assert.ok(Math.abs(at().blurredTo! + 0.5) < 1e-9);
  assert.equal(guidance(status, W).say, 'Turn it counterclockwise.');
  // When mirrored, the turn reverses, but the distance doesn't change.
  assert.equal(at(status, true).turn, -25);
  assert.equal(at(status, true).away, at().away);
  assert.equal(guidance(status, W, true).say, 'Turn it clockwise.');
  const near = {...status, turn: 3, awayM: -0.31};
  assert.equal(guidance(near, W).say, 'Move it back 30 cm.');
  assert.equal(
    guidance({...near, awayM: 0.14}, W).say,
    'Move it closer 15 cm.',
  );
  assert.equal(at(near).turned, true);
  // When it's too close, say to fix the worst error, but never to move closer.
  const close = {...near, verdict: 'TOO_CLOSE' as const};
  assert.equal(guidance(close, W).say, 'Too close. Move it back 30 cm.');
  assert.equal(
    guidance({...close, awayM: 0.3, tiltRight: 20}, W).say,
    'Too close. Tilt the right side away from the camera.',
  );
  assert.equal(
    guidance({...close, awayM: 0.3}, W).say,
    'Too close. Move the board back.',
  );
  // Everything is lined up here.  Nothing on the bar is too close to be in focus.
  const there = {...near, awayM: 0.07, sharpFromM: -0.6};
  assert.equal(at(there).distant, true);
  assert.equal(at(there).blurredTo, null);
  assert.equal(at(there).text, 'Lined up.');
  assert.equal(guidance(there, W).say, 'Hold still.');
  assert.equal(at({...near, awayM: 3}).away, 1);
});

test('directions are the screen’s, mirrored, and whichever way up the board is', () => {
  const right = shift(SQUARE, 300, 0);
  assert.equal(directions(SQUARE, right, W, true), 'Move left.');
  // The target's left edge is shorter in the image.  On a mirrored screen, that's the right edge.
  const leftAway = [500, 425, 900, 400, 900, 650, 500, 625];
  assert.equal(
    directions(SQUARE, leftAway, W),
    'Tilt the left side away from the camera.',
  );
  assert.equal(
    directions(SQUARE, leftAway, W, true),
    'Tilt the right side away from the camera.',
  );
  // When the board is upside down, its origin is at the bottom right.
  const upsideDown = [...SQUARE.slice(4), ...SQUARE.slice(0, 4)];
  const topAway = [550, 400, 850, 400, 900, 650, 500, 650];
  assert.equal(directions(upsideDown, SQUARE, W), null);
  assert.equal(
    directions(upsideDown, topAway, W),
    'Tilt the top away from the camera.',
  );
});

test('a board to turn on its side, either way, comes before where to', () => {
  const side = [825, 325, 825, 725, 575, 725, 575, 325];
  assert.equal(directions(SQUARE, side, W), 'Turn the board on its side.');
  assert.equal(
    directions(SQUARE, shift(side, 300, 0), W, true),
    'Turn the board on its side.',
  );
  assert.equal(
    directions(side, SQUARE, W),
    'Turn the board back, long side across.',
  );
  // Turning it onto its other side is just as good.
  const other = [...side.slice(4), ...side.slice(0, 4)];
  assert.equal(directions(other, side, W), null);
  assert.equal(directions(other, shift(side, 0, 200), W), 'Move down.');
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
  // Residuals are sent in hundredths of a pixel.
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

test('the uncertainty at a place in the image', () => {
  const map = [1, 2, 3, 4, 5, 6];
  assert.equal(uncertaintyAt(map, 3, 2, 0, 0), 1);
  assert.equal(uncertaintyAt(map, 3, 2, 0.99, 0.2), 3);
  assert.equal(uncertaintyAt(map, 3, 2, 0.5, 0.6), 5);
  assert.equal(uncertaintyAt(map, 3, 2, 1, 0.5), null);
  assert.equal(uncertaintyAt(map, 3, 2, 0.5, -0.1), null);
  assert.equal(uncertaintyAt([], 3, 2, 0.5, 0.5), null);
});

test('bad light is mentioned, and holds the pose until it is fixed', () => {
  const status = parseStatus({...STATUS, dim: 30, bad_light: true})!;
  assert.equal(lightAdvice({...status, badLight: false}), null);
  assert.match(lightAdvice(status)!, /too dark/);
  const held = guidance({...status, verdict: 'BAD_LIGHT'}, W);
  assert.equal(held.say, 'Too dark here.');
  assert.match(held.why, /same spot/);
});

test('a board bowed along its long side: its ends behind its middle', () => {
  const cells = boardShape([1.2, 0, 0], 14, 9);
  assert.equal(cells.length, 14 * 9);
  const at = (x: number, y: number) =>
    cells.find((c) => c.x === x && c.y === y)!.mm;
  assert.ok(at(0, 4) > 0.1 && at(13, 4) > 0.1 && at(6, 4) < -0.05);
  assert.ok(Math.abs(cells.reduce((sum, c) => sum + c.mm, 0)) < 1e-9);
  assert.match(boardShapeWords(cells), /corners are farther back/);
  assert.match(boardShapeWords(boardShape([-1.2, 0, 0], 14, 9)), /middle is/);
  assert.match(boardShapeWords(boardShape([0, 0, 0], 14, 9)), /level/);
  assert.deepEqual(boardShape([], 14, 9), []);
});

test('about how many captures are left, and when it is finished', () => {
  const at = (captures: number, worst: number | null) => ({
    ...parseStatus(STATUS)!,
    captures,
    targetCaptures: 40,
    worstUncertaintyPx: worst,
    goodPx: 0.5,
  });
  assert.equal(capturesToGo(at(4, 5)), null);
  assert.equal(capturesToGo(at(20, null)), null);
  assert.equal(capturesToGo(at(20, 4)), null);
  // These are from a real session.  It had 0.65 px at 50 captures, and got under 0.5 px at 80.
  const left = capturesToGo(at(50, 0.652))!;
  assert.ok(left > 25 && left < 45, String(left));
  // The error is good already, but there are too few captures to trust it.
  assert.equal(capturesToGo(at(30, 0.45)), 10);
  assert.equal(finished(at(30, 0.45)), false);
  assert.equal(finished(at(45, 0.49)), true);
  assert.equal(finished(at(80, 0.52)), false);
});
