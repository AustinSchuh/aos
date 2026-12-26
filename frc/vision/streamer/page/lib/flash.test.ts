import {strict as assert} from 'node:assert';
import {test} from 'node:test';

import {
  flashMatches,
  parseCameraFlash,
  parseDetectorCalibration,
} from './flash.js';
import {parseCalibration} from './intrinsics.js';

const STORED = {
  camera_id: '26-15',
  calibration: {
    camera_id: '26-15',
    intrinsics: [1000, 0, 800, 0, 1001, 600, 0, 0, 1],
    dist_coeffs: [0.1, -0.2, 0.01, 0.002],
    distortion_model: 'KANNALA_BRANDT',
    calibration_timestamp: 1796600000000000000,
    reprojection_error: 0.21,
  },
  write_timestamp_ns: 1796600100000000000,
};

test('a camera status says what its flash holds', () => {
  const flash = parseCameraFlash({
    device: '/dev/video0',
    kayeton: {stored: STORED},
  })!;
  assert.equal(flash.hasFlash, true);
  assert.equal(flash.cameraId, '26-15');
  assert.equal(flash.calibration?.fx, 1000);
  assert.equal(flash.calibration?.fy, 1001);
  assert.equal(flash.calibration?.cy, 600);
  assert.deepEqual(flash.calibration?.dist, [0.1, -0.2, 0.01, 0.002]);
  assert.equal(flash.calibration?.kannalaBrandt, true);
  assert.equal(flash.written?.getTime(), 1796600100000);
  assert.equal(flash.error, '');

  // Only a camera ID is stored.
  const idOnly = parseCameraFlash({
    kayeton: {stored: {camera_id: 'kayeton-26-01'}},
  })!;
  assert.equal(idOnly.cameraId, 'kayeton-26-01');
  assert.equal(idOnly.calibration, null);
  const empty = parseCameraFlash({kayeton: {}})!;
  assert.equal(empty.hasFlash, true);
  assert.equal(empty.cameraId, '');
  const bad = parseCameraFlash({kayeton: {stored_error: 'Data loss: CRC'}})!;
  assert.equal(bad.error, 'Data loss: CRC');
  // A camera that isn't a KAYETON has no flash.
  assert.equal(parseCameraFlash({device: '/dev/video2'})!.hasFlash, false);
  assert.equal(parseCameraFlash('nope'), null);
});

test("the flash is checked against the robot's calibration", () => {
  const flash = parseCameraFlash({kayeton: {stored: STORED}})!;
  const robot = parseCalibration({
    ...STORED.calibration,
    node_name: 'orin',
    camera_number: 0,
    // The flash stores floats, and the constants store doubles.
    intrinsics: [1000.00001, 0, 800, 0, 1001, 600, 0, 0, 1],
  });
  assert.equal(flashMatches(flash, robot), true);
  assert.equal(flashMatches(flash, {...robot!, cameraId: '26-14'}), false);
  assert.equal(
    flashMatches(flash, {...robot!, k: [999, 0, 800, 0, 1001, 600, 0, 0, 1]}),
    false,
  );
  assert.equal(flashMatches(flash, null), null);
  assert.equal(flashMatches(parseCameraFlash({kayeton: {}})!, robot), null);
});

test("a detector says whose calibration it's using, and why", () => {
  const flash = parseDetectorCalibration({
    source: 'CAMERA_FLASH',
    why: '',
    calibration: {
      camera_id: '26-00',
      calibration_timestamp: 1796644636531940994,
    },
  })!;
  assert.equal(flash.source, 'flash');
  assert.equal(flash.cameraId, '26-00');
  assert.equal(flash.date?.getTime(), 1796644636531);
  const constants = parseDetectorCalibration({
    why: 'the camera keeps no calibration in its flash',
    calibration: {camera_id: '26-05'},
  })!;
  assert.equal(constants.source, 'constants');
  assert.equal(constants.why, 'the camera keeps no calibration in its flash');
  assert.equal(parseDetectorCalibration(null), null);
});
