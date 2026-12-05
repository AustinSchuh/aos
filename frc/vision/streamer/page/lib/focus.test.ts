import {strict as assert} from 'node:assert';
import {test} from 'node:test';

import {
  blurAt,
  facing,
  FocusTarget,
  parseFocusRecord,
  parseTargets,
  placeOf,
  printVerdict,
  sides,
  targetDistanceM,
} from './focus.js';

const near = (a: number, b: number, tolerance: number) =>
  assert.ok(Math.abs(a - b) < tolerance, `${a} is not ${b}`);

const TARGET: FocusTarget = {
  sheet: 0,
  markers: 2,
  x: 800,
  y: 650,
  radiusPx: 60,
  blurPx: 1.2,
  bestBlurPx: 1.1,
  distanceM: 1.65,
  tiltDeg: 0,
  turnDeg: 0,
  tipDeg: 0,
};

test('targets parse, the blur absent when it was not measured', () => {
  const [a, b] = parseTargets([
    {
      sheet: 2,
      markers: 2,
      x: 10,
      y: 20,
      has_blur: true,
      blur_px: 1.5,
      best_blur_px: 1.2,
      distance_m: 1.6,
    },
    {sheet: 3, markers: 1, has_blur: false},
  ]);
  assert.equal(a!.sheet, 2);
  assert.equal(a!.blurPx, 1.5);
  assert.equal(a!.bestBlurPx, 1.2);
  assert.equal(b!.blurPx, null);
  assert.equal(b!.bestBlurPx, null);
  assert.deepEqual(parseTargets(undefined), []);
  const record = parseFocusRecord({
    focus_m: 1.65,
    corner_blur_px: [1, 2, 3, 4],
  })!;
  assert.deepEqual(record.cornerBlurPx, [1, 2, 3, 4]);
  assert.equal(record.focusM, 1.65);
});

test('a target is in the middle, a corner, or neither', () => {
  assert.equal(placeOf(800, 650, 1600, 1300), 'middle');
  assert.equal(placeOf(200, 200, 1600, 1300), 'top left');
  assert.equal(placeOf(1400, 1100, 1600, 1300), 'bottom right');
  assert.equal(placeOf(800, 200, 1600, 1300), null);
});

test('opposite sides are compared, not each corner with the limit', () => {
  const square = sides({
    'top left': 2.4,
    'top right': 2.5,
    'bottom left': 2.5,
    'bottom right': 2.4,
  });
  assert.equal(square.tilted, false);
  assert.match(square.words, /square/);
  const tilted = sides({
    'top left': 1.6,
    'top right': 2.4,
    'bottom left': 1.5,
    'bottom right': 2.5,
  });
  assert.equal(tilted.tilted, true);
  assert.equal(
    tilted.words,
    'The right is 58% blurrier than the left: the lens is tilted.',
  );
  assert.match(sides({'top left': 1}).words, /each corner/);
});

test('each target is guided to face the camera, as far as the middle one', () => {
  assert.deepEqual(facing(TARGET, 1.65), []);
  assert.deepEqual(facing({...TARGET, turnDeg: 15, distanceM: 1.5}, 1.65), [
    'Turn it so its right side comes 15° nearer.',
    'Move it 15 cm farther, as far as the middle one.',
  ]);
  assert.deepEqual(facing({...TARGET, tipDeg: -12}, null), [
    'Tip it so its top comes 12° nearer.',
  ]);
});

test('blur against distance, and where to put the target', () => {
  // Focused at infinity, the blur allowed at the hyperfocal distance.
  near(blurAt(1.65, 0, 1.65, 2), 2, 1e-9);
  // Focused there, the blur allowed at infinity's stand-in and at half of it.
  near(blurAt(1e9, 1.65, 1.65, 2), 2, 1e-6);
  near(blurAt(0.825, 1.65, 1.65, 2), 2, 1e-9);
  assert.equal(targetDistanceM(1.65, 1.65), 1.65);
  assert.equal(targetDistanceM(0, 1.65), 6.6);
});

test('the print is checked by its measured marks', () => {
  assert.equal(printVerdict(150, 150).words, 'Printed true to size.');
  assert.match(printVerdict(145.5, 145.5).words, /Fit to page/);
  assert.match(printVerdict(149.4, 150.3).words, /Stretched 0.6%/);
  assert.equal(printVerdict(149.4, 150.3).reprint, false);
});
