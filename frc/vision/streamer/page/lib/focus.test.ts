import {strict as assert} from 'node:assert';
import {test} from 'node:test';

import {
  BLUR_CHART,
  blurAt,
  blurChart,
  facing,
  FocusTarget,
  median,
  nearCheck,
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
  yawDeg: 0,
  pitchDeg: 0,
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
    edge_blur_px: [1, 2, 3, 4],
  })!;
  assert.deepEqual(record.edgeBlurPx, [1, 2, 3, 4]);
  assert.equal(record.focusM, 1.65);
});

test('a target is in the middle, toward an edge, or neither', () => {
  assert.equal(placeOf(800, 650, 1600, 1300), 'middle');
  assert.equal(placeOf(200, 650, 1600, 1300), 'left');
  assert.equal(placeOf(1400, 700, 1600, 1300), 'right');
  assert.equal(placeOf(800, 200, 1600, 1300), 'top');
  assert.equal(placeOf(750, 1100, 1600, 1300), 'bottom');
  // A corner of the picture isn't at any edge.
  assert.equal(placeOf(200, 200, 1600, 1300), null);
});

test('opposite sides are compared, not each edge with the limit', () => {
  const square = sides({left: 2.4, right: 2.5, top: 2.5, bottom: 2.4});
  assert.equal(square.tilted, false);
  assert.match(square.words, /^All sides match/);
  const tilted = sides({left: 1.55, right: 2.45, top: 2, bottom: 2.1});
  assert.equal(tilted.tilted, true);
  assert.equal(
    tilted.words,
    'Crooked: the right is 58% blurrier than the left.',
  );
  assert.match(sides({left: 1}).words, /left edge .* right edge/);
});

test('one pair at a time: then a quarter turn for the other', () => {
  const across = sides({left: 2.4, right: 2.5});
  assert.equal(across.tilted, false);
  assert.equal(across.topBottom, null);
  assert.match(across.words, /^Left and right match\. Now turn the camera/);
  assert.match(sides({top: 2.4, bottom: 2.5}).words, /^Top and bottom match/);
  assert.equal(sides({left: 1.5, right: 2.4}).tilted, true);
});

test('each target is guided to face the camera, as far as the middle one', () => {
  assert.deepEqual(facing(TARGET, 1.65), []);
  assert.deepEqual(facing({...TARGET, yawDeg: -15, distanceM: 1.5}, 1.65), [
    'Turn its right side 15° closer.',
    'Move it 15 cm farther.',
  ]);
  assert.deepEqual(facing({...TARGET, pitchDeg: -12}, null), [
    'Tip its top 12° closer.',
  ]);
});

test('blur against distance, and where to put the target', () => {
  // Focused at infinity, the blur at the hyperfocal distance is the limit.
  near(blurAt(1.65, 0, 1.65, 2), 2, 1e-9);
  // Focused at the hyperfocal distance, the blur is at the limit very far away, and at half that
  // distance.
  near(blurAt(1e9, 1.65, 1.65, 2), 2, 1e-6);
  near(blurAt(0.825, 1.65, 1.65, 2), 2, 1e-9);
  assert.equal(targetDistanceM(1.65, 1.65), 1.65);
  assert.equal(targetDistanceM(0, 1.65), 6.6);
});

test('the print is checked by its measured marks', () => {
  assert.equal(printVerdict(150, 150).words, 'Printed at the right size.');
  assert.match(printVerdict(145.5, 145.5).words, /Fit to page/);
  assert.match(printVerdict(149.4, 150.3).words, /Stretched 0.6%/);
  assert.equal(printVerdict(149.4, 150.3).reprint, false);
});

test('the blur chart is log across, with infinity past a break', () => {
  const H = 3;
  const chart = blurChart(H, H, 2, H / 2, null, H);
  const tick = (label: string) => chart.ticks.find((t) => t.label === label)!.x;
  // On a log scale, every doubling is the same width.
  assert.ok(
    Math.abs(tick('1') - tick('0.5') - (tick('10') - tick('5'))) < 1e-9,
  );
  assert.ok(Math.abs(tick('2') - tick('1') - (tick('20') - tick('10'))) < 1e-9);
  // The lens is focused at H, so it's in focus from H / 2 to infinity.  The band goes past the
  // break in the axis, the blur at infinity is at the limit, and the target is at H.
  assert.equal(chart.hyperfocal!.label, 'H 3.00 m');
  assert.ok(Math.abs(chart.targetX! - chart.hyperfocal!.x) < 1e-9);
  assert.ok(chart.band!.x + chart.band!.width > BLUR_CHART.infinity);
  assert.ok(Math.abs(chart.infinityY - chart.limitY) < 1e-9);
  // Focused at infinity, the range in focus starts at H.
  const far = blurChart(0, H, 2, H, null, 4 * H);
  assert.equal(far.hyperfocal!.label, 'H 3.00 m');
  assert.ok(Math.abs(far.hyperfocal!.x - far.band!.x) < 1e-9);
  // There are ticks at 0.3 to 0.9, 1 to 9, and 10 and 20.
  assert.equal(chart.minorTicks.length, 7 + 9 + 2);
});

test("the middle of an edge's blurs shrugs off a flutter", () => {
  assert.equal(median([]), null);
  assert.equal(median([3.1, 9.4, 3.2]), 3.2);
  assert.equal(median([3, 4]), 3.5);
});

test('the near limit: where to hold the target, then whether it is sharp there', () => {
  assert.match(nearCheck(null, 0.83, null, 2).say, /^Hold a target 0\.83 m/);
  assert.equal(nearCheck(1.33, 0.83, 1, 2).say, 'Move it 50 cm closer.');
  assert.equal(nearCheck(0.63, 0.83, 1, 2).say, 'Move it 20 cm farther away.');
  const sharp = nearCheck(0.84, 0.83, 1.9, 2);
  assert.ok(sharp.good && !sharp.bad);
  const blurry = nearCheck(0.84, 0.83, 2.4, 2);
  assert.ok(blurry.bad && !blurry.good);
  assert.match(nearCheck(0.84, null, 1, 2).say, /Lens step/);
});
