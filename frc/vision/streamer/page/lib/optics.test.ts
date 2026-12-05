import {strict as assert} from 'node:assert';
import {test} from 'node:test';

import {
  boardFill,
  fieldOfViewDeg,
  hyperfocalM,
  imagePitch,
  inFocus,
  SENSORS,
} from './optics.js';

const near = (a: number, b: number, tolerance: number) =>
  assert.ok(Math.abs(a - b) < tolerance, `${a} is not ${b}`);

const sensor = (name: string) => SENSORS.find((s) => s.name === name)!;

test('an AR0234 behind a 3.3 mm f/1.1 lens is in focus from 1.65 m at 2 pixels of blur', () => {
  near(hyperfocalM(3.3, 1.1, 3.0, 2)!, 1.6533, 1e-4);
  near(hyperfocalM(3.3, 1.1, 3.0, 1)!, 3.3033, 1e-4);
  assert.equal(hyperfocalM(3.3, 0, 3.0, 2), null);
  // A 56 cm board there fills about a fifth of the width.
  near(boardFill(3.3, 3.0, 0.56, 1.6533, 1920), 0.194, 1e-3);
  near(fieldOfViewDeg(1100, 1920), 82.22, 0.01);
});

test("an image's pixels are the sensor's, unless it's scaled down", () => {
  assert.deepEqual(imagePitch(sensor('AR0234'), 1920, 1200), {
    pitchUm: 3.0,
    how: 'full',
  });
  // OV2311 cameras send 1600x1304.
  assert.equal(imagePitch(sensor('OV2311'), 1600, 1304).how, 'full');
  // Binned 2x2: twice the size.
  assert.deepEqual(imagePitch(sensor('AR0234'), 960, 600), {
    pitchUm: 6.0,
    how: 'scaled',
  });
  // Another shape: a crop of the sensor's own pixels.
  assert.deepEqual(imagePitch(sensor('AR0234'), 1600, 1200), {
    pitchUm: 3.0,
    how: 'cropped',
  });
});

test('focused at infinity it is sharp from H; at H, from H / 2; nearer, to a far limit', () => {
  const H = hyperfocalM(3.3, 1.1, 3.0, 2)!;
  assert.deepEqual(inFocus(H, 0), {nearM: H, farM: Infinity});
  near(inFocus(H, H).nearM, H / 2, 1e-9);
  assert.equal(inFocus(H, H).farM, Infinity);
  near(inFocus(H, 1).nearM, H / (H + 1), 1e-9);
  near(inFocus(H, 1).farM, H / (H - 1), 1e-9);
});
