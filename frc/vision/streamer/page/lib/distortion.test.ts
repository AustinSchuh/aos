import {strict as assert} from 'node:assert';
import {test} from 'node:test';

import {
  displacement,
  displacementField,
  imageSize,
  sharedMax,
  distort,
  fieldOfView,
  ray,
  Lens,
  undistort,
  offAxisDeg,
} from './distortion.js';

// Camera 0 of the test robot (team 0).  This is a rational model with large terms.
const RATIONAL: Lens = {
  fx: 957.48346,
  fy: 957.3993,
  cx: 706.72394,
  cy: 520.59955,
  dist: [
    14.946887, 21.288757, 0.00048430284, 0.00064143946, 19.788067, 14.776229,
    18.951693, 20.182613,
  ],
};

test('no coefficients move nothing', () => {
  const lens: Lens = {fx: 1000, fy: 1000, cx: 800, cy: 650, dist: []};
  assert.deepEqual(displacement(lens, 10, 1200), [0, 0]);
});

test('undistort inverts distort', () => {
  for (const [x, y] of [
    [0, 0],
    [0.3, -0.2],
    [-0.4, 0.35],
  ] as [number, number][]) {
    const [xd, yd] = distort(RATIONAL.dist, x, y);
    const back = undistort(RATIONAL.dist, xd, yd);
    assert.ok(back !== null);
    assert.ok(Math.abs(back[0] - x) < 1e-9 && Math.abs(back[1] - y) < 1e-9);
  }
});

test('barrel distortion moves the corners out', () => {
  // k1 < 0 pulls the image in, so undistorting pushes each corner away from the center.
  const lens: Lens = {fx: 1000, fy: 1000, cx: 800, cy: 650, dist: [-0.05]};
  const d = displacement(lens, 0, 0);
  assert.ok(d !== null);
  assert.ok(d[0] < 0 && d[1] < 0);
  assert.deepEqual(displacement(lens, 800, 650), [0, 0]);
});

test('the field covers the image, and finds the largest move', () => {
  const lens: Lens = {fx: 1000, fy: 1000, cx: 800, cy: 650, dist: [-0.05]};
  const field = displacementField(lens, 1600, 1300, 4, 2);
  assert.equal(field.dx.length, 8);
  const corner = displacement(lens, 200, 325)!;
  assert.ok(Math.abs(field.dx[0]! - corner[0]) < 1e-9);
  assert.ok(Math.abs(field.max - Math.hypot(...corner)) < 1e-9);
});

test('the maps share the largest move of any of them', () => {
  const mild: Lens = {fx: 1000, fy: 1000, cx: 800, cy: 650, dist: [-0.01]};
  const strong: Lens = {...mild, dist: [-0.05]};
  const max = sharedMax([mild, strong], 1600, 1300);
  assert.ok(max > 0);
  assert.equal(max, sharedMax([strong], 1600, 1300));
  assert.ok(sharedMax([mild], 1600, 1300) < max);
  assert.equal(sharedMax([], null, null), 0);
});

test('without a size, the principal point is the middle', () => {
  const lens: Lens = {fx: 1000, fy: 1000, cx: 800.4, cy: 650.2, dist: []};
  assert.deepEqual(imageSize(lens, null, null), [1601, 1300]);
  assert.deepEqual(imageSize(lens, 1600, 1304), [1600, 1304]);
});

test('kannala-brandt distorts by the angle, and inverts', () => {
  // Without coefficients, a point 45 degrees off the axis lands at a radius of pi / 4.
  const [xd, yd] = distort([], 1, 0, true);
  assert.ok(Math.abs(xd - Math.PI / 4) < 1e-12);
  assert.equal(yd, 0);
  const dist = [0.025, 0.001, 0.004, -0.002];
  for (const [x, y] of [
    [0.3, -0.2],
    [2.5, 1.5],
  ] as [number, number][]) {
    const [dx, dy] = distort(dist, x, y, true);
    const back = undistort(dist, dx, dy, true);
    assert.ok(back !== null);
    assert.ok(Math.abs(back[0] - x) < 1e-6 && Math.abs(back[1] - y) < 1e-6);
  }
  // This wide lens's corners are 80 degrees off the axis.
  const lens: Lens = {
    fx: 648,
    fy: 648,
    cx: 766,
    cy: 557,
    dist,
    kannalaBrandt: true,
  };
  assert.ok(Math.abs(offAxisDeg(lens, 0, 0)! - 79.5) < 0.1);
  assert.ok(displacement(lens, 0, 0) !== null);
});

test('a pinhole sees 2·atan(w/2f) across', () => {
  const lens: Lens = {fx: 800, fy: 800, cx: 800, cy: 600, dist: []};
  const fov = fieldOfView(lens, 1600, 1200);
  const expect = (half: number) => (2 * Math.atan(half / 800) * 180) / Math.PI;
  assert.ok(Math.abs(fov.horizontal! - 90) < 1e-9);
  assert.ok(Math.abs(fov.vertical! - expect(600)) < 1e-9);
  assert.ok(Math.abs(fov.diagonal! - expect(1000)) < 1e-9);
});

test('Kannala-Brandt with no terms is equidistant', () => {
  // The radius is f θ.  So with f = 800 px, the 800 px on each side of the center are 1 rad.
  const lens: Lens = {
    fx: 800,
    fy: 800,
    cx: 800,
    cy: 600,
    dist: [],
    kannalaBrandt: true,
  };
  const fov = fieldOfView(lens, 1600, 1200);
  assert.ok(Math.abs(fov.horizontal! - (2 * 180) / Math.PI) < 1e-6);
});

test('barrel distortion widens the field of view', () => {
  const pinhole: Lens = {fx: 1000, fy: 1000, cx: 800, cy: 650, dist: []};
  const barrel: Lens = {...pinhole, dist: [-0.05]};
  assert.ok(
    fieldOfView(barrel, 1600, 1300).horizontal! >
      fieldOfView(pinhole, 1600, 1300).horizontal!,
  );
});

test('Kannala-Brandt rays invert distort', () => {
  const lens: Lens = {
    fx: 900,
    fy: 900,
    cx: 800,
    cy: 600,
    dist: [0.05, -0.01, 0.002, -0.0005],
    kannalaBrandt: true,
  };
  const r = ray(lens, 100, 200)!;
  const [x, y] = distort(lens.dist, r[0] / r[2], r[1] / r[2], true);
  assert.ok(Math.abs(x * lens.fx + lens.cx - 100) < 1e-6);
  assert.ok(Math.abs(y * lens.fy + lens.cy - 200) < 1e-6);
});

test('a wide fisheye is measured against an ideal fisheye, not a pinhole', () => {
  // Camera 0 of orin-1868-1, a KAYETON with a 109 degree lens.
  const lens = {
    fx: 1108.9,
    fy: 1107.5,
    cx: 967.0,
    cy: 560.3,
    dist: [-0.1237, 0.0398, -0.0232, 0.0054],
    kannalaBrandt: true,
  };
  // Compared to a pinhole camera, the bottom left corner would be off by 1934 px.
  const corner = displacement(lens, 0, 1200)!;
  assert.ok(Math.abs(Math.hypot(...corner) - 200) < 3, `${corner}`);
  assert.ok(corner[0] < 0 && corner[1] > 0, 'outward');
  assert.ok(Math.abs(offAxisDeg(lens, 0, 1200)! - 70.3) < 0.2);
  // An ideal fisheye has no displacement anywhere.  No lens has any at its center.
  const ideal = {...lens, dist: [0, 0, 0, 0]};
  assert.ok(Math.hypot(...displacement(ideal, 0, 1200)!) < 1e-6);
  assert.ok(Math.hypot(...displacement(lens, 967, 560.3)!) < 1e-6);
});
