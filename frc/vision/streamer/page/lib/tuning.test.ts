import {strict as assert} from 'node:assert';
import {test} from 'node:test';

import {
  deltaEWord,
  gainOfCode,
  histogramBars,
  colorVerdict,
  gainVerdict,
  plainGainVerdict,
  longestShutterMs,
  motionBlurPx,
  parseSettings,
  parseTagIds,
  parseTuning,
  settingsJson,
  srgbEncode,
  pressCode,
  stepCode,
  Tag,
  tagCast,
  tagSheetUrl,
  tagWhiteOut,
} from './tuning.js';

const near = (a: number, b: number, tolerance: number) =>
  assert.ok(Math.abs(a - b) < tolerance, `${a} is not ${b}`);

test('gain codes are coarse doublings times the fine steps', () => {
  assert.equal(gainOfCode(0x00), 1);
  assert.equal(gainOfCode(0x10), 2);
  assert.equal(gainOfCode(0x20), 4);
  near(gainOfCode(0x3f), 8 * 1.822, 1e-9);
  // Values out of range are clamped.
  assert.equal(gainOfCode(-3), 1);
  near(gainOfCode(99), 8 * 1.822, 1e-9);
});

test('stepping the gain skips codes that give the same gain', () => {
  // Every code has a different gain, so this only moves by one.  0x3f is the highest code.
  assert.equal(stepCode(0x00, 1), 0x01);
  assert.equal(stepCode(0x20, -1), 0x1f);
  assert.equal(stepCode(0x00, -1), 0x00);
  assert.equal(stepCode(0x3f, 1), 0x3f);
});

const TAG: Tag = {
  id: 3,
  corners: [0, 0, 10, 0, 10, 10, 0, 10],
  sidePx: 10,
  // In the order Gr, R, B, Gb.  Above black, green is 400, red is 300 and blue is 200.
  white: [
    {mean: 442, p999: 460, saturated: 0},
    {mean: 342, p999: 360, saturated: 0},
    {mean: 242, p999: 260, saturated: 0},
    {mean: 442, p999: 460, saturated: 0},
  ],
  black: [
    {mean: 60, p999: 70, saturated: 0},
    {mean: 55, p999: 65, saturated: 0},
    {mean: 50, p999: 60, saturated: 0},
    {mean: 60, p999: 70, saturated: 0},
  ],
};

test('parses the status calibration_server sends', () => {
  const histogram = new Array<number>(192).fill(0);
  histogram[64 + 10] = 7;
  const status = parseTuning({
    raw: true,
    settings: {
      shutter_us: 1200,
      analog_gain_code: 0x1a,
      white_balance: [80, 64, 140],
      white_level: 900,
      color_matrix: [1, 0, 0, 0, 1, 0, 0, 0, 1],
      noise_filter: 1,
      sharpness: 0,
    },
    black: 41.5,
    black_measured: true,
    read_noise: 0.9,
    tags: [
      {
        id: 3,
        corners: [0, 0, 10, 0, 10, 10, 0, 10],
        side_px: 10,
        white: TAG.white,
        black: TAG.black,
      },
    ],
    histogram,
    white_fraction: [0.3, 0.42, 0.2],
    most_gain_code: 40,
    robot_most_gain_code: -1,
    chart_found: false,
    chart_captured: true,
    chart_error: [1, 2],
    verify: {
      frames: 50,
      done: false,
      tag_white: [200, 205, 210],
      contrast_to_noise: 80,
      jitter_px: 0.03,
      detections: 2,
    },
    saved: false,
  });
  assert.ok(status !== null);
  assert.equal(status.raw, true);
  assert.equal(status.settings.shutterUs, 1200);
  assert.equal(status.settings.analogGainCode, 0x1a);
  assert.deepEqual(status.settings.whiteBalance, [80, 64, 140]);
  assert.equal(status.settings.noiseFilter, 1);
  assert.equal(status.settings.colorMatrix?.length, 9);
  assert.equal(status.blackMeasured, true);
  assert.equal(status.tags.length, 1);
  assert.equal(status.tags[0]!.white[1].mean, 342);
  assert.equal(status.histogram.green[10], 7);
  assert.equal(status.histogram.red.length, 64);
  assert.equal(status.mostGainCode, 40);
  assert.equal(status.robotMostGainCode, null);
  assert.equal(status.chartCaptured, true);
  assert.equal(status.verify?.frames, 50);
  assert.deepEqual(status.verify?.tagWhite, [200, 205, 210]);
});

test('no tuning, nothing; missing fields, defaults', () => {
  assert.equal(parseTuning(undefined), null);
  const status = parseTuning({});
  assert.ok(status !== null);
  assert.equal(status.black, 42);
  assert.equal(status.verify, null);
  assert.equal(status.mostGainCode, null);
  assert.equal(status.histogram.blue.length, 64);
  const settings = parseSettings({color_matrix: [1, 2]});
  assert.equal(settings.colorMatrix, null);
  assert.deepEqual(settings.whiteBalance, [64, 64, 64]);
});

test('sends only what changed, and the factory matrix as empty', () => {
  assert.deepEqual(settingsJson({analogGainCode: 12}), {analog_gain_code: 12});
  assert.deepEqual(settingsJson({colorMatrix: null}), {color_matrix: []});
  assert.deepEqual(settingsJson({whiteBalance: [70.4, 64, 99.6]}), {
    white_balance: [70, 64, 100],
  });
  assert.deepEqual(settingsJson({shutterUs: 1499.6, noiseFilter: 0}), {
    shutter_us: 1500,
    noise_filter: 0,
  });
});

test('where tag white comes out, and how far from gray', () => {
  const settings = parseSettings({
    white_balance: [64, 64, 64],
    white_level: 400,
  });
  // Green is 400 above black, so a white level of 400 makes it full scale.
  near(tagWhiteOut(TAG, 42, settings), 255, 1e-9);
  near(
    tagWhiteOut(TAG, 42, {...settings, whiteLevel: 800}),
    255 * srgbEncode(0.5),
    1e-9,
  );
  const cast = tagCast(TAG, 42, [64, 64, 64]);
  near(cast.red, 0.75, 1e-9);
  near(cast.blue, 0.5, 1e-9);
  // After white balance, it's gray.
  const balanced = tagCast(TAG, 42, [(64 * 400) / 300, 64, 128]);
  near(balanced.red, 1, 1e-9);
  near(balanced.blue, 1, 1e-9);
});

test('histogram bars, square root of the tallest', () => {
  assert.deepEqual(histogramBars([0, 25, 100], 100), [0, 0.5, 1]);
  assert.deepEqual(histogramBars([0, 0], 0), [0, 0]);
});

test('a press of Brighter then Darker goes back, and stops at the ends', () => {
  const up = pressCode(0x24, 1);
  const change = gainOfCode(up) / gainOfCode(0x24);
  assert.ok(change > 1.05 && change < 1.3, `${change}`);
  assert.equal(pressCode(up, -1), 0x24);
  assert.equal(pressCode(0x3f, 1), 0x3f);
  assert.equal(pressCode(0x3e, 1), 0x3f);
  assert.equal(pressCode(0x00, -1), 0x00);
});

test('the longest shutter within the smear allowed', () => {
  const ms = longestShutterMs(3, 3, 1109, 2)!;
  assert.equal(ms, 1.8);
  assert.ok(motionBlurPx(3, 3, 1000 * ms, 1109) <= 2);
  assert.ok(motionBlurPx(3, 3, 1000 * (ms + 0.1), 1109) > 2);
  assert.equal(longestShutterMs(0, 3, 1109, 2), null);
  assert.equal(longestShutterMs(0.1, 5, 500, 2), 16);
});

test('the gain, said plainly, and when it can go no higher', () => {
  assert.equal(gainVerdict(0, 0, false, false, false).kind, 'warn');
  assert.match(gainVerdict(2, 0.7, true, false, false).say, /Measuring/);
  assert.equal(gainVerdict(2, 0.7, false, false, false).kind, 'ok');
  assert.match(gainVerdict(2, 0.9, false, false, false).say, /^Too bright/);
  assert.match(gainVerdict(2, 0.3, false, false, false).say, /^Too dark/);
  assert.match(
    gainVerdict(2, 0.3, false, true, false).say,
    /can't go any higher/,
  );
  assert.equal(gainVerdict(2, 0.3, false, false, true).kind, 'ok');
});

test('the colors, good or bad', () => {
  assert.match(colorVerdict(false, false, null, false).say, /^Hold up/);
  assert.match(colorVerdict(true, false, null, false).say, /^Looking/);
  assert.equal(colorVerdict(false, true, null, false).kind, 'warn');
  assert.match(colorVerdict(false, false, 9, false).say, /Fix the colors/);
  assert.match(colorVerdict(false, false, 9, true).say, /^Not good/);
  assert.match(colorVerdict(false, false, 4, true).say, /^Good/);
  assert.match(colorVerdict(false, false, 2, true).say, /^Great/);
});

test('motion blur, and ΔE in words', () => {
  // At 3 m/s, 2 m away, with a 1.5 ms shutter and a 1000 px focal length, it's 2.25 px.
  near(motionBlurPx(3, 2, 1500, 1000), 2.25, 1e-9);
  assert.equal(deltaEWord(2), 'good');
  assert.equal(deltaEWord(4), 'close');
  assert.equal(deltaEWord(9), 'off');
});

test('tag IDs to print, from what was typed', () => {
  assert.deepEqual(parseTagIds('3, 7'), [3, 7]);
  assert.deepEqual(parseTagIds('1-4 2 9'), [1, 2, 3, 4, 9]);
  assert.deepEqual(parseTagIds('x, -1, 586, 587, 999'), [586]);
  assert.deepEqual(parseTagIds('0-100').length, 32);
  assert.deepEqual(parseTagIds(''), []);
  assert.equal(tagSheetUrl(7), 'tags/apriltag_36h11_7.pdf');
});

test("a plain camera's gain, by its picture's tag white", () => {
  assert.match(plainGainVerdict(null, false, false).say, /can't see a tag/);
  assert.match(plainGainVerdict(205, true, false).say, /Measuring/);
  assert.equal(plainGainVerdict(205, false, false).kind, 'ok');
  assert.equal(plainGainVerdict(190, false, false).kind, 'ok');
  assert.match(plainGainVerdict(250, false, false).say, /^Too bright/);
  assert.match(plainGainVerdict(120, false, false).say, /^Too dark/);
  assert.match(plainGainVerdict(120, false, false).why, /205/);
  assert.match(plainGainVerdict(180, false, false).say, /^Too dark/);
  assert.match(plainGainVerdict(120, false, true).say, /can't go any higher/);
  const plain = parseTuning({
    plain: true,
    gain_min: 0,
    gain_max: 64,
    settings: {gain: 16},
  })!;
  assert.deepEqual(
    [plain.plain, plain.gainMax, plain.settings.gain],
    [true, 64, 16],
  );
  assert.equal(parseTuning({})!.plain, false);
  assert.deepEqual(settingsJson({gain: 20.4}), {gain: 20});
});
