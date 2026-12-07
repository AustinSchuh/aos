import {strict as assert} from 'node:assert';
import {test} from 'node:test';

import {
  numberOrNull,
  parsePageState,
  strings,
  takeKept,
  withPart,
} from './page_state.js';

test('the page state parses, or starts over', () => {
  assert.deepEqual(parsePageState(''), {v: 0});
  assert.deepEqual(parsePageState('nope'), {v: 0});
  assert.deepEqual(parsePageState('[1]'), {v: 0});
  assert.deepEqual(parsePageState('{"v":3,"focus":{"step":"near"}}'), {
    v: 3,
    focus: {step: 'near'},
  });
  assert.deepEqual(parsePageState('{"focus":1}'), {v: 0, focus: 1});
});

test('a change is a version on, and pages take the newest', () => {
  const start = parsePageState('');
  const mine = withPart(start, 'focus', {step: 'print'});
  assert.equal(mine.v, 1);
  assert.deepEqual(mine['focus'], {step: 'print'});
  // The robot's, from before my change: kept mine.
  assert.equal(takeKept(start, mine, true), false);
  assert.equal(takeKept(start, mine, false), false);
  // Another page's, newer: taken.
  const theirs = withPart(mine, 'focus', {step: 'focus'});
  assert.equal(takeKept(theirs, mine, true), true);
  // Both changed from the same version: the robot keeps the last sent, and
  // a page takes it once its own has gone.
  const other = withPart(start, 'focus', {step: 'lens'});
  assert.equal(takeKept(other, mine, true), false);
  assert.equal(takeKept(other, mine, false), true);
  // The same: nothing to take.
  assert.equal(takeKept(mine, mine, false), false);
});

test('parts read back as they were written, or empty', () => {
  assert.deepEqual(strings(['a', 1, 'b']), ['a', 'b']);
  assert.deepEqual(strings(undefined), []);
  assert.equal(numberOrNull(2.5), 2.5);
  assert.equal(numberOrNull(null), null);
  assert.equal(numberOrNull('2'), null);
});
