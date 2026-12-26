import {strict as assert} from 'node:assert';
import {test} from 'node:test';

import {parseStamp, stampLine} from './stamp.js';

const COMMIT = 'd7fed95adbef38f48bc9567ff9f6148ffc6e1438';

test('a stamp is a branch, a commit, and whether it was modified', () => {
  assert.deepEqual(
    parseStamp({branch: 'vision-ui', commit: COMMIT, modified: false}),
    {branch: 'vision-ui', commit: COMMIT, modified: false},
  );
  assert.equal(parseStamp(null), null);
  assert.equal(parseStamp('vision-ui'), null);
  assert.equal(parseStamp({branch: 'vision-ui', commit: COMMIT}), null);
  assert.equal(
    parseStamp({branch: 'vision-ui', commit: 7, modified: false}),
    null,
  );
});

test('a stamp is told as the branch and the short commit', () => {
  assert.equal(
    stampLine({branch: 'vision-ui', commit: COMMIT, modified: false}),
    'vision-ui @ d7fed95ad',
  );
  assert.equal(
    stampLine({branch: 'vision-ui', commit: COMMIT, modified: true}),
    'vision-ui @ d7fed95ad+',
  );
  assert.equal(
    stampLine({branch: 'unknown', commit: 'unknown', modified: false}),
    'unknown @ unknown',
  );
});
