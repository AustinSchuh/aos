import {strict as assert} from 'node:assert';
import {test} from 'node:test';

import {
  asksModel,
  constantsEntry,
  guidance,
  isRobotName,
  modelName,
  parseSetup,
  SetupStatus,
} from './setup.js';

const status = (message: Record<string, unknown>): SetupStatus =>
  parseSetup(message)!;

test('a new robot, with what is zero left out', () => {
  const s = status({
    team: 3310,
    robot_name: '',
    cameras: [{connected: true, model: 'ARDUCAM_GENERIC'}, {camera_number: 1}],
  });
  assert.equal(s.source, 'NONE');
  assert.equal(s.committed, false);
  assert.deepEqual(s.cameras, [
    {
      camera: 0,
      connected: true,
      model: 'ARDUCAM_GENERIC',
      hasCalibration: false,
      hasPosition: false,
    },
    {
      camera: 1,
      connected: false,
      model: 'UNKNOWN',
      hasCalibration: false,
      hasPosition: false,
    },
  ]);
  assert.equal(guidance(s), 'Name this robot to get started.');
  assert.equal(parseSetup(null), null);
});

test('asks for the model only when nothing else says', () => {
  const cameras = (model: string, connected = true) => [{model, connected}];
  assert.equal(asksModel(status({cameras: cameras('ARDUCAM_GENERIC')})), true);
  assert.equal(asksModel(status({cameras: cameras('UNKNOWN')})), true);
  assert.equal(asksModel(status({cameras: []})), true);
  assert.equal(asksModel(status({cameras: cameras('KAYETON_AR0234')})), false);
  assert.equal(
    asksModel(status({cameras: cameras('UNKNOWN'), committed: true})),
    false,
  );
});

test('the guidance follows what is missing', () => {
  const named = {robot_name: 'a', name_source: 'SAVED'};
  assert.match(guidance(status(named)), /^Video is ready/);
  const committed = {...named, committed: true};
  assert.match(
    guidance(status({...committed, cameras: [{has_calibration: true}]})),
    /^Measure where/,
  );
  assert.equal(
    guidance(status({...committed, cameras: [{has_position: true}]})),
    'This robot is set up.',
  );
  assert.match(
    guidance(status({...committed, restarting: true})),
    /^Restarting/,
  );
});

test('robot names', () => {
  for (const name of ['kayeton', 'bot-1', 'A_2']) {
    assert.ok(isRobotName(name), name);
  }
  for (const name of ['', 'a b', '../a', 'a'.repeat(33)]) {
    assert.ok(!isRobotName(name), name);
  }
});

test('models and the entry to check in', () => {
  assert.equal(modelName('KAYETON_AR0234'), 'KAYETON AR0234');
  assert.equal(modelName('ARDUCAM_GENERIC'), 'Arducam');
  assert.equal(modelName('SOMETHING'), 'Unknown');
  const entry = constantsEntry(status({team: 3310, robot_name: 'comp'}));
  assert.match(entry, /"team": 3310/);
  assert.match(entry, /camera_settings_3310-comp\.json/);
});
