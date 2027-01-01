import assert from 'node:assert/strict';
import { mkdtempSync, readdirSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { after, test } from 'node:test';
import { listRuns, loadRun } from '../../shared/src/dataset.mjs';
import { engineNames, loadEngine } from '../../shared/src/engines.mjs';
import { fitVehicle } from '../../shared/src/fit.mjs';
import { replayWindow } from '../../shared/src/replay.mjs';
import { describeCar, STEERING_LOCK } from '../src/car.mjs';
import { importRecording } from '../src/import.mjs';
import { compact, specs } from '../src/specs.mjs';

const car = JSON.parse(readFileSync(new URL('../car.json', import.meta.url), 'utf8'));
const protocol = JSON.parse(readFileSync(new URL('../protocol.json', import.meta.url), 'utf8'));
const desc = describeCar(car);
const folder = mkdtempSync(join(tmpdir(), 'track-'));
after(() => rmSync(folder, { recursive: true }));

const NAMES = [
  'time', 'handwheelAngle', 'throttle', 'brake', 'clutch', 'engineSpeed', 'vxCG', 'vyCG', 'yawAngle', 'yawRate',
  'deflectionFL', 'deflectionFR', 'deflectionRL', 'deflectionRR', 'velAccuracy_north', 'velAccuracy_east', 'orientAccuracy_heading',
];
const DEGREES = 180 / Math.PI;

// A drive laid out as the repository's files are: steady, faster, slower on
// the brakes, a steady left turn at 6 m/s², and 4 s without the brake signal.
function recording(path) {
  const rows = ['Event: none', '', NAMES.join(','), NAMES.map(() => 's').join(',')];
  let v = 30;
  let heading = 0;
  for (let i = 0; i < 30000; i++) {
    const t = i / 1000;
    const phase = t < 6 ? 'steady' : t < 12.5 ? 'faster' : t < 16.5 ? 'slower' : t < 22 ? 'left' : t < 26 ? 'lost' : 'steady';
    const ax = { faster: 1.5, slower: -5 }[phase] ?? 0;
    const turn = phase === 'left' ? 6 / v : 0;
    v += ax / 1000;
    heading += turn / 1000;
    const lean = phase === 'left' ? 0.005 : 0;
    rows.push([
      t.toFixed(3), phase === 'left' ? 40 : 2, { steady: 20, faster: 90, left: 20 }[phase] ?? 0, phase === 'lost' ? 'NaN' : phase === 'slower' ? 95 : 0, 0,
      ((v / desc.wheels[2].rollingRadius) * desc.gears[2].ratio * 60) / (2 * Math.PI), v, 0, heading * DEGREES, turn * DEGREES,
      lean, -lean, lean * 0.75, -lean * 0.75, 0.01, 0.01, 0.1,
    ].join(','));
  }
  writeFileSync(path, `${rows.join('\n')}\n`);
}

const path = join(folder, 'recording.csv');
recording(path);
const counts = await importRecording(path, { id: 'a', split: 'train' }, car, desc, folder);
await importRecording(path, { id: 'b', split: 'validation' }, car, desc, folder);
const runs = listRuns(folder)[desc.id].map(loadRun);
const only = (scenario) => runs.find((r) => r.meta.scenario === scenario);
const middle = (run, name) => run.state.col[name][run.state.n >> 1];

test('a recording becomes runs by what the car does, without what was not recorded', () => {
  for (const scenario of ['accelerating', 'braking', 'cornering']) assert.ok(counts[scenario] > 0, scenario);
  const [lost, ends] = [22, 26];
  for (const { meta } of runs) {
    const from = Number(/__(\d+)s$/.exec(meta.run_id)[1]);
    assert.ok(from + 3 <= lost + 1 || from >= ends - 1, `${meta.run_id} is not in the gap`);
  }
});

test('its signs and units are the dataset\'s', () => {
  const turn = only('cornering');
  assert.ok(Math.abs(middle(turn, 'ay') - 6) < 0.1, 'left is positive, m/s²');
  assert.ok(Math.abs(middle(turn, 'yaw_rate') - 6 / middle(turn, 'vx')) < 1e-3, 'rad/s');
  assert.ok(Math.abs(middle(turn, 'steering') - 38 / STEERING_LOCK) < 1e-3, 'straight ahead is taken out');
  assert.ok(middle(turn, 'roll') > 0.01, 'leans to the right of a left turn');
  assert.ok(middle(turn, 'fl_omega') < middle(turn, 'fr_omega'), 'the outer wheel turns faster');
  assert.equal(middle(turn, 'gear'), 3);
});

test('how hard it brakes is taken from how hard it slows', () => {
  const braking = middle(only('braking'), 'braking');
  assert.ok(braking > 0.2 && braking < 5 / 9.81, `${braking}: 5 m/s², less what the air and the engine do`);
  assert.equal(middle(only('accelerating'), 'braking'), 0);
});

test('a car that shifts by the driver gets the gear and the clutch; another does not', () => {
  const run = only('accelerating');
  const calls = [];
  const fake = {
    gear: (...a) => calls.push(a), reset() {}, step() {},
    sample: (out) => { out.quat = [0, 0, 0, 1]; },
  };
  const win = { run, t0: 0, t1: 0.1 };
  replayWindow(fake, desc, win, ['vx'], { dt: 1 / 240, compareEvery: 2 });
  assert.ok(calls.length > 20);
  assert.deepEqual(calls[0], [3, false]);
  calls.length = 0;
  replayWindow(fake, { ...desc, manual: false }, win, ['vx'], { dt: 1 / 240, compareEvery: 2 });
  assert.equal(calls.length, 0);
});

test('every engine whose car is a list of numbers can be fitted and written down', async () => {
  let written = 0;
  for (const engineName of engineNames()) {
    if (!(await loadEngine(engineName)).configEntries) continue;
    const result = await fitVehicle({ engineName, datasetDir: folder, vehicle: desc.id, description: desc, protocol, jobs: 1, budget: 24 });
    assert.ok(result.scores.fitted.train.longitudinal.loss <= result.scores.initial.train.longitudinal.loss);
    assert.ok(Object.keys(result.scores.fitted.validation).length >= 2, 'the other recording is held out');
    const { engines, measured } = JSON.parse(await specs(car, [result]));
    const { config } = engines[result.engine.name];
    assert.equal(config.mass, 982);
    assert.equal(config['wheel.x'].length, 4);
    assert.equal(measured.recordings, undefined);
    written++;
  }
  assert.ok(written >= 2);
});

test('a config is written by name', () => {
  assert.deepEqual(compact([['mass', 0, 982.00001], ['wheel.x', 0, 1], ['wheel.x', 1, 2]]), { mass: 982, 'wheel.x': [1, 2] });
});

test('no recording is in the repository', () => {
  assert.deepEqual(readdirSync(new URL('..', import.meta.url)).filter((f) => /csv|gz|mat/.test(f)), []);
});
