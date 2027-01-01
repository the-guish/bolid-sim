import assert from 'node:assert/strict';
import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { after, describe, test } from 'node:test';
import { cmaes, eigSym } from '../src/cmaes.mjs';
import { parseCsv } from '../src/csv.mjs';
import { listRuns, loadRun, meanInputs } from '../src/dataset.mjs';
import { describeVehicle } from '../src/describe.mjs';
import { fitVehicle, planWindows, splitRuns } from '../src/fit.mjs';
import { quatFromRPY, rotate, rotateInv, rpyFromQuat } from '../src/kinematics.mjs';
import { aggregate, windowErrors, windowScales } from '../src/loss.mjs';
import { summarise, summaryError } from '../src/metrics.mjs';
import { fromUnit, toUnit } from '../src/params.mjs';
import { windowsForRun } from '../src/replay.mjs';
import { buildReport, reportMarkdown } from '../src/report.mjs';
import { pedal, UNKNOWNS, withUnknowns } from '../src/unknowns.mjs';
import { TOY_GAIN, writeDataset } from './helpers.mjs';

const tmp = mkdtempSync(join(tmpdir(), 'bolid-bench-'));
after(() => rmSync(tmp, { recursive: true, force: true }));
const TOY = new URL('./toy-engine.mjs', import.meta.url).href;
const PROTOCOL = {
  step_hz: 200,
  compare_every: 1,
  max_windows_per_stage: 10,
  max_eval_windows_per_scenario: 10,
  stages: [{ name: 'longitudinal', scenarios: { throttle_step: { window: 'whole' } }, channels: ['vx', 'wheel_speed'] }],
  final: { budget_share: 0.3 },
  summaries: { throttle_step: 'speed_change' },
};

describe('reading data', () => {
  test('CSV columns and text', () => {
    const c = parseCsv('t,phase,x\n0,settle,1.5\n0.1,manoeuvre,-2\n');
    assert.equal(c.n, 2);
    assert.deepEqual([...c.col.x], [1.5, -2]);
    assert.deepEqual(c.text.phase, ['settle', 'manoeuvre']);
  });

  test('mean inputs over an interval', () => {
    const dir = writeDataset(join(tmp, 'inputs'));
    const run = loadRun(listRuns(dir).toy[0]);
    const m = meanInputs(run.inputs, 0.9, 1.1);
    assert.ok(Math.abs(m.throttle - 0.125) < 1e-9, `${m.throttle}`); // half the interval at 0.25
  });

  test('vehicle description from the data', () => {
    const dir = writeDataset(join(tmp, 'describe'));
    const d = describeVehicle(listRuns(dir).toy.map(loadRun));
    assert.equal(d.mass, 1000);
    assert.equal(d.wheels.length, 4);
    assert.ok(Math.abs(d.wheels[0].rollingRadius - 0.3) < 1e-6);
    assert.equal(d.wheels[0].steerGain, 0.5); // no steering data: the maximum angle
  });
});

describe('maths', () => {
  test('quaternions round-trip ZYX angles and rotate', () => {
    const q = quatFromRPY(0.1, -0.2, 2.5);
    const [r, p, y] = rpyFromQuat(q);
    assert.ok(Math.abs(r - 0.1) < 1e-12 && Math.abs(p + 0.2) < 1e-12 && Math.abs(y - 2.5) < 1e-12);
    const v = rotateInv(q, rotate(q, [1, 2, 3]));
    v.forEach((x, i) => assert.ok(Math.abs(x - [1, 2, 3][i]) < 1e-12));
    const fwd = rotate(quatFromRPY(0, 0, Math.PI / 2), [1, 0, 0]);
    assert.ok(Math.abs(fwd[1] - 1) < 1e-12); // positive yaw turns x towards y
  });

  test('Jacobi eigen-decomposition', () => {
    const A = [[4, 1, 0], [1, 3, 1], [0, 1, 2]];
    const { values, vectors } = eigSym(A);
    for (let k = 0; k < 3; k++) {
      const v = vectors.map((r) => r[k]);
      const Av = A.map((r) => r.reduce((a, x, j) => a + x * v[j], 0));
      Av.forEach((x, i) => assert.ok(Math.abs(x - values[k] * v[i]) < 1e-9));
    }
  });

  test('CMA-ES finds the minimum of a shifted quadratic, and repeats itself', async () => {
    const target = [0.2, 0.7, 0.4, 0.9, 0.1];
    const f = (x) => x.reduce((a, v, i) => a + (i + 1) * (v - target[i]) ** 2, 0);
    const batch = async (xs) => xs.map(f);
    const a = await cmaes(batch, [0.5, 0.5, 0.5, 0.5, 0.5], { budget: 1500, seed: 3 });
    const b = await cmaes(batch, [0.5, 0.5, 0.5, 0.5, 0.5], { budget: 1500, seed: 3 });
    assert.ok(a.f < 1e-6, `f = ${a.f}`);
    assert.deepEqual(a.x, b.x);
  });

  test('CMA-ES ranks a loss that is not a number last', async () => {
    const f = (x) => (x[0] > 0.8 ? NaN : (x[0] - 0.3) ** 2 + (x[1] - 0.6) ** 2);
    const r = await cmaes(async (xs) => xs.map(f), [0.9, 0.5], { budget: 400, seed: 5 });
    assert.ok(r.f < 1e-6, `f = ${r.f}`);
  });

  test('unit box transforms', () => {
    const lin = { min: -1, max: 3, log: false };
    const log = { min: 0.01, max: 100, log: true };
    assert.equal(fromUnit(lin, toUnit(lin, 2)), 2);
    assert.ok(Math.abs(fromUnit(log, toUnit(log, 7)) - 7) < 1e-12);
    assert.ok(Math.abs(fromUnit(log, 0.5) - 1) < 1e-12);
  });
});

describe('errors and summaries', () => {
  const rep = (pred) => ({ t: [0, 1, 2, 3], speed: [5, 5, 0.5, 5], ref: { vx: [1, 2, 3, 4] }, pred: { vx: pred } });

  test('a perfect replay has no error; samples below the minimum speed are ignored', () => {
    assert.equal(windowErrors(rep([1, 2, 3, 4]), { vx: 1 }, 1).loss, 0);
    const e = windowErrors(rep([1, 2, 99, 5]), { vx: 1 }, 1);
    assert.equal(e.channels.vx.n, 3);
    assert.ok(Math.abs(e.channels.vx.ms - 1 / 3) < 1e-12);
  });

  test('a blown-up replay is clipped, not infinite', () => {
    const e = windowErrors(rep([1, NaN, NaN, NaN]), { vx: 1 }, 1);
    assert.ok(Number.isFinite(e.loss) && e.loss > 10);
  });

  test('the yardstick is how far the reference moves in the window, at least a tenth of its level', () => {
    const desc = { minSpeed: 1, topSpeed: 50, engine: { maxRPM: 6000 }, staticRoll: 0, staticPitch: 0,
      wheels: ['fl', 'fr', 'rl', 'rr'].map((name) => ({ name, staticLoad: 1000, rollingRadius: 0.3 })) };
    const win = (scenario, f) => ({ scenario, channels: ['vx'], t0: 0, t1: 2, f });
    const ramp = win('ramp', (t) => 10 + 3 * t); // moves 3 m/s per second
    const steady = win('steady', () => 20); // never moves: a tenth of 20 m/s
    const s = windowScales([ramp, steady], desc, (w, c, t) => w.f(t), () => 5);
    const expected = Math.sqrt(Array.from({ length: 40 }, (_, i) => (3 * (i + 1) / 20) ** 2).reduce((a, b) => a + b) / 40);
    assert.ok(Math.abs(s.ramp.vx - expected) < 1e-9);
    assert.ok(Math.abs(s.steady.vx - 2) < 1e-9);
  });

  test('stage losses are geometric means over scenarios', () => {
    const e = (scenario, loss) => ({ scenario, loss, n: 1, channels: {} });
    const a = aggregate([e('a', 4), e('a', 0), e('b', 0.5)]);
    assert.equal(a.scenarios.a, 2);
    assert.ok(Math.abs(a.loss - 1) < 1e-12);
  });

  test('summaries', () => {
    const s = summarise('speed_change', rep([1, 2, 3, 6]));
    assert.equal(s.ref, 3);
    assert.equal(s.pred, 5);
    assert.ok(Math.abs(summaryError([s]).relative - 2 / 3) < 1e-12);
  });
});

describe('fitting', () => {
  test('the middle run of each scenario is held out', () => {
    const dir = writeDataset(join(tmp, 'split'));
    const runs = listRuns(dir).toy.map(loadRun);
    const split = splitRuns(runs, PROTOCOL);
    assert.deepEqual(Object.values(split).sort(), ['train', 'train', 'train', 'validation']);
    assert.equal(split['throttle_step__amplitude0.75'], 'validation');
    const ws = planWindows(runs, PROTOCOL);
    assert.equal(ws.length, 4);
    assert.ok(ws.every((w) => w.t0 === 1 && w.t1 === 5));
  });

  test('a dataset can say itself what is held out', () => {
    const runs = ['a', 'b', 'c'].map((run_id) => ({ meta: { run_id, scenario: 'throttle_step', split: run_id === 'c' ? 'validation' : 'train' } }));
    assert.deepEqual(splitRuns(runs, PROTOCOL), { a: 'train', b: 'train', c: 'validation' });
  });

  test('what was not measured of a car is fitted with the engine; a car described whole is left alone', () => {
    const whole = { mass: 1 };
    assert.equal(withUnknowns(whole, {}), whole);
    const guessed = {
      unknowns: UNKNOWNS, comHeight: 0.42, inertia: [[1, 0, 0], [0, 2, 0], [0, 0, 3]],
      wheels: [{ rollingRadius: 0.3, position: [1, 0.5, -0.12] }], engine: { maxRPM: 7000, torqueCurve: [[1000, 100], [5000, 200], [7000, 150]] },
    };
    const values = { car_height: 0.5, car_turning_inertia: 2, car_torque_low: 0.5, car_torque_high: 0.8, car_throttle_knee: 0.2 };
    const d = withUnknowns(guessed, values);
    assert.deepEqual(d.inertia, [[1, 0, 0], [0, 4, 0], [0, 0, 6]]);
    assert.deepEqual(d.wheels[0].position, [1, 0.5, -0.2]);
    assert.deepEqual(d.engine.torqueCurve, [[1000, 50], [5000, 200], [7000, 120]]);
    assert.equal(guessed.comHeight, 0.42);
  });

  test('a throttle pedal gives most of the torque early, and all of it at the end', () => {
    assert.equal(pedal(0.3, undefined), 0.3);
    assert.equal(pedal(0, 0.15), 0);
    assert.ok(Math.abs(pedal(1, 0.15) - 1) < 1e-12);
    assert.ok(pedal(0.25, 0.15) > 0.8);
  });

  test('windows of a slow ramp to the limit stop where the lateral acceleration peaks', () => {
    const n = 2001;
    const t = Float64Array.from({ length: n }, (_, i) => i * 0.01);
    const ay = t.map((x) => (x < 12 ? 0.5 * x : 6 - 0.2 * (x - 12)));
    const run = {
      meta: { scenario: 'steady_circle', run_id: 'c', phases: { settle_end: 1, runup_end: 2, manoeuvre_end: 20 } },
      state: { n, col: { t, ay }, text: {} },
    };
    const ws = windowsForRun(run, { window: 3, until: 'peak_ay' });
    assert.equal(ws[0].t0, 2);
    // The 1 s average peaks at 12.2 s; the last part-window (11 to 12.2 s) is under half a window.
    assert.deepEqual(ws.map((w) => w.t1), [5, 8, 11]);
    assert.equal(windowsForRun(run, { window: 1, until: 'peak_ay' }).at(-1).t1, 12);
    assert.equal(windowsForRun(run, { window: 1 }).at(-1).t1, 20);
    assert.equal(windowsForRun(run, { window: 3 }).length, 6);
  });

  test('the toy engine is fitted to the synthetic data and scored on the held-out run', async () => {
    const dir = writeDataset(join(tmp, 'fit'));
    const result = await fitVehicle({ engineName: TOY, datasetDir: dir, vehicle: 'toy', jobs: 2, budget: 120, protocol: PROTOCOL });
    const gain = result.parameters.find((p) => p.name === 'gain');
    assert.ok(Math.abs(gain.value - TOY_GAIN) < 0.02, `gain ${gain.value}`);
    assert.equal(result.parameters.find((p) => p.name === 'unused').value, 1);
    const v = result.scores.fitted.validation.longitudinal;
    assert.equal(v.windows, 1);
    assert.ok(v.loss < 1e-4, `validation loss ${v.loss}`);
    assert.ok(result.scores.initial.validation.longitudinal.loss > 0.1);
    assert.ok(v.summaries.throttle_step.relative < 0.01);

    const report = buildReport({ toy: [result] });
    assert.equal(report.engines.toy.global.vehicles, 1);
    assert.match(reportMarkdown(report), /Global score/);
  });
});
