import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { test } from 'node:test';
import { loadEngine } from '../../js/bolid.mjs';
import { ENGINES, file, record, wasm } from '../baseline.mjs';
import { distances, LIMITS, MANOEUVRES, strayed } from '../src/manoeuvres.mjs';

const wheels = (name, value) => [0, 1, 2, 3].map((i) => [name, i, value]);

// A small change to the car, and a manoeuvre that must notice it: without
// this, limits too wide to catch anything would pass.
const NOTICED = [
  ['5 % less grip', 'brake_in_turn', [...wheels('tyre.mu_x', 0.95), ...wheels('tyre.mu_y', 0.9025)]],
  ['5 % more mass', 'straight_braking', [['mass', 0, 1575]]],
  ['5 % weaker brakes', 'straight_braking', wheels('wheel.max_brake_torque', 1900)],
  ['5 % less engine torque', 'full_throttle', [['engine.torque_scale', 0, 0.95]]],
  ['20 % stiffer springs', 'sine_with_dwell', wheels('wheel.spring_rate', 42000)],
];

for (const name of ENGINES) {
  const engine = await loadEngine(wasm(name));
  const baseline = JSON.parse(await readFile(file(name), 'utf8'));
  // The checkpoint furthest outside its limits, or nearest to them.
  const worst = (id, changes) => {
    const want = baseline.manoeuvres[id];
    const driven = distances(want);
    const got = record(engine, id, changes);
    assert.equal(got.length, want.length);
    return got.map((c, i) => ({ far: strayed(c, want[i], driven[i], baseline.limits), got: c, want: want[i] })).reduce((a, b) => (b.far > a.far ? b : a));
  };

  test(`${name}: the baseline has every manoeuvre, and the limits of the code`, () => {
    assert.deepEqual(Object.keys(baseline.manoeuvres), Object.keys(MANOEUVRES));
    assert.deepEqual(baseline.limits, LIMITS);
  });

  for (const id of Object.keys(MANOEUVRES)) {
    test(`${name}: drives ${id} as in its baseline`, () => {
      const { far, got, want } = worst(id);
      assert.ok(far <= 1, `${far.toFixed(1)} times a limit off at ${got[0]} s: [${got}], not [${want}]. If cars were meant to drive differently, AGENTS.md says how to change this: a human must agree first`);
    });
  }

  for (const [change, id, changes] of NOTICED) {
    test(`${name}: ${id} notices ${change}`, () => {
      const { far } = worst(id, changes);
      assert.ok(far > 1, `only ${far.toFixed(2)} of a limit off`);
    });
  }
}
