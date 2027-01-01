// The track car (../cars/track-car.json) drives as it did when its baseline
// was recorded. Its baselines are its own past, like the default car's.
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { test } from 'node:test';
import { loadEngine } from '../../js/bolid.mjs';
import { ENGINES, recordTrackCar, trackCarConfig, trackCarFile, wasm } from '../baseline.mjs';
import { server } from '../serve.mjs';
import { distances, LIMITS, strayed } from '../src/manoeuvres.mjs';
import { TRACK_MANOEUVRES } from '../src/track-car.mjs';

// A small change to the car, and the driving that must notice it: one for
// each of them.
const NOTICED = [
  ['5 % less engine torque', 'through_the_gears', { 'engine.torque_scale': 0.95 }],
  ['5 % weaker brakes', 'braking_into_a_turn', { 'wheel.max_brake_torque': 0.95 }],
  ['3 % less grip', 'at_the_limit', { 'tyre.mu_y': 0.97 }],
  ['15 % more inertia', 'left_right', { inertia: 1.15 }],
];

// The config's values of a name, times a factor.
const times = (config, factors) => Object.entries(factors).flatMap(([name, f]) => [].concat(config[name]).map((n, i) => [name, i, n * f]));

for (const name of ENGINES) {
  const engine = await loadEngine(wasm(name));
  const config = await trackCarConfig(name);
  const baseline = JSON.parse(await readFile(trackCarFile(name), 'utf8'));
  // The checkpoint furthest outside its limits, or nearest to them.
  const worst = (id, changes) => {
    const want = baseline.manoeuvres[id];
    const driven = distances(want);
    const got = recordTrackCar(engine, id, config, changes);
    assert.equal(got.length, want.length);
    return got.map((c, i) => ({ far: strayed(c, want[i], driven[i], baseline.limits), got: c, want: want[i] })).reduce((a, b) => (b.far > a.far ? b : a));
  };

  test(`${name}: the track car's baseline has all it does, and the limits of the code`, () => {
    assert.deepEqual(Object.keys(baseline.manoeuvres), Object.keys(TRACK_MANOEUVRES));
    assert.deepEqual(baseline.limits, LIMITS);
  });

  for (const id of Object.keys(TRACK_MANOEUVRES)) {
    test(`${name}: the track car drives ${id} as in its baseline`, () => {
      const { far, got, want } = worst(id);
      assert.ok(far <= 1, `${far.toFixed(1)} times a limit off at ${got[0]} s: [${got}], not [${want}]. If it was meant to drive differently, AGENTS.md says how to change this: a human must agree first`);
    });
  }

  for (const [change, id, factors] of NOTICED) {
    test(`${name}: the track car's ${id} notices ${change}`, () => {
      const { far } = worst(id, times(config, factors));
      assert.ok(far > 1, `only ${far.toFixed(2)} of a limit off`);
    });
  }
}

test('the track car says where it is from, and holds none of its recordings', async () => {
  const text = await readFile(new URL('../cars/track-car.json', import.meta.url), 'utf8');
  const { measured: { source } } = JSON.parse(text);
  assert.match(source.url, /^https:\/\/purl\.stanford\.edu\//);
  assert.match(source.licence, /Open Data Commons Attribution/);
  assert.ok(text.length < 30000, 'a car, not a recording');
});

test('the server gives the track car and its baselines, and nothing beside them', async () => {
  await new Promise((done) => server.listen(0, '127.0.0.1', done));
  const at = `http://127.0.0.1:${server.address().port}/viewer/`;
  const status = async (path) => (await fetch(at + path)).status;
  try {
    for (const path of ['src/track-car.mjs', 'cars/track-car.json', 'baselines/track-car/bolid-sim.json', 'baselines/track-car/bolid-sim-lite.json']) assert.equal(await status(path), 200, path);
    for (const path of ['cars/', 'cars/other.json', 'baselines/track-car/other.json', 'baselines/track-car/']) assert.equal(await status(path), 404, path);
  } finally {
    server.close();
    server.closeAllConnections();
  }
});
