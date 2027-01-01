import assert from 'node:assert/strict';
import { test } from 'node:test';
import { loadEngine } from '../../js/bolid.mjs';
import { server } from '../serve.mjs';
import { defaults, SCENARIOS } from '../src/scenarios.mjs';
import { Stage } from '../src/stage.mjs';

const BUILDS = ['bolid_sim', 'bolid_sim_lite'];

// Runs a scenario to its end, or to `seconds`.
function play(engine, id, options = {}, { rate = 240, seconds } = {}) {
  const scenario = SCENARIOS.find((s) => s.id === id);
  const stage = new Stage(engine, 1 / rate);
  const run = scenario.build(stage, { ...defaults(scenario), ...options });
  const steps = Math.round((seconds ?? scenario.seconds) * rate);
  for (let i = 0; i < steps; i++) {
    stage.step();
    run.after?.();
  }
  assert.ok(stage.bodies.every((b) => [...b.p, ...b.q, ...b.v, ...b.w].every(Number.isFinite)), `${id} stays finite`);
  const reading = run.reading();
  stage.free();
  return reading;
}

// What both engines get right at 240 steps a second, a game's own rate (or
// at the rate given). What they do not is in the README, not here.
const RIGHT = [
  ['logs', { friction: '0.28 0.5' }],
  ['logs', { friction: '0.25 0.5' }],
  ['logs', { friction: '0.5 0.095' }],
  ['logs', { friction: '0.5 0.085' }],
  ['pi', { ratio: '1' }],
  ['pi', { ratio: '100' }],
  ['pi', { ratio: '10000' }, { rate: 1000 }],
  ['tower', { share: '0' }, { seconds: 40 }],
  ['tower', { share: '0.8' }, { rate: 1000, seconds: 40 }],
  ['tower', { share: '0.9' }, { rate: 2000, seconds: 40 }],
  ['tower', { share: '1.03' }, { seconds: 40 }],
  ['tower', { blocks: '5', share: '0.8' }, { rate: 2000, seconds: 40 }],
  ['tower', { blocks: '5', share: '1.03' }, { seconds: 40 }],
  ['turntable', {}],
  ['dome', { way: 'rolls' }],
  ['dome', { way: 'slides' }],
  ['cue', { friction: '0.1' }],
  ['cue', { friction: '0.4' }],
  ['cannon', { gap: '0.05' }],
  ['flip', {}, { seconds: 5 }],
  ['flip', {}, { rate: 1000 }],
  ['stop', { grip: '0.8', speed: '25' }],
  ['stop', { grip: '0.4', speed: '14' }],
  ['transfer', { brake: '0' }],
  ['transfer', { brake: '0.6' }],
  ['circle', { angle: '10' }],
  ['circle', { angle: '28' }],
  ['critical', { share: '0.85' }],
  ['critical', { share: '0.95' }],
  ['critical', { share: '1.05' }],
  ['critical', { share: '1.15' }],
  ['tip', { height: '0.9' }],
  ['tip', { height: '1.1' }],
];

for (const build of BUILDS) {
  const engine = await loadEngine(new URL(`../../target/wasm32-unknown-unknown/release/${build}.wasm`, import.meta.url));
  for (const [id, options, how] of RIGHT) {
    test(`${build}: ${id} ${JSON.stringify({ ...options, ...how })}`, () => {
      const { what, expected, got, ok } = play(engine, id, options, how);
      assert.equal(ok, true, `${what}: ${got}, not ${expected}`);
    });
  }
}

test('every scenario says where its answer comes from, and starts on one of its choices', () => {
  assert.equal(new Set(SCENARIOS.map((s) => s.id)).size, SCENARIOS.length);
  for (const { source, options } of SCENARIOS) {
    assert.match(source.url, /^https:/);
    assert.ok(source.name);
    for (const { value, choices } of Object.values(options)) assert.ok(choices.some(([v]) => v === value));
  }
});

test('the server gives the viewer and the engines, and nothing else', async () => {
  await new Promise((done) => server.listen(0, '127.0.0.1', done));
  const at = `http://127.0.0.1:${server.address().port}`;
  const status = async (path) => (await fetch(at + path)).status;
  try {
    for (const path of ['/', '/viewer/src/main.mjs', '/viewer/baselines/bolid-sim.json', '/js/bolid.mjs', '/target/wasm32-unknown-unknown/release/bolid_sim.wasm']) assert.equal(await status(path), 200, path);
    for (const path of ['/README.md', '/viewer/package.json', '/viewer/src/..%2fpackage.json', '/js/package.json']) assert.equal(await status(path), 404, path);
  } finally {
    server.close();
    server.closeAllConnections();
  }
});
