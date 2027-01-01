import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';
import { BOAT, BOAT_RESET, BOAT_SAMPLE, BODY, BODY_STATE, POSE, loadEngine } from '../bolid.mjs';

const ROOT = new URL('../../', import.meta.url);
const BUILDS = { 'bolid-sim': 'bolid_sim', 'bolid-sim-lite': 'bolid_sim_lite' };
const DT = 1 / 120;
const LEVEL = [0, 0, 0, 1]; // a quaternion: not turned

// One test per engine.
function each(name, fn) {
  for (const [engine, file] of Object.entries(BUILDS)) {
    test(`${engine}: ${name}`, async () => fn(await loadEngine(new URL(`target/wasm32-unknown-unknown/release/${file}.wasm`, ROOT)), engine));
  }
}

function filled(engine, values) {
  const buffer = engine.buffer(values.length);
  buffer.values.set(values);
  return buffer;
}

test("the boats' sizes are the engines' own", () => {
  for (const crate of Object.keys(BUILDS)) {
    const ffi = readFileSync(new URL(`crates/${crate}/src/ffi.rs`, ROOT), 'utf8');
    const size = (name) => Number(new RegExp(`pub const ${name}: usize = (\\d+);`).exec(ffi)[1]);
    assert.equal(size('BOAT_RESET'), BOAT_RESET, crate);
    assert.equal(size('BOAT_SAMPLE'), BOAT_SAMPLE, crate);
  }
});

each('a boat is driven, read out and reset', (engine) => {
  const world = engine.world();
  world.setWater(1);
  const boat = world.addBoat([['mass', 0, 1000], ['power', 0, 120e3]], filled(engine, [0, 0, 1.2, ...LEVEL]));
  const sample = engine.buffer(BOAT_SAMPLE);
  world.setBoatInputs(boat, 0, 1);
  for (let i = 0; i < 1200; i++) world.step(DT);
  world.sampleBoat(boat, sample);
  const s = Array.from(sample.values);
  const state = engine.buffer(BODY_STATE);
  world.bodyState(world.boatBody(boat), state);
  assert.deepEqual(s.slice(0, BODY_STATE), Array.from(state.values));
  assert.ok(s[BODY.velocity] > 15, `${s[BODY.velocity]} m/s`);
  assert.ok(s[BOAT.rpm] > 3000 && s[BOAT.thrust] > 1000 && s[BOAT.immersion] === 1);
  assert.ok(s[BOAT.wet] > 0.05 && s[BOAT.wet] < 0.6 && s[BOAT.wetLength] > 1);
  world.resetBoat(boat, filled(engine, [5, 6, 1.2, ...LEVEL, 0, 0, 0, 0, 0, 0, -20]));
  world.sampleBoat(boat, sample);
  assert.deepEqual(Array.from(sample.values.subarray(0, 3)), [5, 6, 1.2]);
  assert.equal(sample.values[BOAT.spin], -20);
  assert.ok(Math.abs(sample.values[BOAT.rpm] - 20 * 1.75 * 60) < 1e-9);
  assert.throws(() => world.addBoat([['wheels', 0, 4]], filled(engine, [0, 0, 1, ...LEVEL])), /unknown name/);
  assert.throws(() => world.addBoat([['inertia', 3, 4]], filled(engine, [0, 0, 1, ...LEVEL])), /bad index/);
  assert.throws(() => world.sampleBoat(boat, state), /a boat's sample needs a buffer of 19 values/);
  assert.throws(() => world.floatBody(world.boatBody(boat)), /floats already/);
  world.free();
});

each('a boat put back from its own sample goes on as it did: ahead, astern and at rest', (engine) => {
  const sample = engine.buffer(BOAT_SAMPLE);
  const end = engine.buffer(BOAT_SAMPLE);
  const pose = filled(engine, [0, 0, 0.2, ...LEVEL]);
  for (const throttle of [1, -1, 0]) {
    const sea = () => {
      const world = engine.world();
      world.setWater(0);
      world.addWave(0.1, 8, 1);
      world.addBoat([], pose);
      world.setBoatInputs(0, 0.2, throttle);
      return world;
    };
    const on = (world) => {
      for (let i = 0; i < 240; i++) world.step(DT);
      world.sampleBoat(0, end);
      return Array.from(end.values);
    };
    const first = sea();
    on(first);
    first.sampleBoat(0, sample);
    assert.equal(Math.sign(sample.values[BOAT.spin]), throttle);
    const again = sea();
    again.setWaterTime(first.waterTime());
    again.resetBoat(0, sample);
    const [a, b] = [on(first), on(again)];
    for (const [i, value] of a.entries()) assert.ok(Math.abs(value - b[i]) < 1e-6 * Math.max(1, Math.abs(value)), `throttle ${throttle}, value ${i}: ${value} ${b[i]}`);
    first.free();
    again.free();
  }
});

each('the water is where waterHeight says, and comes back with its time', (engine) => {
  const world = engine.world();
  world.setWater(2, 1025, 0.5, 0);
  assert.equal(world.waterHeight(3, 4), 2);
  world.addWave(0.2, 10, 0);
  assert.ok(Math.abs(world.waterHeight(0, 7) - 2.2) < 1e-12);
  for (let i = 0; i < 60; i++) world.step(DT);
  const time = world.waterTime();
  const height = world.waterHeight(0, 7);
  assert.ok(Math.abs(time - 0.5) < 1e-9);
  for (let i = 0; i < 60; i++) world.step(DT);
  assert.notEqual(world.waterHeight(0, 7), height);
  world.setWaterTime(time);
  assert.equal(world.waterHeight(0, 7), height);
  world.clearWaves();
  assert.equal(world.waterHeight(0, 7), 2);
  world.free();
});

// ---------- a race ----------

// Buoys to leave to port, anticlockwise, and where the boats aim beside them.
const MARKS = [[200, 0], [260, 80], [200, 160], [0, 160], [-60, 80], [0, 0]];
const WIDE = 14; // m outside the buoy
const BOATS = 8;
const LAPS = 2;

// Eight boats round six floating buoys, twice, on waves and a current, each
// driven by a simple rule. What it returns says how everything went.
function race(engine) {
  const world = engine.world();
  world.setWater(0, 1000, 0.3, 0.1);
  world.addWave(0.08, 9, 0.6);
  world.addWave(0.04, 4, 1.4, 1);
  const pose = engine.buffer(POSE);
  const state = engine.buffer(BODY_STATE);
  const sample = engine.buffer(BOAT_SAMPLE);
  const buoys = MARKS.map(([x, y]) => {
    const body = world.addBall(40, 0.5);
    state.values.set([x, y, 0, ...LEVEL, 0, 0, 0, 0, 0, 0]);
    world.setBodyState(body, state);
    world.floatBody(body);
    return body;
  });
  const boats = Array.from({ length: BOATS }, (_, i) => {
    pose.values.set([-12 * Math.floor(i / 4), -WIDE - 8 + 5 * (i % 4), 0.2, ...LEVEL]);
    return { boat: world.addBoat([['power', 0, 150e3 - 4e3 * i]], pose), passed: 0, finish: 0, lowest: 1, top: 0 };
  });
  const middle = [100, 80];
  let steps = 0;
  let hits = 0;
  while (boats.some((b) => !b.finish) && steps < 180 / DT) {
    for (const [i, body] of buoys.entries()) { // each on its chain
      world.bodyState(body, state);
      const [x, y, z] = state.values;
      world.addForce(body, 200 * (MARKS[i][0] - x), 200 * (MARKS[i][1] - y), 0, x, y, z);
    }
    for (const b of boats) {
      world.sampleBoat(b.boat, sample);
      const s = sample.values;
      const [qx, qy, qz, qw] = s.subarray(3, 7);
      const heading = Math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz));
      b.lowest = Math.min(b.lowest, 1 - 2 * (qx * qx + qy * qy));
      b.top = Math.max(b.top, Math.hypot(s[7], s[8]));
      const mark = MARKS[b.passed % MARKS.length];
      const out = Math.hypot(mark[0] - middle[0], mark[1] - middle[1]);
      const aim = mark.map((m, k) => m + (WIDE * (m - middle[k])) / out);
      const [dx, dy] = [aim[0] - s[0], aim[1] - s[1]];
      if (Math.hypot(dx, dy) < 15 && ++b.passed === LAPS * MARKS.length) b.finish = steps * DT;
      let off = Math.atan2(dy, dx) - heading;
      off = Math.atan2(Math.sin(off), Math.cos(off));
      const steering = Math.max(-1, Math.min(1, 1.5 * off - 0.5 * s[12]));
      world.setBoatInputs(b.boat, b.finish ? 0 : steering, b.finish ? 0 : Math.abs(off) > 0.8 ? 0.6 : 1);
    }
    world.step(DT);
    hits += world.contactCount() > 0;
    steps++;
  }
  const end = boats.map(({ boat }) => {
    world.sampleBoat(boat, sample);
    return Array.from(sample.values);
  });
  world.free();
  return { boats, steps, hits, end };
}

each('eight boats race two laps round buoys: all finish upright, and twice the same', (engine, name) => {
  const began = performance.now();
  const { boats, steps, hits, end } = race(engine);
  const cost = (performance.now() - began) / steps;
  if (process.env.SHOW) console.log(name, `${steps} steps, ${(1000 * cost).toFixed(0)} us each, ${hits} with a contact`, boats.map((b) => `${b.finish.toFixed(1)} s, ${b.top.toFixed(1)} m/s, ${b.lowest.toFixed(2)}`));
  for (const b of boats) {
    assert.ok(b.finish > 30, `${b.passed} marks`);
    assert.ok(b.lowest > 0, 'none goes over');
    assert.ok(b.top > 18, `${b.top} m/s`);
  }
  assert.ok(end.flat().every(Number.isFinite));
  assert.deepEqual(race(engine).end, end);
});
