import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { test } from 'node:test';
import {
  BODY, BODY_STATE, CAR_RESET, CAR_SAMPLE, CONTACT, CONTACT_AT, CONTACT_KIND, POSE, WHEEL, WHEEL_SAMPLE,
  carResetLength, carSampleLength, loadEngine,
} from '../bolid.mjs';

const ROOT = new URL('../../', import.meta.url);
const BUILDS = {
  'bolid-sim': new URL('target/wasm32-unknown-unknown/release/bolid_sim.wasm', ROOT),
  'bolid-sim-lite': new URL('target/wasm32-unknown-unknown/release/bolid_sim_lite.wasm', ROOT),
};
const DT = 1 / 240;
const LEVEL = [0, 0, 0, 1]; // a quaternion: not turned

// One test per engine.
function each(name, fn) {
  for (const [engine, file] of Object.entries(BUILDS)) test(`${engine}: ${name}`, async () => fn(await loadEngine(file), engine));
}

// A buffer holding the given values.
function filled(engine, values) {
  const buffer = engine.buffer(values.length);
  buffer.values.set(values);
  return buffer;
}

// A body's state after the world's next `steps` steps, as an array.
function after(world, body, state, steps, each) {
  for (let i = 0; i < steps; i++) {
    each?.(i);
    world.step(DT);
  }
  world.bodyState(body, state);
  return Array.from(state.values);
}

// ---------- the file against the engines ----------

test('names every function both engines export, and no other', () => {
  const named = new Set(readFileSync(new URL('../bolid.mjs', import.meta.url), 'utf8').match(/\bbolid_[a-z_]+/g));
  for (const [engine, file] of Object.entries(BUILDS)) {
    const exported = WebAssembly.Module.exports(new WebAssembly.Module(readFileSync(file)))
      .filter((e) => e.kind === 'function' && e.name.startsWith('bolid_'))
      .map((e) => e.name);
    assert.deepEqual([...named].sort(), exported.sort(), engine);
  }
});

test("the sizes are the engines' own", () => {
  for (const crate of ['bolid-sim', 'bolid-sim-lite']) {
    const ffi = readFileSync(new URL(`crates/${crate}/src/ffi.rs`, ROOT), 'utf8');
    const size = (name) => Number(new RegExp(`pub const ${name}: usize = (\\d+);`).exec(ffi)[1]);
    assert.equal(size('BODY_STATE'), BODY_STATE, crate);
    assert.equal(size('WHEEL_SAMPLE'), WHEEL_SAMPLE, crate);
    assert.equal(size('CONTACT'), CONTACT, crate);
  }
  assert.equal(carResetLength(4), 19);
  assert.equal(carSampleLength(4), 63);
});

// ---------- loading ----------

test('loads from a file, from bytes, from a compiled module and over HTTP', async () => {
  const file = BUILDS['bolid-sim'];
  const bytes = readFileSync(file);
  const server = createServer((request, response) => {
    if (request.url !== '/bolid_sim.wasm') return response.writeHead(404).end('no such file');
    response.writeHead(200, { 'content-type': 'application/wasm' }).end(bytes);
  });
  await new Promise((done) => server.listen(0, '127.0.0.1', done));
  const site = `http://127.0.0.1:${server.address().port}`;
  try {
    const sources = [file, bytes, bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.length), new WebAssembly.Module(bytes), new URL('/bolid_sim.wasm', site)];
    for (const source of sources) {
      const engine = await loadEngine(source);
      const world = engine.world();
      assert.ok(world.ptr > 0);
      world.free();
    }
    await assert.rejects(loadEngine(new URL('/missing.wasm', site)), /answered 404/);
    await assert.rejects(loadEngine('bolid_sim.wasm'), /takes a URL object/);
  } finally {
    server.close();
  }
});

test('two loads share nothing', async () => {
  const [a, b] = await Promise.all([loadEngine(BUILDS['bolid-sim']), loadEngine(BUILDS['bolid-sim'])]);
  assert.notEqual(a.exports.memory, b.exports.memory);
});

// ---------- buffers ----------

each('a buffer stays readable when the engine memory grows', (engine) => {
  const buffer = filled(engine, [1.5, 2.5, 3.5]);
  const early = buffer.values;
  const pages = engine.exports.memory.buffer.byteLength;
  const big = engine.buffer(1 << 21); // 16 MB: more than the engine starts with
  assert.ok(engine.exports.memory.buffer.byteLength > pages, 'the memory grew');
  assert.equal(early.length, 0, 'a view made before that is empty now');
  assert.deepEqual(Array.from(buffer.values), [1.5, 2.5, 3.5]);
  assert.equal(buffer.values, buffer.values, 'and is made only once');
  big.free();
  buffer.free();
  assert.equal(buffer.length, 0);
});

each('a buffer too short for what is asked is refused', (engine) => {
  const world = engine.world();
  const body = world.addBall(1, 0.5);
  const short = engine.buffer(BODY_STATE - 1);
  assert.throws(() => world.bodyState(body, short), /a body state needs a buffer of 13 values, not 12/);
  assert.throws(() => world.setBodyState(body, short), /13 values/);
  assert.throws(() => world.addStaticBox(engine.buffer(POSE - 1), 1, 1, 1, 0.6, 1), /a pose needs a buffer of 7 values/);
  const pose = filled(engine, [0, 0, 0.6, ...LEVEL]);
  const car = world.addCar([], pose);
  assert.throws(() => world.sampleCar(car, engine.buffer(carSampleLength(4) - 1)), /a car's sample needs a buffer of 63 values/);
  assert.throws(() => world.resetCar(car, engine.buffer(carResetLength(4) - 1)), /a car's reset needs a buffer of 19 values/);
  pose.free();
  assert.throws(() => world.addCar([], pose), /a pose needs a buffer of 7 values, not 0/);
  world.free();
});

// ---------- a world of bodies, without cars ----------

each('a body keeps the state it is given', (engine) => {
  const world = engine.world();
  const body = world.addBox(20, 1, 0.5, 0.25);
  const turned = [0, 0, Math.sin(0.4), Math.cos(0.4)]; // about z
  const state = filled(engine, [3, -2, 5, ...turned, 1, 2, 3, 0.1, 0.2, 0.3]);
  world.setBodyState(body, state);
  state.values.fill(0);
  world.bodyState(body, state);
  const s = Array.from(state.values);
  assert.deepEqual(s.slice(BODY.position, BODY.quaternion), [3, -2, 5]);
  assert.deepEqual(s.slice(BODY.quaternion, BODY.velocity), turned);
  assert.deepEqual(s.slice(BODY.velocity, BODY.angularVelocity), [1, 2, 3]);
  assert.deepEqual(s.slice(BODY.angularVelocity), [0.1, 0.2, 0.3]);
  world.free();
});

each('without gravity a force through the centre speeds a body up by force over mass', (engine) => {
  const world = engine.world();
  world.setGravity(0, 0, 0);
  const body = world.addBox(50, 1, 1, 1);
  const state = filled(engine, [0, 0, 0, ...LEVEL, 0, 0, 0, 0, 0, 0]);
  world.setBodyState(body, state);
  // 100 N along y for one second, at the body's centre as it moves
  const s = after(world, body, state, 240, () => {
    world.bodyState(body, state);
    const [x, y, z] = state.values;
    world.addForce(body, 0, 100, 0, x, y, z);
  });
  assert.ok(Math.abs(s[BODY.velocity + 1] - 2) < 1e-9, `vy ${s[BODY.velocity + 1]}`);
  assert.ok(Math.abs(s[BODY.position + 1] - 1) < 0.01, `y ${s[BODY.position + 1]}`);
  assert.deepEqual([s[7], s[9], s[10], s[11], s[12]], [0, 0, 0, 0, 0], 'and nothing else moves');
  // the force was for its step only
  const later = after(world, body, state, 240);
  assert.equal(later[BODY.velocity + 1], s[BODY.velocity + 1]);
  world.free();
});

each('a force off the centre turns the body the way it pushes', (engine) => {
  const world = engine.world();
  world.setGravity(0, 0, 0);
  const body = world.addBox(50, 1, 1, 1);
  const state = filled(engine, [0, 0, 0, ...LEVEL, 0, 0, 0, 0, 0, 0]);
  world.setBodyState(body, state);
  // along +y, one metre ahead of the centre: anticlockwise seen from above
  const s = after(world, body, state, 24, () => world.addForce(body, 0, 100, 0, 1, 0, 0));
  assert.ok(s[BODY.angularVelocity + 2] > 0.1, `turning at ${s[BODY.angularVelocity + 2]}`);
});

each('a ball falls onto the ground and rests on it', (engine) => {
  const world = engine.world();
  world.addPlane(0, 0, 1, 0, 0.6, 1);
  const ball = world.addBall(10, 0.5);
  const state = filled(engine, [0, 0, 3, ...LEVEL, 0, 0, 0, 0, 0, 0]);
  world.setBodyState(ball, state);
  const falling = after(world, ball, state, 60);
  assert.ok(Math.abs(falling[BODY.velocity + 2] + 9.81 * 0.25) < 1e-9, `falling at ${falling[BODY.velocity + 2]}`);
  const resting = after(world, ball, state, 960);
  assert.ok(Math.abs(resting[BODY.position + 2] - 0.5) < 0.01, `resting at ${resting[BODY.position + 2]}`);
  assert.ok(Math.abs(resting[BODY.velocity + 2]) < 0.01);
  world.free();
});

each('a box that never moves stops a ball, where its pose and half extents put it', (engine) => {
  // How far along x a ball of radius 0.5 gets, fired at 4 m/s from (0, y, z)
  // at a box centred on (5, 0, 0) with half extents 1, 2, 3.
  const reach = (y, z, quaternion = LEVEL) => {
    const world = engine.world();
    world.setGravity(0, 0, 0);
    const pose = filled(engine, [5, 0, 0, ...quaternion]);
    world.addStaticBox(pose, 1, 2, 3, 0.6, 1);
    pose.free(); // the world copied it
    const ball = world.addBall(10, 0.5);
    const state = filled(engine, [0, y, z, ...LEVEL, 4, 0, 0, 0, 0, 0]);
    world.setBodyState(ball, state);
    let far = 0;
    for (let i = 0; i < 480; i++) far = Math.max(far, after(world, ball, state, 1)[BODY.position]);
    world.free();
    return far;
  };
  const stopped = (x, face) => Math.abs(x - (face - 0.5)) < 0.05;
  assert.ok(stopped(reach(0, 0), 4), `head on, it gets to x ${reach(0, 0)}`);
  assert.ok(stopped(reach(1.9, 0), 4) && reach(2.6, 0) > 7, 'the box is 2 m wide each side');
  assert.ok(stopped(reach(0, 2.9), 4) && reach(0, 3.6) > 7, 'and 3 m high each way');
  // a quarter turn about z: its 2 m now lie along x
  const turned = [0, 0, Math.SQRT1_2, Math.SQRT1_2];
  assert.ok(stopped(reach(0, 0, turned), 3), `turned, it gets to x ${reach(0, 0, turned)}`);
  assert.ok(stopped(reach(0.9, 0, turned), 3) && reach(1.6, 0, turned) > 7, 'and it is 1 m wide each side');
});

each("the ground's friction slows what slides on it, and what it gives back makes a box bounce", (engine) => {
  // a box sliding at 5 m/s, one second on: on ice, and on a rough floor
  const speeds = [0, 1].map((friction) => {
    const world = engine.world();
    world.addPlane(0, 0, 1, 0, friction, 1);
    const box = world.addBox(20, 0.5, 0.5, 0.25);
    const state = filled(engine, [0, 0, 0.25, ...LEVEL, 5, 0, 0, 0, 0, 0]);
    world.setBodyState(box, state);
    const v = after(world, box, state, 240)[BODY.velocity];
    world.free();
    return v;
  });
  assert.ok(speeds[0] > 4.9 && speeds[1] < 1, `sliding at ${speeds[0]} and ${speeds[1]} m/s`);
  // a box dropped from 2 m onto a mesh: how high it is half a second after landing
  const heights = [0.1, 0.9].map((restitution) => {
    const world = engine.world();
    world.addMesh([-9, -9, 0, 9, -9, 0, 9, 9, 0, -9, 9, 0], [0, 1, 2, 0, 2, 3], 0.6, restitution, 1);
    const box = world.addBox(10, 0.5, 0.5, 0.5);
    const state = filled(engine, [0, 0, 2.5, ...LEVEL, 0, 0, 0, 0, 0, 0]);
    world.setBodyState(box, state);
    const z = after(world, box, state, 273)[BODY.position + 2]; // it lands after about 0.64 s
    world.free();
    return z;
  });
  assert.ok(heights[1] > heights[0] + 0.5, `at ${heights[0]} and ${heights[1]} m`);
});

each('a plane, a static box and a body give back a tenth of a speed until set, then what was set', (engine) => {
  // the share of its 5 m/s that a ball comes back with
  const back = (add, set) => {
    const world = engine.world();
    world.setGravity(0, 0, 0);
    world.addPlane(0, 0, 1, -50, 0.6, 1); // so an index is not always 0
    const ball = world.addBall(1, 0.3);
    const state = filled(engine, [-2, 0, 0, ...LEVEL, 5, 0, 0, 0, 0, 0]);
    world.setBodyState(ball, state);
    const target = add(world);
    set?.(world, target, ball);
    const v = after(world, ball, state, 240)[BODY.velocity];
    world.free();
    return -v / 5;
  };
  const close = (got, want) => assert.ok(Math.abs(got - want) < 1e-3, `gives back ${got}, not ${want}`);
  const plane = (world) => world.addPlane(-1, 0, 0, 0, 0.6, 1);
  const wall = (world) => world.addStaticBox(filled(engine, [0, 0, 0, ...LEVEL]), 0.5, 0.5, 0.5, 0.6, 1);
  const heavy = (world) => world.addBox(1e5, 0.5, 0.5, 0.5);
  for (const [add, set] of [[plane, 'setStaticRestitution'], [wall, 'setStaticRestitution'], [heavy, 'setBodyRestitution']]) {
    close(back(add), 0.1);
    close(back(add, (world, target) => world[set](target, 0.8)), 0.8);
    close(back(add, (world, target, ball) => world.setBodyRestitution(ball, 0.8)), 0.8); // the larger counts
  }
});

each('a light box bounces off a heavy one the host moves', (engine) => {
  const comesBack = (restitution) => {
    const world = engine.world();
    world.setGravity(0, 0, 0);
    const light = world.addBox(1, 0.1, 0.1, 0.1);
    const heavy = world.addBox(1e5, 0.5, 0.5, 0.5);
    world.setBodyRestitution(heavy, restitution);
    const state = filled(engine, [2, 0, 0, ...LEVEL, -5, 0, 0, 0, 0, 0]);
    world.setBodyState(light, state);
    const held = filled(engine, [0, 0, 0, ...LEVEL, 0, 0, 0, 0, 0, 0]);
    const v = after(world, light, state, 240, () => world.setBodyState(heavy, held))[BODY.velocity];
    world.free();
    return v;
  };
  // within a tenth: boxes that meet can be given spin, which takes some of the speed
  for (const e of [1, 0.5]) assert.ok(Math.abs(comesBack(e) - 5 * e) < 0.5 * e, `${comesBack(e)} m/s back at ${e}`);
});

each('a glancing hit spins two balls unless one is given no friction', (engine) => {
  // one ball at 5 m/s meets another at rest, off centre, and all of the closing speed comes back
  const glance = (friction) => {
    const world = engine.world();
    world.setGravity(0, 0, 0);
    const [a, b] = [world.addBall(1, 0.3), world.addBall(1, 0.3)];
    world.setBodyRestitution(a, 1);
    if (friction !== undefined) world.setBodyFriction(a, friction);
    const state = filled(engine, [1, 0.3, 0, ...LEVEL, 0, 0, 0, 0, 0, 0]);
    world.setBodyState(b, state);
    state.values.set([-1, 0, 0, ...LEVEL, 5, 0, 0, 0, 0, 0]);
    world.setBodyState(a, state);
    const ends = [after(world, a, state, 240), after(world, b, state, 0)];
    world.free();
    state.free();
    const length2 = (v, at) => v[at] ** 2 + v[at + 1] ** 2 + v[at + 2] ** 2;
    return { spin: ends.reduce((sum, v) => sum + Math.sqrt(length2(v, BODY.angularVelocity)), 0), speed2: ends.reduce((sum, v) => sum + length2(v, BODY.velocity), 0) };
  };
  // as they start, they rub: some of the speed goes into spin
  const rubbed = glance();
  assert.ok(rubbed.spin > 0.5 && rubbed.speed2 < 24.5, `spin ${rubbed.spin}, speed squared ${rubbed.speed2}`);
  // one side's 0 is enough: nothing rubs, nothing spins, no speed is lost
  const smooth = glance(0);
  assert.ok(smooth.spin < 1e-12 && Math.abs(smooth.speed2 - 25) < 1e-9, `spin ${smooth.spin}, speed squared ${smooth.speed2}`);
});

each('a cylinder stands, bounces like a disc seen from above, and goes through a mesh', (engine) => {
  // on the ground, on its end: where its half height puts it
  let world = engine.world();
  world.addPlane(0, 0, 1, 0, 0.6, 1);
  let disc = world.addCylinder(2, 0.45, 0.05);
  const state = filled(engine, [1, 2, 0.05, ...LEVEL, 0, 0, 0, 0, 0, 0]);
  world.setBodyState(disc, state);
  const standing = after(world, disc, state, 1200);
  [1, 2, 0.05].forEach((x, i) => assert.ok(Math.abs(standing[i] - x) < 1e-6, `stands at ${standing.slice(0, 3)}`));
  world.free();

  // at a smooth wall's face at 45 degrees, in a plane: in at 5 m/s, out at 4, as far along as before
  world = engine.world();
  world.setGravity(0, 0, 0);
  const wall = world.addStaticBox(filled(engine, [0, 0, 0, ...LEVEL]), 0.5, 4, 0.5, 0, 1);
  world.setStaticRestitution(wall, 0.8);
  disc = world.addCylinder(0.2, 0.45, 0.05);
  state.values.set([-2, -1, 0, ...LEVEL, 5, 5, 0, 0, 0, 0]);
  world.setBodyState(disc, state);
  let far = -2;
  for (let i = 0; i < 120; i++) far = Math.max(far, after(world, disc, state, 1)[BODY.position]);
  assert.ok(Math.abs(far - -0.95) < 0.03, `its side meets the face at x ${far}`);
  const away = Array.from(state.values).slice(BODY.velocity);
  [-4, 5, 0, 0, 0, 0].forEach((v, i) => assert.ok(Math.abs(away[i] - v) < 1e-9, `leaves at ${away}`));
  world.free();

  // two of them head on, all given back: they swap velocities
  world = engine.world();
  world.setGravity(0, 0, 0);
  const [a, b] = [-1, 1].map((side) => {
    const body = world.addCylinder(0.2, 0.45, 0.05);
    world.setBodyRestitution(body, 1);
    state.values.set([side, 0, 0, ...LEVEL, side < 0 ? 3 : -2, 0, 0, 0, 0, 0]);
    world.setBodyState(body, state);
    return body;
  });
  assert.ok(Math.abs(after(world, a, state, 120)[BODY.velocity] + 2) < 1e-9);
  world.bodyState(b, state);
  assert.ok(Math.abs(state.values[BODY.velocity] - 3) < 1e-9);
  world.free();

  world = engine.world();
  world.addMesh([-9, -9, 0, 9, -9, 0, 9, 9, 0, -9, 9, 0], [0, 1, 2, 0, 2, 3], 0.6, 0.1, 1);
  disc = world.addCylinder(2, 0.45, 0.05);
  state.values.set([0, 0, 1, ...LEVEL, 0, 0, 0, 0, 0, 0]);
  world.setBodyState(disc, state);
  assert.ok(after(world, disc, state, 480)[BODY.position + 2] < -5);
  world.free();
});

each('setting what bodies and statics give back takes no memory', (engine) => {
  const world = engine.world();
  const ground = world.addPlane(0, 0, 1, 0, 0.6, 1);
  const ball = world.addBall(1, 0.3);
  const bytes = engine.exports.memory.buffer.byteLength;
  for (let i = 0; i < 100000; i++) {
    world.setStaticRestitution(ground, 0.5);
    world.setBodyRestitution(ball, 0.5);
  }
  assert.equal(engine.exports.memory.buffer.byteLength, bytes);
  world.free();
});

each('a mesh stops boxes, not balls', (engine) => {
  const world = engine.world();
  world.addMesh([-9, -9, 0, 9, -9, 0, 9, 9, 0, -9, 9, 0], [0, 1, 2, 0, 2, 3], 0.6, 0.1, 1);
  const box = world.addBox(10, 0.5, 0.5, 0.5);
  const ball = world.addBall(10, 0.5);
  const state = filled(engine, [-3, 0, 1, ...LEVEL, 0, 0, 0, 0, 0, 0]);
  world.setBodyState(box, state);
  state.values[BODY.position] = 3;
  world.setBodyState(ball, state);
  assert.ok(Math.abs(after(world, box, state, 480)[BODY.position + 2] - 0.5) < 0.01);
  world.bodyState(ball, state);
  assert.ok(state.values[BODY.position + 2] < -5, `the ball is at z ${state.values[BODY.position + 2]}`);
  world.free();
});

each('a body taken out of the world stays where it is until it is put back', (engine) => {
  const world = engine.world();
  const ball = world.addBall(10, 0.5);
  const state = filled(engine, [0, 0, 3, ...LEVEL, 0, 0, 0, 0, 0, 0]);
  world.setBodyState(ball, state);
  world.setBodyEnabled(ball, false);
  assert.equal(after(world, ball, state, 120)[BODY.position + 2], 3);
  world.setBodyEnabled(ball, true);
  assert.ok(after(world, ball, state, 120)[BODY.position + 2] < 2);
  world.free();
});

// ---------- contacts ----------

// The last step's contacts, each as an object by CONTACT_AT.
function met(world, buffer) {
  const n = world.contacts(buffer);
  const v = buffer.values;
  return Array.from({ length: n }, (_, i) => {
    const c = Array.from(v.subarray(CONTACT * i, CONTACT * (i + 1)));
    return {
      body: c[CONTACT_AT.body], kind: c[CONTACT_AT.kind], other: c[CONTACT_AT.other],
      point: c.slice(CONTACT_AT.point, CONTACT_AT.normal), normal: c.slice(CONTACT_AT.normal, CONTACT_AT.depth),
      depth: c[CONTACT_AT.depth], impulse: c[CONTACT_AT.impulse],
    };
  });
}

each('the contacts say what met what, and with what impulse', (engine) => {
  const world = engine.world();
  const ground = world.addPlane(0, 0, 1, 0, 0.6, 1);
  const table = world.addStaticBox(filled(engine, [5, 0, 0.5, ...LEVEL]), 0.5, 0.5, 0.5, 0.6, 1);
  const mesh = world.addMesh([9, -1, 0.2, 11, -1, 0.2, 11, 1, 0.2, 9, 1, 0.2], [0, 1, 2, 0, 2, 3], 0.6, 0.1, 1);
  const state = engine.buffer(BODY_STATE);
  const put = (body, x, z) => {
    state.values.set([x, 0, z, ...LEVEL, 0, 0, 0, 0, 0, 0]);
    world.setBodyState(body, state);
    return body;
  };
  const onGround = put(world.addBox(10, 0.5, 0.5, 0.5), 0, 0.5);
  const onTable = put(world.addCylinder(4, 0.3, 0.1), 5, 1.1);
  const onMesh = put(world.addBox(2, 0.2, 0.2, 0.2), 10, 0.4);
  const ball = put(world.addBall(1, 0.3), 0, 1.3); // on the first box
  const buffer = engine.buffer(64 * CONTACT);
  assert.equal(world.contactCount(), 0, 'none before a step');
  for (let i = 0; i < 480; i++) world.step(DT);
  const all = met(world, buffer);
  assert.equal(all.length, world.contactCount());
  const pairs = [
    [onGround, CONTACT_KIND.static, ground, 10],
    [onTable, CONTACT_KIND.static, table, 4],
    [onMesh, CONTACT_KIND.mesh, mesh, 2],
    [ball, CONTACT_KIND.body, onGround, 1],
  ];
  for (const [body, kind, other, mass] of pairs) {
    const points = all.filter((c) => c.body === body && c.kind === kind && c.other === other);
    assert.ok(points.length > 0, `nothing between ${body} and ${kind}/${other}`);
    for (const c of points) assert.ok(c.normal[2] > 0.999 && Math.abs(c.depth) < 0.01);
    // the ground holds the ball's weight too, through the box
    const carried = body === onGround ? mass + 1 : mass;
    const impulse = points.reduce((sum, c) => sum + c.impulse, 0);
    const expected = carried * 9.81 * DT;
    assert.ok(Math.abs(impulse - expected) < 0.01 * expected, `${impulse} N s, not ${expected}`);
  }
  assert.equal(all.filter((c) => pairs.some(([b, k, o]) => c.body === b && c.kind === k && c.other === o)).length, all.length);
  world.free();
});

each('the contacts are written as far as the buffer holds them whole', (engine) => {
  const world = engine.world();
  world.addPlane(0, 0, 1, 0, 0.6, 1);
  const box = world.addBox(10, 0.5, 0.5, 0.5);
  const state = filled(engine, [0, 0, 0.5, ...LEVEL, 0, 0, 0, 0, 0, 0]);
  world.setBodyState(box, state);
  world.step(DT);
  assert.equal(world.contactCount(), 4);
  const two = filled(engine, new Array(3 * CONTACT - 1).fill(-7));
  assert.equal(world.contacts(two), 2);
  assert.ok(Array.from(two.values.subarray(2 * CONTACT)).every((v) => v === -7), 'the rest is untouched');
  assert.throws(() => world.contacts(engine.buffer(CONTACT - 1)), /a contact needs a buffer of 11 values, not 10/);
  state.values[2] = 10;
  world.setBodyState(box, state);
  world.step(DT);
  assert.equal(world.contactCount(), 0);
  assert.equal(world.contacts(two), 0);
  world.free();
});

each('reading contacts takes no memory', (engine) => {
  const world = engine.world();
  world.addPlane(0, 0, 1, 0, 0.6, 1);
  const box = world.addBox(10, 0.5, 0.5, 0.5);
  world.setBodyState(box, filled(engine, [0, 0, 0.5, ...LEVEL, 0, 0, 0, 0, 0, 0]));
  const buffer = engine.buffer(16 * CONTACT);
  world.step(DT);
  const bytes = engine.exports.memory.buffer.byteLength;
  for (let i = 0; i < 100000; i++) assert.ok(world.contacts(buffer) === world.contactCount());
  assert.equal(engine.exports.memory.buffer.byteLength, bytes);
  world.free();
});

// ---------- cars ----------

// A world with flat ground and the engine's default car, settled on it.
function parked(engine) {
  const world = engine.world();
  world.addPlane(0, 0, 1, 0, 0.6, 1);
  const pose = filled(engine, [0, 0, 0.6, ...LEVEL]);
  const car = world.addCar([], pose);
  const sample = engine.buffer(carSampleLength(world.wheelCount(car)));
  const read = () => {
    world.sampleCar(car, sample);
    return sample.values;
  };
  const run = (seconds) => {
    for (let i = 0; i < Math.round(seconds / DT); i++) world.step(DT);
    return read();
  };
  run(2);
  return { world, car, read, run };
}

const wheel = (s, i, value) => s[CAR_SAMPLE.wheels + WHEEL_SAMPLE * i + value];

each('a car settles on its four wheels, and its sample reads as laid out', (engine) => {
  const { world, car, read } = parked(engine);
  assert.equal(world.wheelCount(car), 4);
  const s = read();
  assert.equal(s[CAR_SAMPLE.gear], 1);
  assert.ok(s[CAR_SAMPLE.rpm] > 500 && s[CAR_SAMPLE.rpm] < 1200, `idling at ${s[CAR_SAMPLE.rpm]} rpm`);
  let load = 0;
  for (let i = 0; i < 4; i++) {
    assert.equal(wheel(s, i, WHEEL.contact), 1);
    assert.ok(Math.abs(wheel(s, i, WHEEL.point + 2)) < 1e-6, 'its contact point is on the ground');
    load += wheel(s, i, WHEEL.load);
  }
  assert.ok(Math.abs(load / (1500 * 9.81) - 1) < 0.01, `the wheels carry ${load} N`);
  // the car's body is a body like any other
  const state = engine.buffer(BODY_STATE);
  world.bodyState(world.carBody(car), state);
  assert.deepEqual(Array.from(state.values), Array.from(s.subarray(0, BODY_STATE)));
  world.free();
});

each('throttle drives it forward, steering left turns it left, the brakes stop it', (engine) => {
  const { world, car, run } = parked(engine);
  world.setInputs(car, 0.2, 1, 0);
  let s = run(3);
  assert.ok(s[BODY.velocity] > 5, `at ${s[BODY.velocity]} m/s`);
  assert.ok(s[BODY.position + 1] > 1 && s[BODY.angularVelocity + 2] > 0.1, 'turning left');
  assert.ok(wheel(s, 0, WHEEL.steer) > 0 && wheel(s, 2, WHEEL.steer) === 0, 'by its front wheels');
  world.setInputs(car, 0, 0, 1);
  s = run(4);
  assert.ok(Math.hypot(s[BODY.velocity], s[BODY.velocity + 1]) < 0.1);
  world.free();
});

each('a reset starts the car as it says', (engine) => {
  const { world, car, read } = parked(engine);
  const reset = engine.buffer(carResetLength(4));
  reset.values.set([0, 0, 0.57, ...LEVEL, 10, 0, 0, 0, 0, 0]);
  reset.values[CAR_RESET.gear] = 2;
  reset.values[CAR_RESET.rpm] = 3000;
  for (let i = 0; i < 4; i++) reset.values[CAR_RESET.wheels + i] = 30 + i;
  world.resetCar(car, reset);
  const s = read();
  assert.equal(s[BODY.velocity], 10);
  assert.equal(s[CAR_SAMPLE.gear], 2);
  assert.ok(Math.abs(s[CAR_SAMPLE.rpm] - 3000) < 1e-6);
  for (let i = 0; i < 4; i++) assert.equal(wheel(s, i, WHEEL.spin), 30 + i);
  world.free();
});

each('the gearbox shifts by itself only when told to', (engine) => {
  const gears = [false, true].map((automatic) => {
    const { world, car, run } = parked(engine);
    world.setGear(car, 1, automatic);
    world.setInputs(car, 0, 1, 0);
    const gear = run(4)[CAR_SAMPLE.gear];
    world.free();
    return gear;
  });
  assert.equal(gears[0], 1);
  assert.ok(gears[1] > 1, `in gear ${gears[1]}`);
});

each('the gear asked for is the gear it takes, and an open clutch drives nothing', (engine) => {
  const { world, car, run } = parked(engine);
  world.setGear(car, -1, false);
  world.setInputs(car, 0, 0.5, 0);
  let s = run(2);
  assert.equal(s[CAR_SAMPLE.gear], -1);
  assert.ok(s[BODY.velocity] < -1, `reversing at ${s[BODY.velocity]} m/s`);
  world.setInputs(car, 0, 0, 1);
  run(3);
  world.setGear(car, 1, false);
  world.setDeclutched(car, true);
  world.setInputs(car, 0, 1, 0);
  s = run(2);
  assert.ok(Math.abs(s[BODY.velocity]) < 0.2, `moved off at ${s[BODY.velocity]} m/s with the clutch open`);
  world.setDeclutched(car, false);
  s = run(2);
  assert.ok(s[BODY.velocity] > 3, `and at ${s[BODY.velocity]} m/s with it working`);
  world.free();
});

each('a wheel with no grip or no brake does less', (engine) => {
  // launch on full throttle: as the ground gives, and with a tenth of the grip
  const speeds = [1, 0.1].map((grip) => {
    const { world, car, run } = parked(engine);
    for (let i = 0; i < 4; i++) world.setWheelGrip(car, i, grip);
    world.setInputs(car, 0, 1, 0);
    const v = run(2)[BODY.velocity];
    world.free();
    return v;
  });
  assert.ok(speeds[1] < 0.6 * speeds[0], `launches to ${speeds[0]} and ${speeds[1]} m/s`);
  // braking from speed: all the brakes, and a tenth of each
  const left = [1, 0.1].map((share) => {
    const { world, car, run } = parked(engine);
    world.setInputs(car, 0, 1, 0);
    run(3);
    for (let i = 0; i < 4; i++) world.setWheelBrake(car, i, share);
    world.setInputs(car, 0, 0, 1);
    const v = run(1)[BODY.velocity];
    world.free();
    return v;
  });
  assert.ok(left[1] > left[0] + 2, `brakes down to ${left[0]} and ${left[1]} m/s`);
});

each("the ground's grip is what the tyres get, on a plane and on a mesh", (engine) => {
  const ground = [
    (world, grip) => world.addPlane(0, 0, 1, 0, 0.6, grip),
    (world, grip) => world.addMesh([-500, -500, 0, 500, -500, 0, 500, 500, 0, -500, 500, 0], [0, 1, 2, 0, 2, 3], 0.6, 0.1, grip),
  ];
  for (const add of ground) {
    const speeds = [1, 0.1].map((grip) => {
      const world = engine.world();
      add(world, grip);
      const car = world.addCar([], filled(engine, [0, 0, 0.6, ...LEVEL]));
      const sample = engine.buffer(carSampleLength(4));
      for (let i = 0; i < 480; i++) world.step(DT);
      world.setInputs(car, 0, 1, 0);
      for (let i = 0; i < 480; i++) world.step(DT);
      world.sampleCar(car, sample);
      const v = sample.values[BODY.velocity];
      world.free();
      return v;
    });
    assert.ok(speeds[1] < 0.6 * speeds[0], `launches to ${speeds[0]} and ${speeds[1]} m/s`);
  }
});

each('a car drives on a mesh as on the plane', (engine) => {
  const { world: flat, read: onPlane } = parked(engine);
  const world = engine.world();
  // a 200 m square of ground at z = 0, as two triangles
  const mesh = world.addMesh([-100, -100, 0, 100, -100, 0, 100, 100, 0, -100, 100, 0], new Uint32Array([0, 1, 2, 0, 2, 3]), 0.6, 0.1, 1);
  assert.equal(mesh, 0);
  const pose = filled(engine, [0, 0, 0.6, ...LEVEL]);
  const car = world.addCar([], pose);
  const sample = engine.buffer(carSampleLength(4));
  for (let i = 0; i < 480; i++) world.step(DT);
  world.sampleCar(car, sample);
  assert.ok(Math.abs(sample.values[BODY.position + 2] - onPlane()[BODY.position + 2]) < 1e-3);
  for (let i = 0; i < 4; i++) assert.equal(wheel(sample.values, i, WHEEL.contact), 1);
  world.free();
  flat.free();
});

each('a config is set by name, and a wrong name or index is refused', (engine) => {
  const world = engine.world();
  world.addPlane(0, 0, 1, 0, 0.6, 1);
  const pose = filled(engine, [0, 0, 0.6, ...LEVEL]);
  const heavy = world.addCar([['mass', 0, 3000]], pose);
  assert.throws(() => world.addCar([['no_such_name', 0, 1]], pose), /bolid config no_such_name\[0\]: unknown name/);
  assert.throws(() => world.addCar([['lift', 9, 1]], pose), /bolid config lift\[9\]: bad index/);
  // (a refused car is not added)
  assert.equal(world.addCar([], filled(engine, [0, 10, 0.6, ...LEVEL])), heavy + 1);
  world.free();
});

each('what is freed is given back: worlds, meshes, cars, buffers and refused configs', (engine) => {
  const round = () => {
    const world = engine.world();
    world.addMesh([-9, -9, 0, 9, -9, 0, 9, 9, 0, -9, 9, 0], [0, 1, 2, 0, 2, 3], 0.6, 0.1, 1);
    const pose = filled(engine, [0, 0, 0.6, ...LEVEL]);
    const car = world.addCar([], pose);
    const sample = engine.buffer(carSampleLength(4));
    assert.throws(() => world.addCar([['wheel.spring_rate', 99, 1]], pose), /bad index/);
    for (let i = 0; i < 4; i++) world.step(DT);
    world.sampleCar(car, sample);
    sample.free();
    pose.free();
    world.free();
    world.free(); // (freeing twice is harmless)
  };
  for (let i = 0; i < 50; i++) round();
  const size = engine.exports.memory.buffer.byteLength;
  for (let i = 0; i < 20000; i++) round();
  assert.equal(engine.exports.memory.buffer.byteLength, size);
});

each('the same calls give the same bytes, in engines loaded apart', async (engine, name) => {
  const drive = (e) => {
    const { world, car, read } = parked(e);
    const bytes = [];
    for (let i = 0; i < 720; i++) {
      world.setInputs(car, 0.3 * Math.sin(i / 40), 0.6, 0);
      world.step(DT);
      bytes.push(...new Uint8Array(read().buffer, read().byteOffset, read().byteLength));
    }
    world.free();
    return Buffer.from(bytes);
  };
  assert.ok(drive(engine).equals(drive(await loadEngine(BUILDS[name]))));
});
