import assert from 'node:assert/strict';
import { test } from 'node:test';
import { channelsFromSample, newSample, quatFromRPY, rotate } from '@bolid-bench/shared/kinematics';
import { initialValues } from '@bolid-bench/shared/params';
import jolt from '../src/index.mjs';
import { frictionCurve } from '../src/params.mjs';

const G = 9.81;

// A plain rear-driven saloon, written by hand (the bench measures these from a dataset).
function saloon() {
  const mass = 1500;
  const load = (mass * G) / 4;
  const wheel = (name, x, y) => ({
    name, axle: name[0] === 'f' ? 0 : 1, left: name[1] === 'l', position: [x, y, -0.25], radius: 0.31,
    rollingRadius: 0.31, width: 0.22, mass: 20, inertia: 1.2, staticLoad: load, staticSpindleZ: 0,
    staticSteer: 0, steerGain: name[0] === 'f' ? 0.5 : 0,
  });
  return {
    id: 'saloon', mass, inertia: [[500, 0, 0], [0, 2000, 0], [0, 0, 2200]], comHeight: 0.56, wheelbase: 2.7,
    track: [1.55, 1.55], maxSteerAngle: 0.5, staticRoll: 0, staticPitch: 0, minSpeed: 1,
    wheels: [wheel('fl', 1.35, 0.775), wheel('fr', 1.35, -0.775), wheel('rl', -1.35, 0.775), wheel('rr', -1.35, -0.775)],
    drive: { wheels: ['rl', 'rr'], frontShare: 0 },
    engine: { torqueCurve: [[1000, 300], [3000, 350], [6000, 280]], maxRPM: 6500, minRPM: 800 },
    gears: [{ gear: 1, ratio: 12 }, { gear: 2, ratio: 8 }, { gear: 3, ratio: 5.5 }, { gear: 4, ratio: 4 }],
    shiftUpRPM: 5000, shiftDownRPM: 2000, brakeTorque: { fl: 2000, fr: 2000, rl: 1200, rr: 1200 },
    resistance: { constant: 200, quadratic: 0.4 }, topSpeed: 60, weight: mass * G,
  };
}

const DT = 1 / 240;

async function drive(desc, { speed = 0, steps, inputs, params = {} }) {
  const p = { ...initialValues(jolt.parameterSpace(desc)), ...params };
  const car = await jolt.createCar(desc, p, { dt: DT });
  const q = quatFromRPY(0, 0, 0);
  car.reset({
    pos: [0, 0, 0.56], quat: q, vel: rotate(q, [speed, 0, 0]), angVel: [0, 0, 0],
    wheelOmega: desc.wheels.map((w) => speed / w.rollingRadius), gear: 1, engineRPM: 1000,
  });
  const s = newSample();
  const trace = [];
  let prev = [speed, 0, 0];
  try {
    for (let k = 0; k < steps; k++) {
      const [st, th, br] = inputs(k * DT);
      car.step(st, th, br);
      car.sample(s);
      trace.push({ ...channelsFromSample(s, prev, DT) });
      prev = s.vel.slice();
    }
  } finally {
    car.dispose();
  }
  return trace;
}

test('settles on its suspension with the loads adding up to its weight, at the measured height', async () => {
  const desc = saloon();
  const t = await drive(desc, { steps: 960, inputs: () => [0, 0, 1] });
  const end = t[t.length - 1];
  const loads = ['fl', 'fr', 'rl', 'rr'].map((w) => end[`${w}_fz`]);
  const sum = loads.reduce((a, b) => a + b, 0);
  assert.ok(Math.abs(sum / (desc.mass * G) - 1) < 0.01, `loads ${loads}`);
  assert.ok(Math.abs(end.z - 0.56) < 0.005, `height ${end.z}`);
  assert.ok(Math.abs(end.pitch) < 0.002 && Math.abs(end.roll) < 1e-4);
});

test('throttle accelerates, brakes stop, steering left turns left', async () => {
  const desc = saloon();
  const acc = await drive(desc, { speed: 5, steps: 480, inputs: () => [0, 1, 0] });
  assert.ok(acc[acc.length - 1].vx > 9, `vx ${acc[acc.length - 1].vx}`);
  const brk = await drive(desc, { speed: 20, steps: 960, inputs: () => [0, 0, 1] });
  assert.ok(brk[brk.length - 1].vx < 0.5);
  const turn = await drive(desc, { speed: 15, steps: 480, inputs: () => [0.1, 0.2, 0] });
  const end = turn[turn.length - 1];
  assert.ok(end.yaw_rate > 0.1 && end.ay > 1, `yaw rate ${end.yaw_rate}, ay ${end.ay}`);
  assert.ok(end.fl_steer > 0.04);
  assert.ok(end.roll > 0, 'turning left rolls the body to the right (positive roll)');
});

test('the same parameters give the same bytes', async () => {
  const desc = saloon();
  const run = () => drive(desc, { speed: 15, steps: 720, inputs: (t) => [0.2 * Math.sin(3 * t), 0.5, 0] });
  const a = await run();
  const b = await run();
  assert.deepEqual(a, b);
});

test('lateral grip follows the friction curve: more peak friction, more lateral acceleration at the limit', async () => {
  const desc = saloon();
  const limit = async (mu) => {
    const t = await drive(desc, {
      speed: 15, steps: 960, inputs: () => [0.6, 0.3, 0],
      params: { lat_mu_f: mu, lat_mu_r: mu, antiroll_f: 2, antiroll_r: 2, force_point_f: 0.6, force_point_r: 0.6 },
    });
    return Math.max(...t.slice(480).map((x) => Math.abs(x.ay)));
  };
  const low = await limit(0.5);
  const high = await limit(0.9);
  assert.ok(low < 0.7 * G && high > low * 1.3, `ay ${low} vs ${high}`);
});

test('friction curves are squared for Jolt\'s sqrt(tyre x ground) combination', () => {
  const p = { lat_mu_f: 1.2, lat_peak_deg_f: 6, lat_shape_f: 0.7, lat_slide: 0.8 };
  const pts = frictionCurve(p, 'lat', 'f');
  assert.deepEqual(pts[2], [6, 1.2 * 1.2]);
  assert.equal(pts[0][1], 0);
});

test('cars can be built and removed many times', async () => {
  const desc = saloon();
  for (let i = 0; i < 50; i++) await drive(desc, { speed: 10, steps: 10, inputs: () => [0, 0.5, 0] });
});
