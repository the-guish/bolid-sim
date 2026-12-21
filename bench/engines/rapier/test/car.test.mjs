import assert from 'node:assert/strict';
import { test } from 'node:test';
import { channelsFromSample, newSample, quatFromRPY, rotate } from '@bolid-bench/shared/kinematics';
import { initialValues } from '@bolid-bench/shared/params';
import rapier from '../src/index.mjs';
import { quatFromColumns } from '../src/car.mjs';
import { Drivetrain } from '../src/drivetrain.mjs';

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
    id: 'saloon', mass, inertia: [[500, 0, -30], [0, 2000, 0], [-30, 0, 2200]], comHeight: 0.56, wheelbase: 2.7,
    track: [1.55, 1.55], maxSteerAngle: 0.5, staticRoll: 0, staticPitch: 0, minSpeed: 1,
    wheels: [wheel('fl', 1.35, 0.775), wheel('fr', 1.35, -0.775), wheel('rl', -1.35, 0.775), wheel('rr', -1.35, -0.775)],
    drive: { wheels: ['rl', 'rr'], frontShare: 0 },
    engine: { torqueCurve: [[1000, 300], [3000, 350], [6000, 280]], maxRPM: 6500, minRPM: 800 },
    gears: [{ gear: 1, ratio: 12 }, { gear: 2, ratio: 8 }, { gear: 3, ratio: 5.5 }, { gear: 4, ratio: 4 }],
    shiftUpRPM: 5000, shiftDownRPM: 2000, brakeTorque: { fl: 2000, fr: 2000, rl: 1200, rr: 1200 },
    resistance: { constant: 200, quadratic: 0.4, rolling: 0.012 }, topSpeed: 60, weight: mass * G,
  };
}

const DT = 1 / 240;

async function drive(desc, { speed = 0, steps, inputs, params = {} }) {
  const p = { ...initialValues(rapier.parameterSpace(desc)), ...params };
  const car = await rapier.createCar(desc, p, { dt: DT });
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
  const t = await drive(desc, { steps: 1440, inputs: () => [0, 0, 1], params: { damping_ratio_f: 0.8, damping_ratio_r: 0.8 } });
  const end = t[t.length - 1];
  const loads = ['fl', 'fr', 'rl', 'rr'].map((w) => end[`${w}_fz`]);
  const sum = loads.reduce((a, b) => a + b, 0);
  assert.ok(Math.abs(sum / (desc.mass * G) - 1) < 0.01, `loads ${loads}`);
  assert.ok(Math.abs(end.z - 0.56) < 0.005, `height ${end.z}`);
  assert.ok(Math.abs(end.pitch) < 0.002 && Math.abs(end.roll) < 1e-4, `pitch ${end.pitch} roll ${end.roll}`);
  assert.ok(Math.abs(end.vx) < 1e-3);
});

test('throttle accelerates through the gears, brakes stop, steering left turns left', async () => {
  const desc = saloon();
  const acc = await drive(desc, { speed: 5, steps: 1440, inputs: () => [0, 1, 0] });
  const last = acc[acc.length - 1];
  assert.ok(last.vx > 20, `vx ${last.vx}`);
  assert.ok(last.gear >= 3, `gear ${last.gear}`);
  assert.ok(Math.abs(last.rl_omega * 0.31 - last.vx) < 0.05, 'wheels roll with the ground');
  const brk = await drive(desc, { speed: 20, steps: 960, inputs: () => [0, 0, 1] });
  assert.ok(brk[brk.length - 1].vx < 0.5 && brk[brk.length - 1].vx > -0.05);
  const turn = await drive(desc, { speed: 15, steps: 480, inputs: () => [0.1, 0.2, 0] });
  const end = turn[turn.length - 1];
  assert.ok(end.yaw_rate > 0.1 && end.ay > 1, `yaw rate ${end.yaw_rate}, ay ${end.ay}`);
  assert.ok(end.fl_steer > 0.04);
  assert.ok(end.roll > 0, 'turning left rolls the body to the right (positive roll)');
  assert.ok(end.fr_fz > end.fl_fz, 'load moves to the outside wheels');
});

test('raising the tyre force point and stiffening the bars both reduce body roll', async () => {
  const desc = saloon();
  const roll = async (params) => {
    const t = await drive(desc, { speed: 15, steps: 720, inputs: () => [0.05, 0.2, 0], params });
    return t[t.length - 1].roll;
  };
  const base = await roll({ antiroll_f: 0, antiroll_r: 0 });
  const lifted = await roll({ antiroll_f: 0, antiroll_r: 0, force_point_f: 0.8, force_point_r: 0.8 });
  const bars = await roll({ antiroll_f: 2, antiroll_r: 2 });
  assert.ok(base > 0.02, `roll ${base}`);
  assert.ok(lifted < 0.5 * base, `force point: ${lifted} vs ${base}`);
  assert.ok(bars < 0.7 * base, `bars: ${bars} vs ${base}`);
});

test('the same parameters give the same bytes', async () => {
  const desc = saloon();
  const run = () => drive(desc, { speed: 15, steps: 720, inputs: (t) => [0.2 * Math.sin(3 * t), 0.5, 0] });
  const a = await run();
  const b = await run();
  assert.deepEqual(a, b);
});

test('lateral grip follows the friction coefficient', async () => {
  const desc = saloon();
  const limit = async (mu) => {
    const t = await drive(desc, {
      speed: 15, steps: 960, inputs: () => [0.6, 0.3, 0],
      params: { lat_mu_f: mu, lat_mu_r: mu, side_stiffness_f: 1, side_stiffness_r: 1 },
    });
    return Math.max(...t.slice(480).map((x) => Math.abs(x.ay)));
  };
  const low = await limit(0.5);
  const high = await limit(0.9);
  assert.ok(low < 0.7 * G && high > low * 1.3, `ay ${low} vs ${high}`);
});

test('drivetrain: torque curve, launch, shifts and engine braking', () => {
  const desc = saloon();
  const p = { engine_torque_scale: 1, launch_rpm: 0.4, engine_braking: 0.1, shift_up_scale: 1, shift_down_scale: 1, shift_time: 0.2 };
  const d = new Drivetrain(desc, p);
  assert.equal(d.torqueAt(2000), 325);
  assert.equal(d.torqueAt(500), 300);
  assert.equal(d.torqueAt(7000), 0);
  // Standing start: the clutch slips at the launch speed.
  assert.equal(d.step(1, 0, DT), d.torqueAt(0.4 * 6500) * 12);
  assert.equal(d.rpm, 0.4 * 6500);
  // Past the shift-up speed it changes gear and drives nothing while it does.
  const omega = (5200 / 12) / (60 / (2 * Math.PI));
  assert.equal(d.step(1, omega, DT), 0);
  assert.equal(d.gear, 2);
  for (let k = 0; k < 60; k++) d.step(1, omega, DT);
  assert.ok(d.step(1, omega, DT) > 0);
  // Off throttle with the clutch locked the engine brakes.
  assert.ok(d.step(0, omega, DT) < 0);
});

test('principal inertia frame becomes a unit quaternion of a proper rotation', () => {
  const s = Math.SQRT1_2;
  const q = quatFromColumns([[s, 0, -s], [0, 1, 0], [s, 0, s]]);
  assert.ok(Math.abs(Math.hypot(q.x, q.y, q.z, q.w) - 1) < 1e-12);
  // Rotation of 45 degrees about +y... with the third column flipped to make it right-handed it is about -y.
  assert.ok(Math.abs(Math.abs(q.y) - Math.sin(Math.PI / 8)) < 1e-12 && Math.abs(q.x) < 1e-12);
});

test('cars can be built and removed many times', async () => {
  const desc = saloon();
  for (let i = 0; i < 50; i++) await drive(desc, { speed: 10, steps: 10, inputs: () => [0, 0.5, 0] });
});
