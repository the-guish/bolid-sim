// Turns the recordings into a dataset of the bench's own kind
// (../../../docs/datasets.md): one run for each stretch of driving that was
// recorded whole, sorted by what the car was doing in it.
//
// The bench's world is flat and its reference exact; a track is neither. What
// is done about it is in ../README.md, "From a recording to a run".
import { createReadStream, mkdirSync, rmSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { createInterface } from 'node:readline';
import { gzipSync } from 'node:zlib';
import { WHEELS } from '../../shared/src/describe.mjs';
import { STEERING_LOCK } from './car.mjs';

const G = 9.81;
const RADIANS = Math.PI / 180;
const RPM = 60 / (2 * Math.PI);
export const RATE = 200; // rows a second kept
const STRETCH = 3; // seconds
const SLOWEST = 10; // m/s: below it, slip angles and gears are guesswork

const CHANNELS = [
  'handwheelAngle', 'throttle', 'brake', 'clutch', 'engineSpeed', 'vxCG', 'vyCG', 'yawAngle', 'yawRate',
  'deflectionFL', 'deflectionFR', 'deflectionRL', 'deflectionRR', 'velAccuracy_north', 'velAccuracy_east', 'orientAccuracy_heading',
];

/** A recording's channels, averaged from 1000 rows a second down to RATE. */
export async function readRecording(path) {
  const keep = Object.fromEntries(CHANNELS.map((c) => [c, []]));
  const each = 1000 / RATE;
  let at = null;
  let header = 0; // lines since the names: the units come next
  let n = 0;
  const sum = new Float64Array(CHANNELS.length);
  for await (const line of createInterface({ input: createReadStream(path, 'latin1') })) {
    if (!at) {
      if (!line.startsWith('time,')) continue;
      const names = line.trim().split(',');
      at = CHANNELS.map((c) => names.indexOf(c));
      const missing = CHANNELS.filter((_, i) => at[i] < 0);
      if (missing.length) throw new Error(`${path} has no ${missing.join(', ')}`);
      continue;
    }
    if (header++ === 0 || !line) continue;
    const fields = line.split(',');
    // The heading jumps at a full turn: one row of it, not the mean.
    for (let i = 0; i < at.length; i++) sum[i] = CHANNELS[i] === 'yawAngle' ? Number(fields[at[i]]) * each : sum[i] + Number(fields[at[i]]);
    if (++n % each === 0) {
      CHANNELS.forEach((c, i) => keep[c].push(sum[i] / each));
      sum.fill(0);
    }
  }
  return keep;
}

// The mean over `width` seconds around each row.
function smooth(xs, width) {
  const half = Math.round((width * RATE) / 2);
  return xs.map((_, i) => {
    let [sum, n] = [0, 0];
    for (let k = Math.max(0, i - half); k <= Math.min(xs.length - 1, i + half); k++) { sum += xs[k]; n++; }
    return sum / n;
  });
}
const slope = (xs) => xs.map((_, i) => ((xs[Math.min(i + 1, xs.length - 1)] - xs[Math.max(i - 1, 0)]) * RATE) / (Math.min(i + 1, xs.length - 1) - Math.max(i - 1, 0)));
const median = (xs) => xs.slice().sort((a, b) => a - b)[xs.length >> 1];

/** The dataset's columns, at every row of a recording. */
export function columns(raw, car, desc) {
  const n = raw.vxCG.length;
  const vx = raw.vxCG;
  const vy = raw.vyCG;
  const r = raw.yawRate.map((x) => x * RADIANS);
  const [svx, svy, sr] = [vx, vy, r].map((x) => smooth(x, 0.1));
  // Accelerations from the velocities: the accelerometers' also hold what
  // gravity adds on a slope.
  const ax = slope(svx).map((a, i) => a - svy[i] * sr[i]);
  const ay = slope(svy).map((a, i) => a + svx[i] * sr[i]);
  const ahead = [];
  for (let i = 0; i < n; i++) if (vx[i] > SLOWEST && Math.abs(ay[i]) < 0.3 && Math.abs(ax[i]) < 1) ahead.push(i);
  const zero = (xs) => { const m = median(ahead.map((i) => xs[i])); return xs.map((x) => x - m); };

  // Roll and pitch over the road, from the suspension. Out is positive.
  const travel = Object.fromEntries(WHEELS.map((w) => [w, smooth(zero(raw[`deflection${w.toUpperCase()}`].map((x) => x * car.wheel_travel_per_sensor_travel[w[0] === 'f' ? 'front' : 'rear'])), 0.05)]));
  const { fl, fr, rl, rr } = travel;
  const [a, b] = [car.front_axle_to_centre_of_mass, car.centre_of_mass_to_rear_axle];
  const front = fl.map((x, i) => (x + fr[i]) / 2);
  const rear = rl.map((x, i) => (x + rr[i]) / 2);
  const roll = fl.map((x, i) => ((x - fr[i]) / car.track.front + (rl[i] - rr[i]) / car.track.rear) / 2);
  const pitch = front.map((x, i) => (rear[i] - x) / (a + b));
  const z = front.map((x, i) => desc.comHeight + (x * b + rear[i] * a) / (a + b));

  // The gear: the one whose ratio the engine and the road speed agree with.
  // While the clutch is open, the next one.
  const radius = desc.wheels[2].rollingRadius;
  const open = raw.clutch.map((c) => c > 40);
  const gear = new Array(n).fill(0);
  let next = 0;
  for (let i = n - 1; i >= 0; i--) {
    if (!open[i] && vx[i] > 5) {
      const ratio = raw.engineSpeed[i] / RPM / (vx[i] / radius);
      const near = desc.gears.find((g) => Math.abs(ratio / g.ratio - 1) < 0.08);
      if (near) next = near.gear;
    }
    gear[i] = next;
  }

  // The brake pedal's reading is almost on or off: near its top it goes with
  // anything from 0.4 to 0.75 g. So how hard the brakes worked is taken from
  // how hard the car slowed, less what slows it with the pedal up.
  const throttle = raw.throttle.map((x) => Math.min(1, Math.max(0, x / 100)));
  const drag = (v) => (desc.resistance.quadratic * v * v) / car.mass + desc.resistance.rolling * G;
  const pressed = raw.brake.map((x) => x > 3);
  const engineBraking = (i) => desc.gears[Math.max(gear[i], 1) - 1].ratio / radius / car.mass;
  const coasting = [];
  for (let i = 0; i < n; i++) if (!pressed[i] && !open[i] && throttle[i] < 0.02 && vx[i] > SLOWEST && Math.abs(ay[i]) < 2 && gear[i]) coasting.push((-ax[i] - drag(vx[i])) / engineBraking(i));
  const torque = coasting.length ? median(coasting) : 0;
  const slowing = ax.map((x, i) => -x - drag(vx[i]) - (open[i] || throttle[i] > 0.05 ? 0 : torque * engineBraking(i)));
  const braking = slowing.map((x, i) => (pressed[i] ? Math.min(1, Math.max(0, x / G)) : 0));

  const steering = zero(raw.handwheelAngle).map((x) => x / STEERING_LOCK);
  const spin = (w) => vx.map((v, i) => (v - r[i] * desc.wheels[WHEELS.indexOf(w)].position[1]) / desc.wheels[WHEELS.indexOf(w)].rollingRadius);
  const zeros = new Array(n).fill(0);
  return {
    steering, throttle, braking, gear, clutch: open.map(Number),
    z, roll, pitch, yaw: raw.yawAngle.map((x) => x * RADIANS),
    vx, vy, vz: zeros, roll_rate: smooth(slope(roll), 0.05), pitch_rate: smooth(slope(pitch), 0.05), yaw_rate: r, ax, ay,
    speed: vx.map((v, i) => Math.hypot(v, vy[i])), sideslip: vx.map((v, i) => Math.atan2(vy[i], Math.abs(v))),
    engine_rpm: raw.engineSpeed, ...Object.fromEntries(WHEELS.map((w) => [`${w}_omega`, spin(w)])),
  };
}

/** What the car does in a stretch: one of the protocol's scenarios. */
export function scenarioOf(col, from, to) {
  let [side, brake] = [0, 0];
  for (let i = from; i < to; i++) {
    side = Math.max(side, Math.abs(col.ay[i]));
    brake += col.braking[i] > 0.05 ? 1 / (to - from) : 0;
  }
  if (side < 2.5) return brake > 0.25 ? 'braking' : brake > 0 ? null : 'accelerating';
  if (side < 4) return null; // neither straight nor much of a turn
  return brake > 0.25 ? 'braking_into_turn' : 'cornering';
}

/** The stretches of a recording fit to compare with: [{ scenario, from, to }]. */
export function stretches(raw, col) {
  const length = STRETCH * RATE;
  const good = (i) => col.gear[i] > 0 && col.vx[i] > SLOWEST && CHANNELS.every((c) => Number.isFinite(raw[c][i]))
    && Math.max(raw.velAccuracy_north[i], raw.velAccuracy_east[i]) < 0.05 && raw.orientAccuracy_heading[i] < 0.5;
  const out = [];
  let from = 0;
  for (let i = 0; i < raw.vxCG.length; i++) {
    if (!good(i)) { from = i + 1; continue; }
    if (i + 1 - from <= length) continue;
    const scenario = scenarioOf(col, from, i);
    if (scenario) out.push({ scenario, from, to: i });
    from = i;
  }
  return out;
}

const number = (x) => (Number.isInteger(x) ? String(x) : x.toPrecision(7));

/** Writes a recording's stretches as runs, and says how many of each kind. */
export async function importRecording(path, recording, car, desc, dataset) {
  const raw = await readRecording(path);
  const col = columns(raw, car, desc);
  const names = Object.keys(col);
  const counts = {};
  for (const { scenario, from, to } of stretches(raw, col)) {
    const id = `${recording.id}__${String(Math.round(from / RATE)).padStart(4, '0')}s`;
    const dir = join(dataset, 'runs', `${desc.id}__${id}`);
    mkdirSync(dir, { recursive: true });
    const state = [`t,phase,${names.join(',')}`];
    const inputs = ['t,phase,steering,throttle,braking'];
    for (let i = from; i <= to; i++) {
      const t = (i - from) / RATE;
      state.push(`${t},manoeuvre,${names.map((c) => number(col[c][i])).join(',')}`);
      if (i < to) inputs.push(`${t},manoeuvre,${number(col.steering[i])},${number(col.throttle[i])},${number(col.braking[i])}`);
    }
    writeFileSync(join(dir, 'state.csv.gz'), gzipSync(`${state.join('\n')}\n`));
    writeFileSync(join(dir, 'inputs.csv.gz'), gzipSync(`${inputs.join('\n')}\n`));
    writeFileSync(join(dir, 'run.json'), `${JSON.stringify({
      run_id: id, scenario, vehicle: desc.id, split: recording.split, step: 1 / RATE, output_rate: RATE,
      phases: { settle_end: 0, runup_end: 0, manoeuvre_end: (to - from) / RATE }, termination: 'duration', quality: { clean: true, min_speed: desc.minSpeed },
    })}\n`);
    counts[scenario] = (counts[scenario] ?? 0) + 1;
  }
  return counts;
}

/** Empties the dataset of earlier runs. */
export const clear = (dataset) => rmSync(join(dataset, 'runs'), { recursive: true, force: true });
