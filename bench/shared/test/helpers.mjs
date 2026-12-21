// Test helpers: a synthetic refgen dataset and a toy engine that can match it.
import { mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { gzipSync } from 'node:zlib';
import { WHEELS } from '../src/describe.mjs';

const WHEEL_COLUMNS = ['steer', 'omega', 'slip_ratio', 'slip_angle', 'camber', 'vx', 'vy', 'fx', 'fy', 'fz', 'mz', 'spindle_z'];
export const COLUMNS = [
  't', 'phase', 'steering', 'throttle', 'braking', 'gear', 'x', 'y', 'z', 'roll', 'pitch', 'yaw',
  'vx', 'vy', 'vz', 'roll_rate', 'pitch_rate', 'yaw_rate', 'ax', 'ay', 'az', 'speed', 'sideslip',
  'engine_rpm', 'engine_torque', ...WHEELS.flatMap((w) => WHEEL_COLUMNS.map((c) => `${w}_${c}`)),
];

export const TOY_GAIN = 3; // m/s² per unit throttle in the synthetic data
const R = 0.3;

export function staticParams() {
  const wheel = (x, y) => ({
    centre_from_com: [x, y, -0.3], static_fz: 2452.5, static_spindle_z: 0.1, static_steer: 0,
    tire_radius: R, tire_width: 0.2, wheel_mass: 10, tire_mass: 10,
  });
  return {
    mass: 1000, inertia_about_com: [[400, 0, 0], [0, 1500, 0], [0, 0, 1700]], com_height: 0.6,
    com_in_reference_frame: [0, 0, 0.3], wheelbase: 2.4, track: [1.6, 1.6], max_steer_angle: 0.5,
    static_roll: 0, static_pitch: 0,
    wheels: { fl: wheel(1.2, 0.8), fr: wheel(1.2, -0.8), rl: wheel(-1.2, 0.8), rr: wheel(-1.2, -0.8) },
  };
}

/**
 * A run on a straight line: settle 1 s, then throttle `level` from t = 1 s,
 * for `duration` s, with vx' = TOY_GAIN * throttle.
 */
export function writeRun(datasetDir, { vehicle = 'toy', scenario = 'throttle_step', runId, level = 0.5, v0 = 5, duration = 4 }) {
  const dir = join(datasetDir, 'runs', `${vehicle}__${runId}`);
  mkdirSync(dir, { recursive: true });
  const h = 0.005;
  const rate = 100;
  const tEnd = 1 + duration;
  const throttle = (t) => (t >= 1 ? level : 0);
  const vx = (t) => v0 + TOY_GAIN * level * Math.max(0, t - 1);
  const rows = [COLUMNS.join(',')];
  for (let i = 0; i <= Math.round(tEnd * rate); i++) {
    const t = i / rate;
    const v = vx(t);
    const val = {
      t, phase: t < 1 ? 'settle' : 'manoeuvre', throttle: throttle(t), gear: 1, z: 0.6, vx: v, speed: v,
      ax: t >= 1 ? TOY_GAIN * level : 0, engine_rpm: 1000 + 100 * v,
    };
    for (const w of WHEELS) { val[`${w}_omega`] = v / R; val[`${w}_vx`] = v; val[`${w}_fz`] = 2452.5; val[`${w}_spindle_z`] = 0.1; }
    rows.push(COLUMNS.map((c) => (c === 'phase' ? val.phase : (val[c] ?? 0))).join(','));
  }
  const inputs = ['t,phase,steering,throttle,braking'];
  for (let i = 0; i < Math.round(tEnd / h); i++) {
    const t = i * h;
    inputs.push(`${t},${t < 1 ? 'settle' : 'manoeuvre'},0,${throttle(t)},0`);
  }
  writeFileSync(join(dir, 'state.csv.gz'), gzipSync(`${rows.join('\n')}\n`));
  writeFileSync(join(dir, 'inputs.csv.gz'), gzipSync(`${inputs.join('\n')}\n`));
  writeFileSync(join(dir, 'run.json'), JSON.stringify({
    run_id: runId, scenario, vehicle, step: h, output_rate: rate,
    phases: { settle_end: 1, runup_end: 1, manoeuvre_end: tEnd }, termination: 'duration',
    static_params: staticParams(), quality: { clean: true, min_speed: 1 },
  }));
  return dir;
}

export function writeDataset(datasetDir) {
  const levels = [0.25, 0.5, 0.75, 1];
  levels.forEach((level, i) => writeRun(datasetDir, { runId: `throttle_step__amplitude${level}`, level, v0: 4 + i }));
  return datasetDir;
}
