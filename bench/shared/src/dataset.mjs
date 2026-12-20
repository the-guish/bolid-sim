// Finds and loads the runs of a refgen dataset (docs/datasets.md).
import { existsSync, readdirSync, readFileSync } from 'node:fs';
import { join } from 'node:path';
import { readCsv } from './csv.mjs';

/** Every finished run in a dataset, grouped by vehicle: { vehicleId: [runInfo] }. */
export function listRuns(datasetDir) {
  const runsDir = join(datasetDir, 'runs');
  const byVehicle = {};
  for (const name of readdirSync(runsDir).sort()) {
    const file = join(runsDir, name, 'run.json');
    if (!existsSync(file)) continue; // still being written
    const meta = JSON.parse(readFileSync(file, 'utf8'));
    (byVehicle[meta.vehicle] ??= []).push({ dir: join(runsDir, name), meta });
  }
  return byVehicle;
}

/** Runs that can be used as a reference: numerically clean and finite. */
export function usableRuns(runs) {
  return runs.filter((r) => r.meta.quality?.clean && r.meta.termination !== 'non_finite');
}

/**
 * Load one run's data.
 * state: columns at the output rate. inputs: cumulative sums of the inputs
 * applied at every reference step, so the mean input over any interval is
 * available in O(1) (see meanInputs).
 */
export function loadRun(info) {
  const state = readCsv(join(info.dir, 'state.csv.gz'));
  const raw = readCsv(join(info.dir, 'inputs.csv.gz'));
  const h = info.meta.step;
  const n = raw.n;
  const cum = {};
  for (const name of ['steering', 'throttle', 'braking']) {
    const c = new Float64Array(n + 1);
    const src = raw.col[name];
    for (let i = 0; i < n; i++) c[i + 1] = c[i] + src[i];
    cum[name] = c;
  }
  return { ...info, state, inputs: { h, n, t0: raw.col.t[0], cum } };
}

/** Mean of each input over [t0, t1), as applied by the reference simulation. */
export function meanInputs(inputs, t0, t1, out = {}) {
  const { h, n, cum } = inputs;
  let i0 = Math.round((t0 - inputs.t0) / h);
  let i1 = Math.round((t1 - inputs.t0) / h);
  i0 = Math.min(Math.max(i0, 0), n - 1);
  i1 = Math.min(Math.max(i1, i0 + 1), n);
  const k = i1 - i0;
  out.steering = (cum.steering[i1] - cum.steering[i0]) / k;
  out.throttle = (cum.throttle[i1] - cum.throttle[i0]) / k;
  out.braking = (cum.braking[i1] - cum.braking[i0]) / k;
  return out;
}

/** Index of the last state row at or before time t (rows are evenly spaced). */
export function rowAt(state, t) {
  const tc = state.col.t;
  const dt = tc[1] - tc[0];
  return Math.min(Math.max(Math.floor((t - tc[0]) / dt + 1e-9), 0), state.n - 1);
}

/** Value of a state channel at time t, interpolated linearly between rows. */
export function interp(state, name, t) {
  const tc = state.col.t;
  const dt = tc[1] - tc[0];
  const f = (t - tc[0]) / dt;
  const i = Math.min(Math.max(Math.floor(f), 0), state.n - 2);
  const a = Math.min(Math.max(f - i, 0), 1);
  const c = state.col[name];
  return c[i] + (c[i + 1] - c[i]) * a;
}

/** One state row as an object of numbers. */
export function rowObject(state, i) {
  const o = {};
  for (const [k, v] of Object.entries(state.col)) o[k] = v[i];
  o.phase = state.text.phase?.[i];
  return o;
}
