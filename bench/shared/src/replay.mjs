// Open-loop replay of recorded inputs through an engine, window by window.
// Each window starts the engine from the recorded state at its first row and
// feeds it the inputs the reference applied, averaged over each engine step.
import { WHEELS } from './describe.mjs';
import { interp, meanInputs, rowAt } from './dataset.mjs';
import { channelsFromSample, newSample, stateFromRow } from './kinematics.mjs';
import { pedal } from './unknowns.mjs';

/** Channels an engine is compared on. Wheel groups expand to the four wheels. */
export const CHANNEL_GROUPS = {
  wheel_speed: WHEELS.map((w) => `${w}_speed`), // spin speed times rolling radius
  wheel_fz: WHEELS.map((w) => `${w}_fz`),
  wheel_travel: WHEELS.map((w) => `${w}_travel`),
};

export function expandChannels(names) {
  return names.flatMap((n) => CHANNEL_GROUPS[n] ?? [n]);
}

/**
 * Split a run's manoeuvre into windows: [{ run, scenario, t0, t1 }].
 * opts.window: length in seconds, or 'whole'. opts.until: 'peak_ay' ends the
 * manoeuvre where the reference's lateral acceleration (1 s average) peaks,
 * so a slow ramp to the limit is judged up to the limit and not beyond.
 */
export function windowsForRun(run, opts) {
  const { window, until } = typeof opts === 'object' ? opts : { window: opts };
  const { phases } = run.meta;
  const start = phases.runup_end ?? phases.settle_end;
  let end = Math.min(phases.manoeuvre_end, run.state.col.t[run.state.n - 1]);
  if (until === 'peak_ay') end = Math.min(end, peakLateralTime(run, start, end));
  const len = window === 'whole' ? end - start : window;
  const out = [];
  for (let t0 = start; t0 + 0.5 * len <= end + 1e-9; t0 += len) {
    out.push({ run, scenario: run.meta.scenario, runId: run.meta.run_id, t0, t1: Math.min(t0 + len, end) });
  }
  return out;
}

function peakLateralTime(run, start, end) {
  const { col } = run.state;
  const dt = col.t[1] - col.t[0];
  const k = Math.max(1, Math.round(1 / dt));
  const i0 = rowAt(run.state, start);
  const i1 = rowAt(run.state, end);
  let sum = 0;
  let best = -1;
  let bestT = end;
  for (let i = i0; i <= i1; i++) {
    sum += Math.abs(col.ay[i]);
    if (i - k >= i0) sum -= Math.abs(col.ay[i - k]);
    if (i - i0 + 1 >= k && sum > best) { best = sum; bestT = col.t[i] - 0.5 * k * dt; } // centre of the average
  }
  return bestT;
}

/** Keep at most n items, evenly spread, deterministically. */
export function spread(items, n) {
  if (items.length <= n) return items;
  const out = [];
  for (let k = 0; k < n; k++) out.push(items[Math.floor(((k + 0.5) * items.length) / n)]);
  return out;
}

/** Reference value of a channel at time t (with the derived channels). */
export function refValue(run, desc, name, t) {
  if (name.endsWith('_speed') && name.length === 8) {
    const w = desc.wheels.find((x) => x.name === name.slice(0, 2));
    return interp(run.state, `${w.name}_omega`, t) * w.rollingRadius;
  }
  if (name.endsWith('_travel')) {
    const w = desc.wheels.find((x) => x.name === name.slice(0, 2));
    return interp(run.state, `${w.name}_spindle_z`, t) - w.staticSpindleZ;
  }
  return interp(run.state, name, t);
}

function predValue(ch, desc, name) {
  if (name.endsWith('_speed') && name.length === 8) {
    const w = desc.wheels.find((x) => x.name === name.slice(0, 2));
    return ch[`${w.name}_omega`] * w.rollingRadius;
  }
  return ch[name];
}

/**
 * Replay one window. Returns the compared samples: t, ref and pred per
 * channel, and whether the engine stayed finite.
 */
export function replayWindow(car, desc, win, channels, { dt, compareEvery }) {
  const { run } = win;
  const i0 = rowAt(run.state, win.t0);
  const tStart = run.state.col.t[i0];
  car.reset(stateFromRow(run.state.col, i0));
  // A car whose driver shifts: an engine without gear() goes on by itself.
  const { gear, clutch } = run.state.col;
  const shift = desc.manual && car.gear ? (t) => { const i = rowAt(run.state, t); car.gear(gear[i], clutch[i] > 0.5); } : () => {};
  shift(tStart);
  const s = newSample(desc.wheels.length);
  const ch = {};
  car.sample(s);
  let prev = s.vel.slice();
  const nSteps = Math.max(1, Math.round((win.t1 - tStart) / dt));
  const out = { t: [], speed: [], ref: {}, pred: {}, finite: true };
  for (const c of channels) { out.ref[c] = []; out.pred[c] = []; }
  const inp = {};
  for (let k = 0; k < nSteps; k++) {
    const t = tStart + k * dt;
    meanInputs(run.inputs, t, t + dt, inp);
    shift(t);
    car.step(inp.steering, pedal(inp.throttle, desc.throttleKnee), inp.braking);
    car.sample(s);
    if ((k + 1) % compareEvery !== 0) { prev[0] = s.vel[0]; prev[1] = s.vel[1]; prev[2] = s.vel[2]; continue; }
    channelsFromSample(s, prev, dt, ch);
    prev[0] = s.vel[0]; prev[1] = s.vel[1]; prev[2] = s.vel[2];
    const tt = t + dt;
    out.t.push(tt);
    out.speed.push(interp(run.state, 'speed', tt));
    let finite = Number.isFinite(ch.vx) && Number.isFinite(ch.yaw_rate) && Math.abs(ch.vx) < 1e4;
    for (const c of channels) {
      const pv = predValue(ch, desc, c);
      if (!Number.isFinite(pv)) finite = false;
      out.ref[c].push(refValue(run, desc, c, tt));
      out.pred[c].push(pv);
    }
    if (!finite) { out.finite = false; break; }
  }
  // Pad a window that blew up, so it is judged over its full length.
  if (!out.finite) {
    for (let tt = out.t[out.t.length - 1] + dt * compareEvery; tt <= win.t1 + 1e-9; tt += dt * compareEvery) {
      out.t.push(tt);
      out.speed.push(interp(run.state, 'speed', tt));
      for (const c of channels) { out.ref[c].push(refValue(run, desc, c, tt)); out.pred[c].push(NaN); }
    }
  }
  return out;
}
