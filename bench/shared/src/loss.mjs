// Normalised errors between an engine's replay and the reference.
import { WHEELS } from './describe.mjs';

const G = 9.81;
/** Each sample's normalised error is clipped here, so one blown-up window cannot swamp a fit. */
export const MAX_ERROR = 10;

/** Smallest scale of each channel, relative to the vehicle, so a channel that barely moves cannot dominate. */
export function channelFloors(desc) {
  const meanLoad = desc.wheels.reduce((a, w) => a + w.staticLoad, 0) / desc.wheels.length;
  const speed = 0.02 * Math.max(desc.topSpeed, 1);
  const floors = {
    vx: speed, ax: 0.02 * G, ay: 0.02 * G, yaw_rate: 0.01, sideslip: 0.002, roll: 0.001, pitch: 0.001,
    engine_rpm: 0.02 * (desc.engine.maxRPM || 1000),
  };
  for (const w of WHEELS) {
    floors[`${w}_speed`] = speed;
    floors[`${w}_fz`] = 0.05 * meanLoad;
    floors[`${w}_travel`] = 0.005 * desc.wheels[0].rollingRadius;
  }
  return floors;
}

/** Value of a channel at rest (static loads and attitude; zero for the rest). */
export function restValue(desc, c) {
  const w = desc.wheels.find((x) => c === `${x.name}_fz`);
  if (w) return w.staticLoad;
  if (c === 'roll') return desc.staticRoll;
  if (c === 'pitch') return desc.staticPitch;
  return 0;
}

/** Share of a channel's typical level below which its yardstick never falls. */
export const LEVEL_FLOOR = 0.1;

/**
 * The yardstick each error is divided by, per scenario and channel: the RMS
 * of how far the reference channel moves from its value at the start of the
 * window, over that scenario's windows. A normalised error of 1 is then as
 * bad as an engine that just keeps the state it was started in. Where a
 * channel hardly moves within a window (a slow ramp, a steady state), the
 * yardstick is at least LEVEL_FLOOR of the channel's typical level (its RMS
 * distance from rest), and never below the channel's floor.
 * sample(window, channel, t) gives the reference value.
 */
export function windowScales(windows, desc, sample, speedAt, rate = 20) {
  const floors = channelFloors(desc);
  const acc = {};
  for (const w of windows) {
    const a = (acc[w.scenario] ??= {});
    for (const c of w.channels) {
      const x = (a[c] ??= [0, 0, 0]);
      const rest = restValue(desc, c);
      const v0 = sample(w, c, w.t0);
      for (let t = w.t0 + 1 / rate; t <= w.t1 + 1e-9; t += 1 / rate) {
        if (speedAt(w, t) < desc.minSpeed) continue;
        const v = sample(w, c, t);
        x[0] += (v - v0) ** 2;
        x[1] += (v - rest) ** 2;
        x[2] += 1;
      }
    }
  }
  const scales = {};
  for (const [scen, a] of Object.entries(acc)) {
    scales[scen] = {};
    for (const [c, [change, level, n]] of Object.entries(a)) {
      scales[scen][c] = n
        ? Math.max(Math.sqrt(change / n), LEVEL_FLOOR * Math.sqrt(level / n), floors[c] ?? 0)
        : floors[c] ?? 1;
    }
  }
  return scales;
}

/**
 * Errors of one replayed window over the samples above the vehicle's
 * minimum speed: per channel, the RMS of the normalised error and the RMS
 * error in the channel's own units.
 */
export function windowErrors(rep, scales, minSpeed) {
  const out = { n: 0, channels: {} };
  const keep = rep.speed.map((v) => v >= minSpeed);
  for (const [c, ref] of Object.entries(rep.ref)) {
    const pred = rep.pred[c];
    let s2 = 0;
    let r2 = 0;
    let n = 0;
    for (let i = 0; i < ref.length; i++) {
      if (!keep[i]) continue;
      let e = pred[i] - ref[i];
      if (c === 'yaw') e = Math.atan2(Math.sin(e), Math.cos(e));
      let z = e / scales[c];
      if (!Number.isFinite(z) || Math.abs(z) > MAX_ERROR) z = MAX_ERROR;
      s2 += z * z;
      r2 += Number.isFinite(e) ? e * e : (MAX_ERROR * scales[c]) ** 2;
      n++;
    }
    out.channels[c] = { n, ms: n ? s2 / n : 0, rmse: n ? Math.sqrt(r2 / n) : 0 };
    out.n = Math.max(out.n, n);
  }
  // Window loss: mean over channels of the mean squared normalised error.
  const vals = Object.values(out.channels).filter((x) => x.n > 0);
  out.loss = vals.length ? vals.reduce((a, x) => a + x.ms, 0) / vals.length : 0;
  return out;
}

const geomean = (xs) => (xs.length ? Math.exp(xs.reduce((a, x) => a + Math.log(Math.max(x, 1e-12)), 0) / xs.length) : NaN);

/**
 * Loss of a group of windows: the mean window loss of each scenario, then
 * the geometric mean over scenarios, so every scenario counts by how much
 * it improves, whatever the size of its errors. Also per-channel NRMSE.
 * errors: [{ scenario, loss, n, channels? }]
 */
export function aggregate(errors) {
  const used = errors.filter((e) => e.n > 0);
  const byScenario = {};
  for (const e of used) (byScenario[e.scenario] ??= []).push(e.loss);
  const scenarios = Object.fromEntries(Object.entries(byScenario).map(([s, ls]) => [s, ls.reduce((a, b) => a + b, 0) / ls.length]));
  const channels = {};
  for (const e of used) {
    for (const [c, x] of Object.entries(e.channels ?? {})) {
      if (!x.n) continue;
      const a = (channels[c] ??= { ms: 0, r2: 0, n: 0 });
      a.ms += x.ms * x.n; a.r2 += x.rmse * x.rmse * x.n; a.n += x.n;
    }
  }
  const per = {};
  for (const [c, a] of Object.entries(channels)) per[c] = { nrmse: Math.sqrt(a.ms / a.n), rmse: Math.sqrt(a.r2 / a.n) };
  return { windows: used.length, loss: geomean(Object.values(scenarios)), scenarios, channels: per };
}

/** Geometric mean of positive numbers (NaN when there are none). */
export { geomean };
