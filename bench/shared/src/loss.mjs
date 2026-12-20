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

/**
 * The yardstick each error is divided by, per scenario and channel: the RMS
 * of how far the reference channel moves from its value at the start of the
 * window, over that scenario's windows (with a floor). A normalised error of
 * 1 is as bad as an engine that just keeps the state it was started in.
 * sample(window, channel, t) gives the reference value.
 */
export function windowScales(windows, desc, sample, speedAt, rate = 20) {
  const floors = channelFloors(desc);
  const acc = {};
  for (const w of windows) {
    const a = (acc[w.scenario] ??= {});
    for (const c of w.channels) {
      const x = (a[c] ??= [0, 0]);
      const v0 = sample(w, c, w.t0);
      for (let t = w.t0 + 1 / rate; t <= w.t1 + 1e-9; t += 1 / rate) {
        if (speedAt(w, t) < desc.minSpeed) continue;
        const d = sample(w, c, t) - v0;
        x[0] += d * d;
        x[1] += 1;
      }
    }
  }
  const scales = {};
  for (const [scen, a] of Object.entries(acc)) {
    scales[scen] = {};
    for (const [c, [s2, n]] of Object.entries(a)) scales[scen][c] = Math.max(n ? Math.sqrt(s2 / n) : 0, floors[c] ?? 0);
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

/** Mean loss over windows (only those with samples) and per-channel NRMSE. */
export function aggregate(errors) {
  const used = errors.filter((e) => e.n > 0);
  const channels = {};
  for (const e of used) {
    for (const [c, x] of Object.entries(e.channels)) {
      if (!x.n) continue;
      const a = (channels[c] ??= { ms: 0, r2: 0, n: 0 });
      a.ms += x.ms * x.n; a.r2 += x.rmse * x.rmse * x.n; a.n += x.n;
    }
  }
  const per = {};
  for (const [c, a] of Object.entries(channels)) per[c] = { nrmse: Math.sqrt(a.ms / a.n), rmse: Math.sqrt(a.r2 / a.n) };
  return {
    windows: used.length,
    loss: used.length ? used.reduce((a, e) => a + e.loss, 0) / used.length : NaN,
    channels: per,
  };
}
