// Plain-language summaries of a window, computed alike on the reference and
// the engine's replay: "the stopping distance is within 4 %".
const G = 9.81;

const finite = (xs) => xs.every(Number.isFinite);
const absMax = (xs) => xs.reduce((a, x) => Math.max(a, Math.abs(x)), 0);
const mean = (xs) => xs.reduce((a, x) => a + x, 0) / xs.length;
const rms = (xs) => Math.sqrt(xs.reduce((a, x) => a + x * x, 0) / xs.length);
const tail = (xs, share) => xs.slice(Math.floor(xs.length * (1 - share)));

function integrate(t, v) {
  let d = 0;
  for (let i = 1; i < t.length; i++) d += 0.5 * (v[i] + v[i - 1]) * (t[i] - t[i - 1]);
  return d;
}

/** Each summary: the channel it needs, its unit, and the value from a series. */
export const SUMMARIES = {
  end_speed: { channel: 'vx', unit: 'm/s', label: 'speed at the end', f: (t, v) => mean(tail(v, 0.05)) },
  speed_change: { channel: 'vx', unit: 'm/s', label: 'speed change', f: (t, v) => mean(tail(v, 0.05)) - v[0] },
  distance: { channel: 'vx', unit: 'm', label: 'distance travelled', f: (t, v) => integrate(t, v) },
  mean_ay: { channel: 'ay', unit: 'g', label: 'mean lateral acceleration', f: (t, v) => Math.abs(mean(v)) / G },
  peak_ay: { channel: 'ay', unit: 'g', label: 'peak lateral acceleration', f: (t, v) => absMax(v) / G },
  end_yaw_rate: { channel: 'yaw_rate', unit: 'rad/s', label: 'final yaw rate', f: (t, v) => Math.abs(mean(tail(v, 0.25))) },
  rms_yaw_rate: { channel: 'yaw_rate', unit: 'rad/s', label: 'RMS yaw rate', f: (t, v) => rms(v) },
  peak_yaw_rate: { channel: 'yaw_rate', unit: 'rad/s', label: 'peak yaw rate', f: (t, v) => absMax(v) },
  mean_yaw_rate: { channel: 'yaw_rate', unit: 'rad/s', label: 'mean yaw rate', f: (t, v) => Math.abs(mean(v)) },
};

/** Reference and engine value of the scenario's summary for one replayed window. */
export function summarise(kind, rep) {
  const s = SUMMARIES[kind];
  const ref = rep.ref[s.channel];
  const pred = rep.pred[s.channel];
  if (!ref || ref.length < 2) return null;
  const r = s.f(rep.t, ref);
  const p = finite(pred) ? s.f(rep.t, pred) : NaN;
  return { kind, ref: r, pred: p };
}

/**
 * Relative error of a set of summaries: |pred - ref| summed over |ref|
 * summed, so small reference values do not blow it up.
 */
export function summaryError(items) {
  const ok = items.filter(Boolean);
  if (!ok.length) return null;
  let num = 0;
  let den = 0;
  for (const x of ok) {
    num += Number.isFinite(x.pred) ? Math.abs(x.pred - x.ref) : Math.abs(x.ref) + 1;
    den += Math.abs(x.ref);
  }
  return { n: ok.length, relative: den > 0 ? num / den : NaN };
}
