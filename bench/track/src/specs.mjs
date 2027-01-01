// The fitted cars as one file to commit: what was measured of the car, where
// from, and for each engine the config that the fit arrived at. Nothing of
// the recorded driving is in it, only how far from it each engine was.
import { loadEngine } from '../../shared/src/engines.mjs';
import { withUnknowns } from '../../shared/src/unknowns.mjs';

const round = (x) => (Number.isFinite(x) ? Number(x.toPrecision(5)) : x);

// [name, index, value] entries as { name: value, or a value for each index }.
export function compact(entries) {
  const out = {};
  for (const [name, index, value] of entries) (out[name] ??= [])[index] = round(value);
  return Object.fromEntries(Object.entries(out).map(([name, all]) => [name, all.length === 1 ? all[0] : Array.from(all, (x) => x ?? 0)]));
}

// RMS errors on the recording the fit never saw, in each channel's own units.
function errors(scores) {
  return Object.fromEntries(Object.entries(scores).map(([stage, s]) => [stage, {
    nrmse: round(Math.sqrt(s.loss)),
    rms_error: Object.fromEntries(Object.entries(s.channels).map(([c, x]) => [c, Number(x.rmse.toPrecision(3))])),
  }]));
}

const UNITS = 'SI, angles in radians; nrmse 1 is as good as supposing that nothing changes for 3 s';

export async function specs(car, results) {
  const engines = {};
  for (const result of results) {
    const engine = await loadEngine(result.engine.name);
    if (!engine.configEntries) continue; // an engine whose car is not a list of numbers
    const values = Object.fromEntries(result.parameters.map((p) => [p.name, p.value]));
    engines[engine.name] = {
      version: engine.version,
      guesses_fitted: Object.fromEntries(result.description.unknowns.map(({ name }) => [name, round(values[name])])),
      held_out: errors(result.scores.fitted.validation),
      config: compact(engine.configEntries(withUnknowns(result.description, values), values)),
    };
  }
  const { recordings, ...measured } = car;
  const file = {
    how: 'Written by `npm run track -- specs` in bench/ (bench/track/README.md). Do not edit by hand.',
    fitted_on: recordings.filter((r) => r.split === 'train').map((r) => r.id),
    held_out: recordings.filter((r) => r.split === 'validation').map((r) => r.id),
    units: UNITS,
    measured,
    engines,
  };
  // A list of numbers stays on its line.
  return `${JSON.stringify(file, null, 2).replace(/\[\s+([-\d.e+,\s]+?)\s+\]/g, (_, list) => `[${list.replace(/\s+/g, ' ')}]`)}\n`;
}
