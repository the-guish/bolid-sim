// Fits one engine's car to one reference vehicle, stage by stage, then
// scores it on runs the fit never saw. Engine-independent: the engine only
// supplies its parameter space and its car (bench/README.md).
import { readFileSync } from 'node:fs';
import { cmaes } from './cmaes.mjs';
import { listRuns, loadRun, usableRuns } from './dataset.mjs';
import { describeVehicle } from './describe.mjs';
import { loadEngine } from './engines.mjs';
import { aggregate, geomean, windowScales } from './loss.mjs';
import { summaryError } from './metrics.mjs';
import { initialValues, stageParameters, toUnit, withUnit } from './params.mjs';
import { Pool } from './pool.mjs';
import { expandChannels, refValue, spread, windowsForRun } from './replay.mjs';
import { interp } from './dataset.mjs';

export const PROTOCOL = JSON.parse(readFileSync(new URL('./protocol.json', import.meta.url), 'utf8'));

/**
 * Train / validation split: in every scenario with two or more runs, the
 * middle run (by run id) is held out. Scenarios of stages that are not fitted
 * are held out whole. A dataset can say itself what is held out (meta.split).
 */
export function splitRuns(runs, protocol = PROTOCOL) {
  const split = {};
  for (const stage of protocol.stages) {
    for (const scenario of Object.keys(stage.scenarios)) {
      const rs = runs.filter((r) => r.meta.scenario === scenario).sort((a, b) => (a.meta.run_id < b.meta.run_id ? -1 : 1));
      rs.forEach((r, i) => {
        if (r.meta.split) { split[r.meta.run_id] = r.meta.split; return; }
        const held = stage.fit === false || (rs.length >= 2 && i === Math.floor(rs.length / 2));
        split[r.meta.run_id] = held ? 'validation' : 'train';
      });
    }
  }
  return split;
}

/** Every window of the protocol, tagged with its stage, split and channels. */
export function planWindows(runs, protocol = PROTOCOL) {
  const split = splitRuns(runs, protocol);
  const all = [];
  for (const stage of protocol.stages) {
    const channels = expandChannels(stage.channels);
    const nScen = Object.keys(stage.scenarios).length;
    for (const [scenario, opts] of Object.entries(stage.scenarios)) {
      const rs = runs.filter((r) => r.meta.scenario === scenario);
      for (const part of ['train', 'validation']) {
        const ws = rs.filter((r) => split[r.meta.run_id] === part).flatMap((r) => windowsForRun(r, opts));
        const cap = part === 'train'
          ? Math.ceil(protocol.max_windows_per_stage / nScen)
          : protocol.max_eval_windows_per_scenario;
        for (const w of spread(ws, cap)) {
          all.push({
            runId: w.runId, scenario, t0: w.t0, t1: w.t1, stage: stage.name, split: part, channels,
            summary: protocol.summaries[scenario] ?? null,
          });
        }
      }
    }
  }
  return all;
}

/** Loss of one stage's results (loss.aggregate: geometric mean over scenarios). */
const stageLoss = (windows) => (res) => aggregate(res.map((r) => ({ ...r, scenario: windows[r.index].scenario }))).loss;

export async function fitVehicle({
  engineName, datasetDir, vehicle, description, jobs = 4, budget = 2000, seed = 1, protocol = PROTOCOL, log = () => {},
}) {
  const t0 = Date.now();
  const engine = await loadEngine(engineName);
  const infos = usableRuns(listRuns(datasetDir)[vehicle] ?? []);
  if (!infos.length) throw new Error(`no clean runs for ${vehicle} in ${datasetDir}`);
  const runs = infos.map(loadRun);
  const desc = description ?? describeVehicle(runs);
  const windows = planWindows(runs, protocol);
  const byId = Object.fromEntries(runs.map((r) => [r.meta.run_id, r]));
  const scales = windowScales(windows, desc,
    (w, c, t) => refValue(byId[w.runId], desc, c, t), (w, t) => interp(byId[w.runId].state, 'speed', t));
  const space = [...(desc.unknowns ?? []), ...engine.parameterSpace(desc)];
  const stepHz = protocol.step_hz;
  const compareEvery = protocol.compare_every;
  for (const r of runs) { r.state = null; r.inputs = null; } // the workers load their own copies
  log(`${vehicle}: ${infos.length} clean runs, ${windows.length} windows, ${space.length} ${engine.name} parameters`);

  const lossOf = stageLoss(windows);
  const pool = await Pool.create(jobs, { engineName, runInfos: infos, desc, scales, windows, stepHz, compareEvery });
  try {
    const idx = (pred) => windows.map((w, i) => (pred(w) ? i : -1)).filter((i) => i >= 0);
    const fittable = protocol.stages.filter((s) => s.fit !== false);
    const train = Object.fromEntries(fittable.map((s) => [s.name, idx((w) => w.stage === s.name && w.split === 'train')]));
    // A vehicle with no training runs for a stage (a slow vehicle misses the
    // fast scenarios) skips that stage.
    const fitStages = fittable.filter((s) => train[s.name].length > 0);
    let values = initialValues(space);
    const history = [];
    const stageBudget = Math.floor((budget * (1 - protocol.final.budget_share)) / fitStages.length);

    // Every stage's loss and the joint loss are geometric means, as the scores are.
    const optimise = async (label, specs, loss) => {
      if (!specs.length) return;
      const before = (await loss([specs.map((p) => toUnit(p, values[p.name]))]))[0];
      const res = await cmaes(loss, specs.map((p) => toUnit(p, values[p.name])), {
        budget: label === 'final' ? budget - stageBudget * fitStages.length : stageBudget,
        sigma: label === 'final' ? protocol.final.sigma ?? 0.05 : protocol.stage_sigma ?? 0.2,
        seed: seed + history.length,
        lambda: Math.max(jobs * Math.ceil((4 + Math.floor(3 * Math.log(specs.length))) / jobs), jobs),
        onGeneration: (g) => { if (g.gen % 5 === 0) log(`  ${label} gen ${g.gen}: best ${g.best.toFixed(4)} sigma ${g.sigma.toFixed(3)}`); },
      });
      if (res.f < before) values = withUnit(values, specs, res.x);
      history.push({ stage: label, parameters: specs.map((p) => p.name), before, after: Math.min(res.f, before), evals: res.evals });
      log(`  ${label}: ${before.toFixed(4)} -> ${Math.min(res.f, before).toFixed(4)} (${res.evals} evaluations)`);
    };

    // Joint loss of some stages on their training windows: the geometric mean
    // of the stage losses. Each stage is fitted on itself and every stage
    // before it, so tuning a later stage cannot undo an earlier one through
    // the parameters they share.
    const jointLoss = (stages, specs) => (points) => Promise.all(points.map(async (u) => {
      const vals = withUnit(values, specs, u);
      return geomean(await Promise.all(stages.map((st) => pool.run(vals, train[st.name]).then(lossOf))));
    }));

    const initial = { ...values };
    for (const [k, stage] of fitStages.entries()) {
      const specs = stageParameters(space, stage.name);
      await optimise(stage.name, specs, jointLoss(fitStages.slice(0, k + 1), specs));
    }
    const finalSpecs = stageParameters(space, 'final');
    await optimise('final', finalSpecs, jointLoss(fitStages, finalSpecs));

    const everything = windows.map((_, i) => i);
    const scoreOf = async (vals) => scoreWindows(windows, await pool.runSplit(vals, everything, true), protocol);
    const result = {
      engine: { name: engine.name, version: engine.version, description: engine.description },
      vehicle,
      dataset: datasetDir,
      protocol: { step_hz: stepHz, compare_every: compareEvery },
      seed,
      budget,
      wall_time: 0,
      description: desc,
      scales,
      parameters: space.map((p) => ({ ...p, value: values[p.name], tuned: p.stages.length > 0 })),
      history,
      scores: { initial: await scoreOf(initial), fitted: await scoreOf(values) },
    };
    result.wall_time = (Date.now() - t0) / 1000;
    return result;
  } finally {
    await pool.close();
  }
}

/** Scores per split and stage: loss, per-channel errors, summary errors per scenario. */
export function scoreWindows(windows, results, protocol = PROTOCOL) {
  const out = {};
  for (const split of ['train', 'validation']) {
    out[split] = {};
    for (const stage of protocol.stages) {
      const rs = results.filter((r) => windows[r.index].stage === stage.name && windows[r.index].split === split);
      if (!rs.length) continue;
      const agg = aggregate(rs.map((r) => ({ scenario: windows[r.index].scenario, loss: r.loss, n: r.n, channels: r.channels })));
      const summaries = {};
      for (const scen of Object.keys(stage.scenarios)) {
        const items = rs.filter((r) => windows[r.index].scenario === scen).map((r) => r.summary);
        const e = summaryError(items);
        if (e) summaries[scen] = { kind: protocol.summaries[scen], ...e };
      }
      out[split][stage.name] = {
        ...agg, blown_up: rs.filter((r) => !r.finite).length, summaries,
      };
    }
  }
  return out;
}
