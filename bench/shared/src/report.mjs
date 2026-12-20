// Collects every fitted car under results/<engine>/<vehicle>.json into one
// report (report.md and report.json), per engine and across engines.
import { existsSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { PROTOCOL } from './fit.mjs';
import { SUMMARIES } from './metrics.mjs';

const median = (xs) => {
  const s = xs.filter(Number.isFinite).sort((a, b) => a - b);
  if (!s.length) return NaN;
  const m = s.length >> 1;
  return s.length % 2 ? s[m] : 0.5 * (s[m - 1] + s[m]);
};
const geomean = (xs) => {
  const ok = xs.filter((x) => Number.isFinite(x) && x > 0);
  return ok.length ? Math.exp(ok.reduce((a, x) => a + Math.log(x), 0) / ok.length) : NaN;
};
const f3 = (x) => (Number.isFinite(x) ? x.toFixed(3) : '–');
const pct = (x) => (Number.isFinite(x) ? `${(100 * x).toFixed(1)} %` : '–');

/** A vehicle's score for one split: per-stage NRMSE (sqrt of the mean loss) and their geometric mean. */
export function vehicleScore(scores, split = 'validation') {
  const s = scores[split] ?? {};
  const stages = Object.fromEntries(PROTOCOL.stages.map((st) => [st.name, s[st.name] ? Math.sqrt(s[st.name].loss) : NaN]));
  return { stages, overall: geomean(Object.values(stages)) };
}

export function loadResults(outDir) {
  const engines = {};
  if (!existsSync(outDir)) return engines;
  for (const e of readdirSync(outDir).sort()) {
    const dir = join(outDir, e);
    if (!statSync(dir).isDirectory()) continue;
    const cars = readdirSync(dir).filter((f) => f.endsWith('.json')).sort()
      .map((f) => JSON.parse(readFileSync(join(dir, f), 'utf8')));
    if (cars.length) engines[e] = cars;
  }
  return engines;
}

export function buildReport(engines) {
  const report = { protocol: PROTOCOL, engines: {} };
  for (const [name, cars] of Object.entries(engines)) {
    const vehicles = {};
    for (const car of cars) {
      const v = car.scores.fitted.validation;
      vehicles[car.vehicle] = {
        fitted: vehicleScore(car.scores.fitted),
        initial: vehicleScore(car.scores.initial),
        train: vehicleScore(car.scores.fitted, 'train'),
        blown_up: Object.values(v).reduce((a, x) => a + x.blown_up, 0),
        channels: Object.fromEntries(Object.entries(v).map(([st, x]) => [st, x.channels])),
        summaries: Object.assign({}, ...Object.values(v).map((x) => x.summaries)),
        wall_time: car.wall_time,
      };
    }
    const overall = Object.values(vehicles).map((x) => x.fitted.overall);
    // Vehicles scored on every stage: the only fair basis for one number.
    const full = Object.values(vehicles).filter((x) => PROTOCOL.stages.every((st) => Number.isFinite(x.fitted.stages[st.name])));
    const stageCounts = Object.fromEntries(PROTOCOL.stages.map((st) => [st.name, Object.values(vehicles).filter((x) => Number.isFinite(x.fitted.stages[st.name])).length]));
    const worst = Object.entries(vehicles).sort((a, b) => b[1].fitted.overall - a[1].fitted.overall)[0];
    const stageMedians = Object.fromEntries(PROTOCOL.stages.map((st) => [st.name, median(Object.values(vehicles).map((x) => x.fitted.stages[st.name]))]));
    const channelMedians = {};
    for (const st of PROTOCOL.stages) {
      const names = new Set(Object.values(vehicles).flatMap((x) => Object.keys(x.channels[st.name] ?? {})));
      channelMedians[st.name] = Object.fromEntries([...names].map((c) => [c, {
        nrmse: median(Object.values(vehicles).map((x) => x.channels[st.name]?.[c]?.nrmse)),
      }]));
    }
    const scenarios = [...new Set(Object.values(vehicles).flatMap((x) => Object.keys(x.summaries)))];
    const summaryMedians = Object.fromEntries(scenarios.map((s) => [s, median(Object.values(vehicles).map((x) => x.summaries[s]?.relative))]));
    report.engines[name] = {
      engine: cars[0].engine,
      step_hz: cars[0].protocol.step_hz,
      global: {
        complete: median(full.map((x) => x.fitted.overall)),
        completeVehicles: full.length,
        median: median(overall),
        worst: worst ? { vehicle: worst[0], score: worst[1].fitted.overall } : null,
        vehicles: overall.length,
      },
      stageMedians, stageCounts, channelMedians, summaryMedians, vehicles,
    };
  }
  return report;
}

export function reportMarkdown(report) {
  const L = [];
  const stages = PROTOCOL.stages.map((s) => s.name);
  L.push('# Engine fit report', '');
  L.push('Each engine\'s car is tuned to every reference vehicle on the training runs, then scored on the');
  L.push('held-out runs (the middle run of every scenario, and every run of the stages that are never fitted).');
  L.push('Scores are normalised RMS errors over open-loop replay windows: 1.0 is what an engine gets by');
  L.push('keeping the state the window starts in, 0 is a perfect match. See bench/README.md.', '');
  const names = Object.keys(report.engines);
  if (names.length > 1) {
    L.push('## Engines compared', '', `| Vehicle | ${names.join(' | ')} |`, `|---|${names.map(() => '---:').join('|')}|`);
    const vs = [...new Set(names.flatMap((n) => Object.keys(report.engines[n].vehicles)))].sort();
    for (const v of vs) L.push(`| ${v} | ${names.map((n) => f3(report.engines[n].vehicles[v]?.fitted.overall)).join(' | ')} |`);
    L.push(`| **median, vehicles with every stage** | ${names.map((n) => f3(report.engines[n].global.complete)).join(' | ')} |`, '');
  }
  for (const [name, e] of Object.entries(report.engines)) {
    L.push(`## ${name}`, '', `${e.engine.description}, stepped at ${e.step_hz} Hz.`, '');
    L.push(`**Global score: ${f3(e.global.complete)}**, the median over the ${e.global.completeVehicles} vehicles scored on every stage.`,
      `Over all ${e.global.vehicles} vehicles, each on the stages it has data for: median ${f3(e.global.median)}` +
      (e.global.worst ? `, worst ${e.global.worst.vehicle} ${f3(e.global.worst.score)}.` : '.'), '');
    L.push(`| Vehicle | ${stages.join(' | ')} | overall | untuned | train | blown-up windows |`);
    L.push(`|---|${stages.map(() => '---:').join('|')}|---:|---:|---:|---:|`);
    for (const [v, x] of Object.entries(e.vehicles)) {
      L.push(`| ${v} | ${stages.map((s) => f3(x.fitted.stages[s])).join(' | ')} | **${f3(x.fitted.overall)}** | ${f3(x.initial.overall)} | ${f3(x.train.overall)} | ${x.blown_up} |`);
    }
    L.push(`| **median** | ${stages.map((s) => f3(e.stageMedians[s])).join(' | ')} | **${f3(e.global.median)}** | | | |`);
    L.push(`| vehicles scored | ${stages.map((s) => e.stageCounts[s]).join(' | ')} | ${e.global.vehicles} | | | |`, '');
    L.push('Median NRMSE per channel (validation; wheel channels are the mean of the four wheels):', '');
    for (const s of stages) {
      const ch = Object.entries(e.channelMedians[s] ?? {});
      const wheels = {};
      const rest = [];
      for (const [c, x] of ch) {
        const m = /^(fl|fr|rl|rr)_(\w+)$/.exec(c);
        if (m) (wheels[`wheel ${m[2] === 'fz' ? 'load' : m[2]}`] ??= []).push(x.nrmse);
        else rest.push([c, x.nrmse]);
      }
      for (const [k, xs] of Object.entries(wheels)) rest.push([k, xs.reduce((a, b) => a + b, 0) / xs.length]);
      if (rest.length) L.push(`- ${s}: ${rest.map(([c, x]) => `${c} ${f3(x)}`).join(', ')}`);
    }
    L.push('', 'Median relative error of each scenario\'s summary (validation):', '');
    L.push('| Scenario | Summary | Median error |', '|---|---|---:|');
    for (const [s, x] of Object.entries(e.summaryMedians)) {
      const kind = PROTOCOL.summaries[s];
      L.push(`| ${s} | ${SUMMARIES[kind]?.label ?? kind} | ${pct(x)} |`);
    }
    L.push('');
  }
  return L.join('\n');
}

export function writeReport(outDir) {
  const report = buildReport(loadResults(outDir));
  writeFileSync(join(outDir, 'report.json'), `${JSON.stringify(report, null, 1)}\n`);
  writeFileSync(join(outDir, 'report.md'), `${reportMarkdown(report)}\n`);
  return report;
}
