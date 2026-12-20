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
      global: { median: median(overall), worst: worst ? { vehicle: worst[0], score: worst[1].fitted.overall } : null, vehicles: overall.length },
      stageMedians, channelMedians, summaryMedians, vehicles,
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
    L.push(`| **median** | ${names.map((n) => f3(report.engines[n].global.median)).join(' | ')} |`, '');
  }
  for (const [name, e] of Object.entries(report.engines)) {
    L.push(`## ${name}`, '', `${e.engine.description}, stepped at ${e.step_hz} Hz.`, '');
    L.push(`**Global score (median over ${e.global.vehicles} vehicles): ${f3(e.global.median)}**` +
      (e.global.worst ? `; worst: ${e.global.worst.vehicle} ${f3(e.global.worst.score)}.` : '.'), '');
    L.push(`| Vehicle | ${stages.join(' | ')} | overall | untuned | train | blown-up windows |`);
    L.push(`|---|${stages.map(() => '---:').join('|')}|---:|---:|---:|---:|`);
    for (const [v, x] of Object.entries(e.vehicles)) {
      L.push(`| ${v} | ${stages.map((s) => f3(x.fitted.stages[s])).join(' | ')} | **${f3(x.fitted.overall)}** | ${f3(x.initial.overall)} | ${f3(x.train.overall)} | ${x.blown_up} |`);
    }
    L.push(`| **median** | ${stages.map((s) => f3(e.stageMedians[s])).join(' | ')} | **${f3(e.global.median)}** | | | |`, '');
    L.push('Median NRMSE per channel (validation):', '');
    for (const s of stages) {
      const ch = Object.entries(e.channelMedians[s] ?? {});
      if (ch.length) L.push(`- ${s}: ${ch.map(([c, x]) => `${c} ${f3(x.nrmse)}`).join(', ')}`);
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
