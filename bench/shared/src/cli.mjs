#!/usr/bin/env node
// bolid-bench command line. Run from bench/: npm run bench -- <command> ...
//
//   fit      --engine jolt --dataset DIR [--out results] [--vehicle a,b] [--jobs 4] [--budget 2000] [--seed 1]
//   report   [--out results]
//   describe --dataset DIR --vehicle ID
//   engines
import { mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { parseArgs } from 'node:util';
import { listRuns, loadRun, usableRuns } from './dataset.mjs';
import { describeVehicle } from './describe.mjs';
import { engineNames, loadEngine } from './engines.mjs';
import { fitVehicle } from './fit.mjs';
import { writeReport } from './report.mjs';

const { positionals, values: opt } = parseArgs({
  allowPositionals: true,
  options: {
    engine: { type: 'string' },
    dataset: { type: 'string' },
    out: { type: 'string', default: 'results' },
    vehicle: { type: 'string' },
    jobs: { type: 'string', default: '4' },
    budget: { type: 'string', default: '2000' },
    seed: { type: 'string', default: '1' },
  },
});
const command = positionals[0];
const say = (...a) => console.log(...a);

if (command === 'engines') {
  say(engineNames().join('\n'));
} else if (command === 'describe') {
  const runs = usableRuns(listRuns(opt.dataset)[opt.vehicle] ?? []).map(loadRun);
  say(JSON.stringify(describeVehicle(runs), null, 2));
} else if (command === 'fit') {
  if (!opt.engine || !opt.dataset) throw new Error('fit needs --engine and --dataset');
  const vehicles = opt.vehicle ? opt.vehicle.split(',') : Object.keys(listRuns(opt.dataset)).sort();
  // Results go under the engine's own name, which can differ from the
  // folder it is loaded from (an engine can describe a variant of itself).
  const dir = join(opt.out, (await loadEngine(opt.engine)).name);
  mkdirSync(dir, { recursive: true });
  for (const vehicle of vehicles) {
    const result = await fitVehicle({
      engineName: opt.engine, datasetDir: opt.dataset, vehicle,
      jobs: Number(opt.jobs), budget: Number(opt.budget), seed: Number(opt.seed), log: say,
    });
    const file = join(dir, `${vehicle}.json`);
    writeFileSync(file, `${JSON.stringify(result, null, 1)}\n`);
    const v = result.scores.fitted.validation;
    const line = Object.entries(v).map(([s, x]) => `${s} ${Math.sqrt(x.loss).toFixed(3)}`).join(', ');
    say(`${vehicle}: written ${file} in ${result.wall_time.toFixed(0)} s; validation NRMSE ${line}`);
  }
  writeReport(opt.out);
} else if (command === 'report') {
  writeReport(opt.out);
  say(`written ${join(opt.out, 'report.md')}`);
} else {
  say('usage: cli.mjs fit|report|describe|engines (see the header of shared/src/cli.mjs)');
  process.exitCode = 1;
}
