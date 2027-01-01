#!/usr/bin/env node
// The track car, from its recordings to an engine's car. From bench/:
//
//   npm run track -- download            the two recordings (590 MB) to ../datasets/track
//   npm run track -- import              the recordings to a dataset the bench reads
//   npm run track -- fit [--engine a,b] [--jobs 4] [--budget 4000] [--seed 1]
//   npm run track -- specs               the fitted cars to ../viewer/cars/track-car.json
//   npm run track -- all                 the four, one after the other
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { fitVehicle } from '../../shared/src/fit.mjs';
import { describeCar } from './car.mjs';
import { download, recordingFile } from './download.mjs';
import { clear, importRecording } from './import.mjs';
import { specs } from './specs.mjs';

const here = (path) => fileURLToPath(new URL(path, import.meta.url));
const read = (path) => JSON.parse(readFileSync(path, 'utf8'));
const { positionals: [command], values: opt } = parseArgs({
  allowPositionals: true,
  options: {
    engine: { type: 'string', default: 'bolid-sim,bolid-sim-lite' },
    dataset: { type: 'string', default: here('../../../datasets/track') },
    out: { type: 'string', default: here('../../results/track') },
    jobs: { type: 'string', default: '4' },
    budget: { type: 'string', default: '4000' },
    seed: { type: 'string', default: '1' },
  },
});
const car = read(here('../car.json'));
const desc = describeCar(car);
const recordings = join(opt.dataset, 'recordings');
const resultFile = (engine) => join(opt.out, `${engine}.json`);
const engines = opt.engine.split(',');

const COMMANDS = {
  download: () => download(car.recordings, recordings, console.log),
  async import() {
    clear(opt.dataset);
    for (const r of car.recordings) {
      const counts = await importRecording(recordingFile(recordings, r), r, car, desc, opt.dataset);
      console.log(`${r.id} (${r.split}): ${Object.entries(counts).map(([s, n]) => `${n} ${s}`).join(', ')}`);
    }
  },
  async fit() {
    mkdirSync(opt.out, { recursive: true });
    for (const engine of engines) {
      const result = await fitVehicle({
        engineName: engine, datasetDir: opt.dataset, vehicle: desc.id, description: desc, protocol: read(here('../protocol.json')),
        jobs: Number(opt.jobs), budget: Number(opt.budget), seed: Number(opt.seed), log: console.log,
      });
      writeFileSync(resultFile(engine), `${JSON.stringify(result, null, 1)}\n`);
      for (const split of ['train', 'validation']) {
        for (const [stage, s] of Object.entries(result.scores.fitted[split])) {
          console.log(`${engine} ${split} ${stage}: NRMSE ${Math.sqrt(s.loss).toFixed(3)}; RMS error ${Object.entries(s.channels).map(([c, x]) => `${c} ${x.rmse.toPrecision(3)}`).join(', ')}`);
        }
      }
      console.log(`${engine}: written ${resultFile(engine)} in ${result.wall_time.toFixed(0)} s`);
    }
  },
  async specs() {
    const file = here('../../../viewer/cars/track-car.json');
    mkdirSync(here('../../../viewer/cars/'), { recursive: true });
    writeFileSync(file, await specs(car, engines.map((e) => read(resultFile(e)))));
    console.log(`written ${file}`);
  },
  async all() {
    for (const name of ['download', 'import', 'fit', 'specs']) await COMMANDS[name]();
  },
};
if (COMMANDS[command]) await COMMANDS[command]();
else {
  console.log(`usage: npm run track -- ${Object.keys(COMMANDS).join('|')} (see the header of track/src/cli.mjs)`);
  process.exitCode = 1;
}
