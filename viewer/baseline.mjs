// Records the baselines again (npm run baseline): each engine's default car
// through every manoeuvre, as it drives now. Run it when a change to an
// engine was meant to change how cars drive and a human has agreed to it
// (../AGENTS.md), and commit what it writes with that change: the diff is
// what the change did. A name records only one of the two sets of cars:
// npm run baseline -- default, or npm run baseline -- track-car.

import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { loadEngine } from '../js/bolid.mjs';
import { distances, drive, LIMITS, MANOEUVRES, RATE, strayed } from './src/manoeuvres.mjs';
import { Stage } from './src/stage.mjs';
import { driveTrackCar, TRACK_MANOEUVRES } from './src/track-car.mjs';

const BUILDS = { 'bolid-sim': 'bolid_sim', 'bolid-sim-lite': 'bolid_sim_lite' };

export const record = (engine, name, changes) => recorded(engine, (stage, seen) => drive(stage, name, { changes, seen }));
export const recordTrackCar = (engine, name, config, changes) => recorded(engine, (stage, seen) => driveTrackCar(stage, name, config, { changes, seen }));

function recorded(engine, start) {
  const stage = new Stage(engine, 1 / RATE);
  const checkpoints = [];
  const run = start(stage, (c) => checkpoints.push(c.map((n) => Number(n.toFixed(3)))));
  while (stage.time < run.seconds - stage.dt / 2) {
    stage.step();
    run.after();
  }
  stage.free();
  return checkpoints;
}

export const wasm = (name) => new URL(`../target/wasm32-unknown-unknown/release/${BUILDS[name]}.wasm`, import.meta.url);
export const file = (name) => new URL(`baselines/${name}.json`, import.meta.url);
export const trackCarFile = (name) => new URL(`baselines/track-car/${name}.json`, import.meta.url);
export const trackCarConfig = async (name) => JSON.parse(await readFile(new URL('cars/track-car.json', import.meta.url), 'utf8')).engines[name].config;
export const ENGINES = Object.keys(BUILDS);

// A checkpoint to a line, so that a diff shows which ones moved.
function text(car, manoeuvres) {
  const head = {
    what: `${car}, as it drove when this was recorded (npm run baseline). Its own past, not a reference.`,
    steps_per_second: RATE,
    limits: LIMITS,
    columns: ['t s', 'x m', 'y m', 'heading deg', 'speed m/s', 'turn deg/s'],
  };
  const body = Object.entries(manoeuvres).map(([id, rows]) => `    "${id}": [\n${rows.map((r) => `      ${JSON.stringify(r)}`).join(',\n')}\n    ]`);
  return `${JSON.stringify(head, null, 2).slice(0, -2)},\n  "manoeuvres": {\n${body.join(',\n')}\n  }\n}\n`;
}

const SETS = {
  default: {
    car: (name) => `${name}'s default car`,
    file,
    manoeuvres: MANOEUVRES,
    recorder: async () => record,
  },
  'track-car': {
    car: (name) => `The track car as fitted for ${name} (cars/track-car.json)`,
    file: trackCarFile,
    manoeuvres: TRACK_MANOEUVRES,
    recorder: async (name) => {
      const config = await trackCarConfig(name);
      return (engine, id) => recordTrackCar(engine, id, config);
    },
  },
};

if (process.argv[1] === import.meta.filename) {
  const only = process.argv[2];
  if (only && !SETS[only]) throw new Error(`no set of cars "${only}" (have: ${Object.keys(SETS).join(', ')})`);
  await mkdir(new URL('baselines/track-car/', import.meta.url), { recursive: true });
  for (const name of ENGINES) {
    const engine = await loadEngine(wasm(name));
    for (const set of only ? [SETS[only]] : Object.values(SETS)) {
      const before = await readFile(set.file(name), 'utf8').then(JSON.parse, () => null);
      const recorder = await set.recorder(name);
      const now = Object.fromEntries(Object.keys(set.manoeuvres).map((id) => [id, recorder(engine, id)]));
      await writeFile(set.file(name), text(set.car(name), now));
      for (const [id, rows] of Object.entries(now)) {
        const old = before?.manoeuvres[id];
        const far = old?.length === rows.length ? Math.max(...rows.map((r, i) => strayed(r, old[i], distances(old)[i], LIMITS))) : NaN;
        console.log(`${name} ${id}: ${Number.isNaN(far) ? 'new' : `moved by up to ${Math.round(100 * far)} % of a limit`}`);
      }
    }
  }
}
