// Records the baselines again (npm run baseline): each engine's default car
// through every manoeuvre, as it drives now. Run it when a change to an
// engine was meant to change how cars drive and a human has agreed to it
// (../AGENTS.md), and commit what it writes with that change: the diff is
// what the change did.

import { readFile, writeFile } from 'node:fs/promises';
import { loadEngine } from '../js/bolid.mjs';
import { distances, drive, LIMITS, MANOEUVRES, RATE, strayed } from './src/manoeuvres.mjs';
import { Stage } from './src/stage.mjs';

const BUILDS = { 'bolid-sim': 'bolid_sim', 'bolid-sim-lite': 'bolid_sim_lite' };

export function record(engine, name, changes) {
  const stage = new Stage(engine, 1 / RATE);
  const checkpoints = [];
  const run = drive(stage, name, { changes, seen: (c) => checkpoints.push(c.map((n) => Number(n.toFixed(3)))) });
  while (stage.time < run.seconds - stage.dt / 2) {
    stage.step();
    run.after();
  }
  stage.free();
  return checkpoints;
}

export const wasm = (name) => new URL(`../target/wasm32-unknown-unknown/release/${BUILDS[name]}.wasm`, import.meta.url);
export const file = (name) => new URL(`baselines/${name}.json`, import.meta.url);
export const ENGINES = Object.keys(BUILDS);

// A checkpoint to a line, so that a diff shows which ones moved.
function text(name, manoeuvres) {
  const head = {
    what: `${name}'s default car, as it drove when this was recorded (npm run baseline). Its own past, not a reference.`,
    steps_per_second: RATE,
    limits: LIMITS,
    columns: ['t s', 'x m', 'y m', 'heading deg', 'speed m/s', 'turn deg/s'],
  };
  const body = Object.entries(manoeuvres).map(([id, rows]) => `    "${id}": [\n${rows.map((r) => `      ${JSON.stringify(r)}`).join(',\n')}\n    ]`);
  return `${JSON.stringify(head, null, 2).slice(0, -2)},\n  "manoeuvres": {\n${body.join(',\n')}\n  }\n}\n`;
}

if (process.argv[1] === import.meta.filename) {
  for (const name of ENGINES) {
    const engine = await loadEngine(wasm(name));
    const before = await readFile(file(name), 'utf8').then(JSON.parse, () => null);
    const now = Object.fromEntries(Object.keys(MANOEUVRES).map((id) => [id, record(engine, id)]));
    await writeFile(file(name), text(name, now));
    for (const [id, rows] of Object.entries(now)) {
      const old = before?.manoeuvres[id];
      const far = old?.length === rows.length ? Math.max(...rows.map((r, i) => strayed(r, old[i], distances(old)[i], LIMITS))) : NaN;
      console.log(`${name} ${id}: ${Number.isNaN(far) ? 'new' : `moved by up to ${Math.round(100 * far)} % of a limit`}`);
    }
  }
}
