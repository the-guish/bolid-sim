// The page: picks a scenario, runs it at its own pace and draws it.

import { loadEngine } from '../../js/bolid.mjs';
import { Picture } from './draw.mjs';
import { defaults, GROUPS, SCENARIOS } from './scenarios.mjs';
import { Stage } from './stage.mjs';

const BUILDS = { 'bolid-sim': 'bolid_sim', 'bolid-sim-lite': 'bolid_sim_lite' };
const TRAIL = 4000; // points kept of a path
const $ = (id) => document.getElementById(id);

const picture = new Picture($('canvas'));
const engines = {};
let scenario;
let options;
let view;
let stage;
let run;
let trails;
let playing = true;
let owed = 0; // seconds the run is behind the clock

const json = (path) => fetch(new URL(path, import.meta.url)).then((r) => r.json());

// The engine chosen, its baseline, and the track car with its own.
async function engine() {
  const name = $('engine').value;
  engines[name] ??= Promise.all([
    loadEngine(new URL(`../../target/wasm32-unknown-unknown/release/${BUILDS[name]}.wasm`, import.meta.url)),
    json(`../baselines/${name}.json`),
    json('../cars/track-car.json'),
    json(`../baselines/track-car/${name}.json`),
  ]);
  return engines[name];
}

// Starts the scenario again, as the controls say.
async function restart() {
  const [loaded, baseline, cars, track] = await engine();
  stage?.free();
  stage = new Stage(loaded, 1 / Number($('rate').value));
  run = scenario.build(stage, options, { ...baseline, track: { ...track, config: cars.engines[$('engine').value].config } });
  trails = (run.trails ?? []).map((thing) => ({ thing, points: [[...thing.p]] }));
  owed = 0;
  show();
}

function pick(id) {
  scenario = SCENARIOS.find((s) => s.id === id) ?? SCENARIOS[0];
  options = defaults(scenario);
  view = { ...scenario.view };
  for (const a of $('scenarios').querySelectorAll('a')) a.toggleAttribute('aria-current', a.hash === `#${scenario.id}`);
  $('title').textContent = scenario.title;
  $('text').textContent = scenario.text;
  $('source').textContent = scenario.source.name;
  $('source').href = scenario.source.url;
  $('options').replaceChildren(...Object.entries(scenario.options).map(([key, { label, choices }]) => {
    const select = document.createElement('select');
    select.append(...choices.map(([value, name]) => new Option(name, value, false, value === options[key])));
    select.addEventListener('change', () => {
      options[key] = select.value;
      play(true);
      restart().catch(failed);
    });
    const line = document.createElement('label');
    line.append(label, select);
    return line;
  }));
  play(true);
  return restart();
}

function play(on) {
  playing = on;
  $('play').textContent = on ? 'Pause' : 'Play';
}

const seconds = () => run.seconds ?? scenario.seconds;
const over = () => stage.time >= seconds() - stage.dt / 2;

function step() {
  stage.step();
  run.after?.();
  for (const { thing, points } of trails) {
    points.push([...thing.p]);
    if (points.length > TRAIL) points.shift();
  }
}

function show() {
  const { car } = run;
  const marks = { trails: trails.map((t) => t.points), lines: run.lines ?? [], grid: car ? 2 : 0, loads: run.loads ? car.wheels : [] };
  picture.draw(stage, marks, car ? { ...view, ...following(car) } : view);
  const { what, expected, got, ok, against = 'published' } = run.reading();
  $('what').textContent = `${what}, ${against}`;
  $('expected').textContent = expected;
  $('got').textContent = got;
  $('verdict').textContent = ok === null ? 'running…' : ok ? 'matches' : 'does not match';
  $('verdict').dataset.ok = ok;
  $('time').textContent = `${stage.time.toFixed(2)} s of ${seconds()} s`;
}

// Where to look from to keep a car in sight.
function following({ p, q }) {
  const [x, y] = run.still ?? p;
  const heading = run.behind ? Math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2)) : 0;
  return { centre: [x + view.centre[0], y + view.centre[1], view.centre[2]], width: run.width ?? view.width, yaw: view.yaw + (heading * 180) / Math.PI };
}

let last = performance.now();
function frame(now) {
  const passed = Math.min(0.1, (now - last) / 1000); // a tab left and come back to does not catch up
  last = now;
  if (stage && playing) {
    owed += passed * Number($('speed').value);
    const until = performance.now() + 12; // leave the browser time to draw
    while (owed >= stage.dt && !over()) {
      step();
      owed -= stage.dt;
      if (performance.now() > until) owed = 0;
    }
    if (over()) play(false);
    show();
  }
  requestAnimationFrame(frame);
}

function failed(error) {
  $('verdict').textContent = `${error.message}. Were the engines built (npm start does it)?`;
  $('verdict').dataset.ok = false;
}

for (const [group, scenarios] of Object.entries(GROUPS)) {
  $('scenarios').append(
    Object.assign(document.createElement('strong'), { textContent: group }),
    ...scenarios.map(({ id, title }) => Object.assign(document.createElement('a'), { href: `#${id}`, textContent: title })),
  );
}
for (const id of ['engine', 'rate']) {
  $(id).addEventListener('change', () => {
    play(true);
    restart().catch(failed);
  });
}
$('play').addEventListener('click', async () => {
  if (!playing && over()) await restart();
  play(!playing);
});
$('restart').addEventListener('click', () => {
  play(true);
  restart().catch(failed);
});
$('step').addEventListener('click', () => {
  play(false);
  if (!over()) step();
  show();
});
$('canvas').addEventListener('pointerdown', (e) => $('canvas').setPointerCapture(e.pointerId));
$('canvas').addEventListener('pointermove', (e) => {
  if (!e.buttons || !stage) return;
  view.yaw -= e.movementX * 0.4;
  view.pitch = Math.max(-5, Math.min(89, view.pitch + e.movementY * 0.4));
  show();
});
window.addEventListener('resize', () => stage && show());
window.addEventListener('hashchange', () => pick(location.hash.slice(1)).catch(failed));
pick(location.hash.slice(1)).catch(failed);
requestAnimationFrame(frame);
