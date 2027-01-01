// The regression test for cars: each engine's default car through standard
// manoeuvres, held to checkpoints recorded in ../baselines/.
//
// The checkpoints are the engine's own, from when they were recorded. They
// say whether the car still drives as it did, not whether that is right:
// ../../docs/chrono-checkpoints.md is the plan to take them from Chrono.
//
// The manoeuvres are named as in refgen/catalogue/scenarios.json and shaped
// like them, without its drivers: every input is a function of time alone.

import { rotate } from './maths.mjs';

const DEGREES = 180 / Math.PI;
export const RATE = 240; // steps a second the checkpoints are recorded and tested at
const EVERY = 0.5; // seconds between checkpoints

// How far from a checkpoint is still inside. Position: a share of the
// distance driven by then, and at least so much.
export const LIMITS = { position_share: 0.01, position_least: 0.1, heading: 0.5, speed: 0.2, turn: 0.5 };

export const ramp = (t, from, over) => Math.min(1, Math.max(0, (t - from) / over));

// Steering in [-1, 1], throttle and braking in [0, 1], at a time.
export const MANOEUVRES = {
  full_throttle: { title: 'full throttle from rest', speed: 0, seconds: 12, throttle: () => 1 },
  coast_down: { title: 'coasting down', speed: 30, seconds: 8 },
  straight_braking: { title: 'straight braking', speed: 30, seconds: 5, braking: (t) => 0.6 * ramp(t, 0, 0.2) },
  ramp_steer: { title: 'slowly tighter turn', speed: 20, seconds: 8, steering: (t) => 0.05 * t, throttle: () => 0.15 },
  step_steer: { title: 'step of steering', speed: 20, seconds: 4, steering: (t) => 0.08 * ramp(t, 0, 0.15), throttle: () => 0.15 },
  frequency_sweep: {
    title: 'faster and faster weaving', speed: 20, seconds: 10, throttle: () => 0.15,
    steering: (t) => 0.04 * Math.sin(2 * Math.PI * (0.1 * t + (2.9 * t * t) / 20)), // 0.1 to 3 Hz in 10 s
  },
  sine_with_dwell: {
    title: 'sine with dwell', speed: 22.2, seconds: 5,
    steering: (t) => {
      const [period, hold] = [1 / 0.7, 0.5];
      const turn = t < 0.75 * period ? t : t < 0.75 * period + hold ? 0.75 * period : t - hold; // held at the second peak
      return turn < period ? 0.15 * Math.sin((2 * Math.PI * turn) / period) : 0;
    },
  },
  brake_in_turn: { title: 'braking in a turn', speed: 15, seconds: 5.5, steering: (t) => 0.1 * ramp(t, 0, 0.5), throttle: (t) => (t < 3 ? 0.1 : 0), braking: (t) => 0.4 * ramp(t, 3, 0.2) },
  lift_off_in_turn: { title: 'lifting off in a turn', speed: 20, seconds: 6, steering: (t) => 0.08 * ramp(t, 0, 0.5), throttle: (t) => (t < 3 ? 0.4 : 0) },
};

const none = () => 0;
const RATIOS = [14, 8.5, 5.6, 4.2, 3.4]; // the default gearbox's, to start in a gear that suits the speed

// The engine's default car (only where its wheels are is said again, to draw
// it), or that car with some of its config changed.
function defaultCar(stage, speed, changes) {
  const radius = 0.32;
  const wheels = [[1.35, 0.775], [1.35, -0.775], [-1.35, 0.775], [-1.35, -0.775]].map(([x, y]) => ({ at: [x, y, -0.25], radius }));
  const rpm = (ratio) => ((ratio * speed) / radius) * (60 / (2 * Math.PI));
  const gear = RATIOS.findIndex((ratio) => rpm(ratio) < 3500);
  return stage.car(changes, wheels, {
    p: [0, 0, radius + 0.25], speed, half: [2.1, 0.66, 0.5], offset: [0, 0, 0.2], cabin: true, gear: gear + 1, rpm: Math.max(800, rpm(RATIOS[gear])),
  });
}

// Drives a manoeuvre on a stage.
export function drive(stage, name, { changes = [], seen } = {}) {
  const { speed, seconds, steering = none, throttle = none, braking = none } = MANOEUVRES[name];
  stage.plane([0, 0, 1], 0);
  const car = defaultCar(stage, speed, changes);
  const input = () => stage.drive(car, steering(stage.time), braking(stage.time), throttle(stage.time));
  return watch(stage, car, { seconds, input, seen });
}

// Gives a car its input() before every step (after() goes after each), and
// `seen` a checkpoint [t, x, y, heading, speed, turn] (m, degrees, m/s,
// degrees a second) every half second.
export function watch(stage, car, { seconds, input, seen = () => {} }) {
  const steps = Math.round(EVERY / stage.dt);
  let heading = 0;
  input();
  return {
    car,
    seconds,
    after() {
      const ahead = rotate(car.q, [1, 0, 0]);
      const turned = Math.atan2(ahead[1], ahead[0]) * DEGREES - heading;
      heading += turned - 360 * Math.round(turned / 360); // counted on past half a turn
      if (stage.steps % steps === 0) seen([stage.steps * stage.dt, car.p[0], car.p[1], heading, Math.hypot(car.v[0], car.v[1]), car.w[2] * DEGREES]);
      input();
    },
  };
}

// How far along its limits a checkpoint is from the baseline's: 1 is at the
// edge of one of them.
export function strayed(got, want, driven, limits) {
  const position = Math.max(limits.position_least, limits.position_share * driven);
  return Math.max(
    Math.hypot(got[1] - want[1], got[2] - want[2]) / position,
    Math.abs(got[3] - want[3]) / limits.heading,
    Math.abs(got[4] - want[4]) / limits.speed,
    Math.abs(got[5] - want[5]) / limits.turn,
  );
}

// How far had been driven by each checkpoint, from one to the next.
export function distances(checkpoints) {
  let [x, y, sum] = [0, 0, 0];
  return checkpoints.map(([, nx, ny]) => {
    sum += Math.hypot(nx - x, ny - y);
    [x, y] = [nx, ny];
    return sum;
  });
}

// The scenario the viewer shows.
export const manoeuvres = {
  id: 'manoeuvres',
  title: 'Standard manoeuvres',
  text: 'The engine’s default car through the manoeuvres car makers test with. The gates are where it was every half second when the baseline was recorded, at 240 steps a second. This is a regression test: it shows whether the car still drives as it did, not whether that is right.',
  source: { name: 'the engine itself; the manoeuvres, refgen’s catalogue', url: 'https://github.com/the-guish/bolid-sim/blob/main/refgen/catalogue/scenarios.json' },
  options: {
    name: { label: 'Manoeuvre', value: 'step_steer', choices: Object.entries(MANOEUVRES).map(([name, { title }]) => [name, title]) },
  },
  view: { yaw: -115, pitch: 32, centre: [0, 0, 0.5], width: 22 },
  seconds: 12,
  build(stage, { name }, baseline) {
    return gated((seen) => drive(stage, name, { seen }), baseline.manoeuvres[name], baseline.limits);
  },
};

// A run held to its checkpoints, drawn as gates, for the page.
export function gated(start, want, limits) {
  const driven = distances(want);
  let passed = 0;
  let worst = 0;
  let out = null;
  const run = start((got) => {
    const i = passed++;
    const far = strayed(got, want[i], driven[i], limits);
    worst = Math.max(worst, far);
    if (far > 1) out ??= got[0];
  });
  return {
    ...run,
    trails: [run.car],
    lines: want.map(([, x, y, heading], i) => gate(x, y, heading / DEGREES, 1 + Math.max(limits.position_least, limits.position_share * driven[i]))),
    reading: () => ({
      what: 'Checkpoints',
      against: 'baseline',
      expected: `inside all ${want.length}`,
      got: out === null ? `inside ${passed}, at most ${Math.round(100 * worst)} % of a limit off` : `outside at ${out.toFixed(1)} s`,
      ok: out === null ? (passed < want.length ? null : true) : false,
    }),
  };
}

// Two posts and the line between them, across the way the car goes.
function gate(x, y, heading, half) {
  const post = (side, z) => [x - side * half * Math.sin(heading), y + side * half * Math.cos(heading), z];
  return [post(1, 0.6), post(1, 0), post(-1, 0), post(-1, 0.6)];
}
