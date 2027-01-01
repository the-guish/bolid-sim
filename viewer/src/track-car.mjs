// The regression test for a car fitted to a real one: the track car of
// ../cars/track-car.json (made by ../../bench/track), through a few things a
// racing driver does, held to checkpoints as manoeuvres.mjs holds the
// engine's default car.
//
// Every input here is a function of time, written for this test. None of the
// recorded driving the car was fitted to is in this repository.

import { gated, ramp, watch } from './manoeuvres.mjs';

const SHIFT = 0.25; // seconds the clutch is open, from the time of a shift
const RPM = 60 / (2 * Math.PI);

// Steering and pedals as in MANOEUVRES, and the gear: the one it starts in,
// then [time, gear] for each shift. The throttle is lifted while the clutch
// is open.
export const TRACK_MANOEUVRES = {
  through_the_gears: { title: 'full throttle through the gears', speed: 22, seconds: 16, gear: 2, shifts: [[1.5, 3], [5, 4], [9.5, 5]], throttle: () => 1 },
  braking_into_a_turn: {
    title: 'braking into a turn', speed: 55, seconds: 8, gear: 5, shifts: [[1.3, 4], [2.5, 3]],
    braking: (t) => 0.45 * ramp(t, 0.3, 0.2) * (1 - ramp(t, 3, 1.5)),
    steering: (t) => 0.16 * ramp(t, 3, 1.2),
    throttle: (t) => 0.5 * ramp(t, 5, 1.5),
  },
  at_the_limit: { title: 'a corner, tighter and tighter', speed: 25, seconds: 8, gear: 3, steering: (t) => 0.035 * t, throttle: () => 0.35 },
  left_right: {
    title: 'quick left and right', speed: 30, seconds: 5, gear: 3, throttle: () => 0.3,
    steering: (t) => 0.1 * (ramp(t, 0.3, 0.3) - 2 * ramp(t, 1.3, 0.5) + ramp(t, 2.8, 0.4)),
  },
};

// A car's config as [name, index, value] entries, from the file's
// { name: value, or a value for each index }.
export const entries = (config) => Object.entries(config).flatMap(([name, value]) => [].concat(value).map((n, i) => [name, i, n]));

const none = () => 0;

// Drives one of them on a stage, with the fitted car or some of it changed.
export function driveTrackCar(stage, name, config, { changes = [], seen } = {}) {
  const { speed, seconds, gear: first, shifts = [], steering = none, throttle = none, braking = none } = TRACK_MANOEUVRES[name];
  const wheels = config['wheel.x'].map((x, i) => ({ at: [x, config['wheel.y'][i], config['wheel.z'][i]], radius: config['wheel.radius'][i] }));
  const height = wheels[0].radius - wheels[0].at[2]; // of the centre of mass
  const middle = (wheels[0].at[0] + wheels[2].at[0]) / 2;
  stage.plane([0, 0, 1], 0);
  const car = stage.car([...entries(config), ...changes], wheels, {
    p: [0, 0, height], speed, half: [1.95, 0.6, 0.36], offset: [middle, 0, 0.14 + 0.36 - height], cabin: true,
    gear: first, rpm: ((config['trans.ratio'][first - 1] * speed) / wheels[2].radius) * RPM,
  });
  const input = () => {
    const t = stage.time + 1e-9;
    const shift = shifts.findLast(([at]) => t >= at);
    const open = shift !== undefined && t < shift[0] + SHIFT;
    stage.world.setGear(car.index, shift ? shift[1] : first, false);
    stage.world.setDeclutched(car.index, open);
    stage.drive(car, steering(t), braking(t), open ? 0 : throttle(t));
  };
  return watch(stage, car, { seconds, input, seen });
}

// The scenario the viewer shows.
export const trackCar = {
  id: 'track-car',
  title: 'Track car',
  text: 'A mid-engined racing car of the 1960s, fitted to recordings of the real one on a track, through what a racing driver does with it. The gates are where it was every half second when the baseline was recorded, at 240 steps a second. This is a regression test: it shows whether the car still drives as it did, not whether that is right.',
  source: { name: 'the engine itself; the car, “2014 Targa Sixty-Six”, Stanford Digital Repository (ODC-By 1.0)', url: 'https://purl.stanford.edu/hd122pw0365' },
  options: {
    name: { label: 'Driving', value: 'braking_into_a_turn', choices: Object.entries(TRACK_MANOEUVRES).map(([name, { title }]) => [name, title]) },
  },
  view: { yaw: -115, pitch: 32, centre: [0, 0, 0.5], width: 22 },
  seconds: 16,
  build: (stage, { name }, { track }) => gated((seen) => driveTrackCar(stage, name, track.config, { seen }), track.manoeuvres[name], track.limits),
};
