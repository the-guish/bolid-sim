// Car problems with a published answer, in the shape scenarios.mjs describes.
//
// Each uses a plain car whose tyres do what the formula takes for granted:
// grip in proportion to the load and no loss of it when they slide, no drag
// and no rolling resistance.

import { add, cross, length, rotate } from './maths.mjs';

const G = 9.81;
const DEGREES = 180 / Math.PI;
const MASS = 1500;
const RADIUS = 0.32; // of a wheel
const LOCK = 0.5; // the front wheels' angle at full steering, rad
const near = (got, expected, share) => Math.abs(got - expected) <= share * Math.abs(expected);

// A car of 1500 kg with its front axle a metres ahead of its centre of mass
// and its rear axle b behind, the centre h above the ground. tyre and wheel
// set more of the engine's own values: a number, one per axle or one per
// wheel (front left, front right, rear left, rear right).
function plainCar(stage, { a = 1.35, b = 1.35, h = 0.55, track = 1.55, speed, tall = 0.5, tyre = {}, wheel = {} }) {
  const base = a + b;
  const loads = [(MASS * G * b) / base / 2, (MASS * G * a) / base / 2]; // on each wheel, per axle
  const all = {
    'wheel.static_load': loads,
    'wheel.steer_gain': [LOCK, 0],
    'tyre.nominal_load': loads,
    'tyre.load_sensitivity': 0,
    'tyre.stiffness_load_sensitivity': 0,
    'tyre.slide_x': 1,
    'tyre.slide_y': 1,
    'tyre.rolling_resistance': 0,
    ...Object.fromEntries(Object.entries(tyre).map(([k, v]) => [`tyre.${k}`, v])),
    ...Object.fromEntries(Object.entries(wheel).map(([k, v]) => [`wheel.${k}`, v])),
  };
  const config = [['mass', 0, MASS], ['drag', 0, 0]];
  for (const [name, value] of Object.entries(all)) {
    for (let i = 0; i < 4; i++) config.push([name, i, Array.isArray(value) ? value[value.length === 4 ? i : i >> 1] : value]);
  }
  const wheels = [[a, 1], [a, -1], [-b, 1], [-b, -1]].map(([x, side]) => ({ at: [x, (side * track) / 2, RADIUS - h], radius: RADIUS }));
  const floor = 0.25; // under the body, above the road
  return stage.car(config, wheels, {
    p: [0, 0, h], speed, half: [base / 2 + 0.75, track / 2 - 0.12, tall], offset: [(a - b) / 2, 0, floor + tall - h], cabin: tall < 0.7,
  });
}

const road = (stage) => stage.plane([0, 0, 1], 0);
const frontLoad = (car) => car.wheels[0].load + car.wheels[1].load;

const stop = {
  id: 'stop',
  title: 'Emergency stop',
  text: 'With every wheel braked as hard as its tyre can hold, a car stops in v²/(2μg), whatever its mass. The dashed line is where its centre should come to rest.',
  source: { name: 'Braking distance, Wikipedia', url: 'https://en.wikipedia.org/wiki/Braking_distance' },
  options: {
    grip: { label: 'Road', value: '0.8', choices: [['0.8', 'dry, μ 0.8'], ['0.4', 'wet, μ 0.4']] },
    speed: { label: 'From', value: '25', choices: [['14', '14 m/s (50 km/h)'], ['25', '25 m/s (90 km/h)']] },
  },
  view: { yaw: -65, pitch: 18, centre: [0, 0, 0.5], width: 14 },
  seconds: 8,
  build(stage, options) {
    const mu = Number(options.grip);
    const speed = Number(options.speed);
    road(stage);
    const car = plainCar(stage, { speed, tyre: { mu_x: mu, mu_y: mu }, wheel: { max_brake_torque: 6000 } });
    stage.drive(car, 0, 1);
    const expected = speed ** 2 / (2 * mu * G);
    return {
      car,
      lines: [[[expected, -2.5, 0], [expected, 2.5, 0]]],
      reading() {
        const stopped = Math.abs(car.v[0]) < 0.05;
        return { what: 'Stops in', expected: `${expected.toFixed(1)} m`, got: `${car.p[0].toFixed(1)} m${stopped ? '' : `, moving at ${Math.abs(car.v[0]).toFixed(2)} m/s`}`, ok: stopped ? near(car.p[0], expected, 0.03) : stage.time < 7.9 ? null : false };
      },
    };
  },
};

const transfer = {
  id: 'transfer',
  title: 'Weight on the front wheels',
  text: 'Braking moves load from the rear wheels to the front: the mass times the deceleration times the height of its centre, over the wheelbase. The bars show the load on each wheel.',
  source: { name: 'Weight transfer, Wikipedia', url: 'https://en.wikipedia.org/wiki/Weight_transfer' },
  options: { brake: { label: 'Brakes', value: '0.6', choices: [['0', 'off'], ['0.3', 'light'], ['0.6', 'firm']] } },
  view: { yaw: -65, pitch: 14, centre: [0, 0, 0.9], width: 9 },
  seconds: 3,
  build(stage, { brake }) {
    const [a, b, h] = [1.35, 1.35, 0.55];
    road(stage);
    const car = plainCar(stage, { a, b, h, speed: 30, wheel: { max_brake_torque: 1300 } });
    stage.drive(car, 0, Number(brake));
    let before = car.v[0];
    let slowing = 0;
    return {
      car,
      loads: true,
      after() {
        slowing = (before - car.v[0]) / stage.dt;
        before = car.v[0];
      },
      reading() {
        const expected = (MASS * (G * b + slowing * h)) / (a + b);
        return { what: `Front load, slowing at ${(slowing / G).toFixed(2)} g`, expected: `${expected.toFixed(0)} N`, got: `${frontLoad(car).toFixed(0)} N`, ok: stage.time < 1.5 ? null : near(frontLoad(car), expected, 0.01) };
      },
    };
  },
};

const circle = {
  id: 'circle',
  title: 'Slow turn',
  text: 'At walking pace a car goes where its wheels point: its front wheels follow a circle whose radius is the wheelbase over the sine of their angle. Each front wheel is turned to suit its own side of the car (Ackermann steering), and the dashed circle is that of the point half way between them.',
  source: { name: 'Turning radius, Wikipedia', url: 'https://en.wikipedia.org/wiki/Turning_radius' },
  options: { angle: { label: 'Front wheels at', value: '20', choices: [['10', '10°'], ['20', '20°'], ['28', '28°']] } },
  view: { yaw: -90, pitch: 62, centre: [0, 0, 0], width: 30 },
  seconds: 30,
  build(stage, options) {
    const angle = Number(options.angle) / DEGREES;
    const [a, b] = [1.35, 1.35];
    road(stage);
    const radius = (a + b) / Math.sin(angle);
    const centre = [-b, (a + b) / Math.tan(angle)];
    const track = 1.55;
    const gain = [1, -1].map((side) => Math.atan((a + b) / (centre[1] - (side * track) / 2)));
    const car = plainCar(stage, { a, b, track, speed: 2, wheel: { steer_gain: [...gain, 0, 0] } });
    stage.drive(car, 1, 0);
    const front = { p: [a, 0, 0] };
    return {
      car,
      still: [centre[0], centre[1], 0],
      width: 3.6 * radius,
      trails: [front],
      lines: [Array.from({ length: 97 }, (_, i) => [centre[0] + radius * Math.cos((i / 48) * Math.PI), centre[1] + radius * Math.sin((i / 48) * Math.PI), 0])],
      after() {
        front.p = add(car.p, rotate(car.q, [a, 0, 0]));
        front.p[2] = 0;
      },
      reading() {
        const got = length(add(car.v, cross(car.w, rotate(car.q, [a, 0, 0])))) / Math.abs(car.w[2]);
        return { what: 'Radius', expected: `${radius.toFixed(2)} m`, got: stage.time < 0.5 ? '…' : `${got.toFixed(2)} m`, ok: stage.time < 2 ? null : near(got, radius, 0.02) };
      },
    };
  },
};

const critical = {
  id: 'critical',
  title: 'Too fast to go straight',
  text: 'With the same tyres all round and its weight towards the back, a car is unstable above V² = 2k(a + b)²/(M(a − b)): here 92 km/h. Nudge the steering and let go: below that speed the turn dies away, above it the turn grows by itself.',
  source: { name: 'Directional stability, Wikipedia', url: 'https://en.wikipedia.org/wiki/Directional_stability' },
  options: { share: { label: 'Speed', value: '1.15', choices: [['0.85', '85 % of it'], ['0.95', '95 %'], ['1.05', '105 %'], ['1.15', '115 %']] } },
  view: { yaw: -70, pitch: 35, centre: [0, 0, 0], width: 22 },
  seconds: 10,
  build(stage, options) {
    const share = Number(options.share);
    const [a, b, k] = [1.5, 1.2, 20000]; // k: a tyre's side force per radian
    road(stage);
    const limit = Math.sqrt((2 * k * (a + b) ** 2) / (MASS * (a - b)));
    const per = (arm) => k / ((MASS * G * arm) / (a + b) / 2);
    const car = plainCar(stage, { a, b, speed: share * limit, tyre: { stiffness_y: [per(b), per(a)], slip_peak_y: 2, mu_y: 4 } });
    let early = null; // how fast it turned once the nudge was over
    return {
      car,
      trails: [car],
      after() {
        stage.drive(car, stage.time < 0.3 ? 0.02 / LOCK : 0, 0);
        if (stage.time >= 2) early ??= car.w[2];
      },
      reading() {
        const grows = early !== null && car.w[2] > early;
        const turning = `${(car.w[2] * DEGREES).toFixed(2)}°/s`;
        return {
          what: 'The turn',
          expected: share < 1 ? 'dies away' : 'grows',
          got: stage.time < 3 ? turning : `${grows ? 'grows' : 'dies away'}, ${turning}`,
          ok: stage.time < 6 ? null : grows === share > 1,
        };
      },
    };
  },
};

const tip = {
  id: 'tip',
  title: 'Tipping over',
  text: 'In a turn tightened slowly, a tall car lifts its inner wheels at a sideways acceleration of half its track over the height of its centre of mass, in g: its static stability factor. That is for a rigid car; on springs it leans and goes a little sooner.',
  source: { name: 'Rating system for rollover resistance, National Academies, ch. 2', url: 'https://nap.nationalacademies.org/read/10308/chapter/4' },
  options: { height: { label: 'Centre of mass', value: '1.1', choices: [['0.9', '0.9 m up'], ['1.1', '1.1 m up']] } },
  view: { yaw: 155, pitch: 12, centre: [0, 0, 0.9], width: 9 },
  seconds: 9,
  build(stage, options) {
    const h = Number(options.height);
    const track = 1.55;
    road(stage);
    const car = plainCar(stage, { h, track, speed: 15, tall: 0.85, tyre: { mu_y: 2, mu_x: 2, stiffness_y: 25 }, wheel: { spring_rate: 150000, damping_bump: 8000, damping_rebound: 8000 } });
    const expected = track / 2 / h;
    let at = null;
    return {
      car,
      loads: true,
      behind: true,
      after() {
        stage.drive(car, (0.02 * stage.time) / LOCK, 0); // 0.02 rad more every second
        if (at === null && stage.time > 0.5 && car.wheels[0].load + car.wheels[2].load <= 0) at = (Math.hypot(car.v[0], car.v[1]) * car.w[2]) / G;
      },
      reading: () => ({
        what: 'Inner wheels lift at',
        expected: `${expected.toFixed(2)} g`,
        got: at === null ? 'still down' : `${at.toFixed(2)} g`,
        ok: at === null ? (stage.time < 8.9 ? null : false) : near(at, expected, 0.05),
      }),
    };
  },
};

const brakes = {
  id: 'brakes',
  title: 'Steady braking',
  text: 'Short of locking its wheels, a car slows by its brakes’ pull at the road over its mass, with each wheel’s own turning counted as I/r² more. Smaller steps bring the engines closer to it.',
  source: { name: 'Rolling motion, OpenStax University Physics 11.1', url: 'https://openstax.org/books/university-physics-volume-1/pages/11-1-rolling-motion' },
  options: {},
  view: { yaw: -65, pitch: 14, centre: [0, 0, 0.7], width: 11 },
  seconds: 3,
  build(stage) {
    const [torque, inertia] = [780, 1.2]; // on and of each wheel, N m and kg m²
    road(stage);
    const car = plainCar(stage, { speed: 30, wheel: { max_brake_torque: torque, inertia } });
    stage.drive(car, 0, 1);
    const expected = (4 * torque) / RADIUS / (MASS + (4 * inertia) / RADIUS ** 2);
    let from = null; // once the car has settled on its springs
    return {
      car,
      after() {
        if (stage.time >= 1) from ??= { time: stage.time, speed: car.v[0] };
      },
      reading() {
        const got = from && stage.time > from.time ? (from.speed - car.v[0]) / (stage.time - from.time) : null;
        return { what: 'Slows by', expected: `${expected.toFixed(2)} m/s²`, got: got === null ? '…' : `${got.toFixed(2)} m/s²`, ok: stage.time < 2 ? null : near(got, expected, 0.01) };
      },
    };
  },
};

export const CARS = [stop, brakes, transfer, circle, critical, tip];
