// Mechanics problems with a published answer, set up for the engines.
//
// A scenario is:
//   id, title, text    what it is, and what the textbook says
//   source             where the answer comes from: { name, url }
//   options            what can be changed: { key: { label, choices: [[value, label]], value } }
//   view               how to look at it: yaw and pitch of the eye (degrees), the centre, the width shown (m)
//   seconds            how long it runs
//   build(stage, options, baseline)  puts it on a stage, and returns
//     seconds          how long it runs, if that depends on the options
//     after()          called after every step, to measure (optional)
//     reading()        { what, expected, got, ok }: ok is true, false, or null while it is too early to say;
//                      against: where `expected` is from, if it is not published
//     trails           things whose path is drawn (optional)
//     lines            paths to compare with: arrays of points (optional)
//     car              the car to follow, over a grid of 2 m (optional), and with it:
//       still, width   a place to look at instead, and how wide
//       behind         true to turn with the car
//       loads          true to draw each wheel's load

import { CARS } from './cars.mjs';
import { manoeuvres } from './manoeuvres.mjs';
import { add, between, cross, length, LEVEL, scale, turned } from './maths.mjs';
import { trackCar } from './track-car.mjs';

const G = 9.81;
const DEGREES = 180 / Math.PI;
const near = (got, expected, share) => Math.abs(got - expected) <= share * Math.abs(expected);
const choices = (...list) => list.map(([value, label]) => [String(value), label]);

// Whether a pile stands or falls: it fell once `thing` is more than `far`
// from where it was put, and stands if that has not happened by `wait`. How
// far it has crept is shown too: a pile that stands should not move at all.
function standing(stage, thing, stands, far, wait) {
  const start = [...thing.p];
  let fell = false;
  return {
    after() {
      fell ||= length(add(thing.p, start, -1)) > far;
    },
    reading: () => ({
      what: 'The pile',
      expected: stands ? 'stands' : 'falls',
      got: fell ? 'fell' : `standing, moved ${(1000 * length(add(thing.p, start, -1))).toFixed(1)} mm`,
      ok: fell ? !stands : stage.time < wait ? null : stands,
    }),
  };
}

const logs = {
  id: 'logs',
  title: 'Three stacked logs',
  text: 'Two logs on the floor, a third on top, and nothing but friction to hold them. The logs must grip each other with at least 2 − √3 ≈ 0.268, and the floor with a third of that, 0.089. A little less at either place and the pile opens.',
  source: { name: 'Mechanical stability of three stacked cylinders, arXiv 2511.06807', url: 'https://arxiv.org/abs/2511.06807' },
  options: {
    friction: {
      label: 'Friction',
      value: '0.28 0.5',
      choices: choices(
        ['0.28 0.5', 'logs 0.28: just enough'],
        ['0.25 0.5', 'logs 0.25: too little'],
        ['0.5 0.095', 'floor 0.095: just enough'],
        ['0.5 0.085', 'floor 0.085: too little'],
      ),
    },
  },
  view: { yaw: -65, pitch: 12, centre: [0, 0, 0.13], width: 1.5 },
  seconds: 4,
  build(stage, { friction }) {
    const [between, floor] = friction.split(' ').map(Number);
    const r = 0.1;
    // Where two things meet, the root of their two frictions multiplied counts.
    stage.plane([0, 0, 1], 0, { friction: (floor * floor) / between });
    stage.picture({ box: [0.6, 0.4, 0.01] }, [0, 0, -0.01]);
    const lying = turned([1, 0, 0], Math.PI / 2);
    const log = (x, z, colour) => stage.body({ cylinder: [r, 0.3] }, { p: [x, 0, z], q: lying, friction: between, colour });
    log(-r, r, 'a');
    log(r, r, 'a');
    const top = log(0, r + r * Math.sqrt(3), 'b');
    const limit = 2 - Math.sqrt(3);
    return standing(stage, top, between >= limit && floor >= limit / 3, 0.02, 3);
  },
};

const pi = {
  id: 'pi',
  title: 'Counting π',
  text: 'A heavy ball pushes a light one against a wall, with no friction and nothing lost in a bounce. Count every collision until they part: for a mass ratio of 100 to the power n, the count is the first digits of π.',
  source: { name: "Galperin's billiards, MathWorld", url: 'https://mathworld.wolfram.com/GalperinsBilliards.html' },
  options: {
    ratio: { label: 'Mass ratio', value: '100', choices: choices([1, '1 : 1'], [100, '100 : 1'], [10000, '10 000 : 1']) },
  },
  view: { yaw: -90, pitch: 10, centre: [33, 0, 5], width: 78 },
  seconds: 4,
  build(stage, { ratio }) {
    stage.world.setGravity(0, 0, 0);
    stage.plane([1, 0, 0], 0, { friction: 0, restitution: 1 });
    stage.picture({ box: [1, 6, 6] }, [-1, 0, 5]);
    // Big and fast: under 1 m/s the engines do not bounce.
    const ball = (mass, x, v, colour) => stage.body({ ball: 5 }, { mass, p: [x, 0, 5], v: [v, 0, 0], friction: 0, restitution: 1, colour });
    const light = ball(1, 15, 0, 'b');
    const heavy = ball(Number(ratio), 45, -50, 'a');
    const expected = { 1: 3, 100: 31, 10000: 314 }[ratio];
    let count = 0;
    let before = 0;
    return {
      after() {
        if (Math.abs(light.v[0] - before) > 1e-6) count++;
        before = light.v[0];
      },
      reading() {
        // Done once both go away from the wall, the heavy one ahead.
        const over = count > 0 && light.v[0] >= -1e-6 && heavy.v[0] >= light.v[0];
        return { what: 'Collisions', expected, got: count, ok: over || stage.time >= 3.9 ? count === expected : null };
      },
    };
  },
};

const tower = {
  id: 'tower',
  title: 'Leaning tower of blocks',
  text: 'Blocks piled over the edge of a table can reach out by half a block for the top one, a quarter for the next, then a sixth, an eighth… With a little less than that the tower stands for good, and with a little more it falls. The engines let the blocks slide: a tower counts as fallen here once its top block is 10 cm from where it was put, and comes down minutes later, if at all.',
  source: { name: 'Block-stacking problem, Wikipedia', url: 'https://en.wikipedia.org/wiki/Block-stacking_problem' },
  options: {
    blocks: { label: 'Blocks', value: '3', choices: choices([3, '3'], [5, '5']) },
    share: { label: 'Overhang', value: '0.9', choices: choices([0, 'none: straight up'], [0.8, '80 % of the limit'], [0.9, '90 %'], [0.97, '97 %'], [1.03, '103 %']) },
  },
  view: { yaw: -70, pitch: 10, centre: [0, 0, 0.1], width: 3.2 },
  seconds: 320, // long enough to see the leaning ones that only slide come down
  build(stage, options) {
    const n = Number(options.blocks);
    const share = Number(options.share);
    stage.block([1, 0.4, 0.3], [-1, 0, -0.3]);
    let x = 0;
    let top;
    for (let i = n; i >= 1; i--) {
      x += share / (2 * i); // the i-th from the top, past the one under it
      top = stage.body({ box: [0.5, 0.25, 0.1] }, { p: [x - 0.5, 0, 0.1 + 0.2 * (n - i)], colour: i % 2 ? 'a' : 'b' });
    }
    return standing(stage, top, share < 1, 0.1, 39);
  },
};

const turntable = {
  id: 'turntable',
  title: 'Ball on a turntable',
  text: 'A ball rolling on a spinning table does not fly off. It goes round in a circle of its own, at 2/7 of the table’s rate, wherever it was put down. The dashed circle is the exact path.',
  source: { name: 'Fowler, Graduate Classical Mechanics, 30.5', url: 'https://phys.libretexts.org/Bookshelves/Classical_Mechanics/Graduate_Classical_Mechanics_(Fowler)/30%3A_A_Rolling_Sphere_on_a_Rotating_Plane/30.05%3A_Ball_Rolling_on_Rotating_Plane' },
  options: {},
  view: { yaw: -90, pitch: 60, centre: [0, 0, 0], width: 4.7 },
  seconds: 20,
  build(stage) {
    const rate = 3.5;
    const r = 0.1;
    const p = [0.6, 0, r];
    const v = [0, 0.8, 0];
    stage.hold({ cylinder: [1.5, 0.05] }, { p: [0, 0, -0.05], w: [0, 0, rate], friction: 1, marked: true });
    // Rolling from the start: where it touches, it moves with the table.
    const d = add(cross([0, 0, rate], p), v, -1);
    const ball = stage.body({ ball: r }, { p, v, w: [d[1] / r, -d[0] / r, 0], friction: 1, colour: 'b' });
    const radius = length(v) / ((2 / 7) * rate);
    const centre = [p[0] - radius, 0];
    const circle = Array.from({ length: 97 }, (_, i) => {
      const a = (i / 96) * 2 * Math.PI;
      return [centre[0] + radius * Math.cos(a), centre[1] + radius * Math.sin(a), r];
    });
    let angle = 0;
    let last = [...v];
    return {
      trails: [ball],
      lines: [circle],
      after() {
        angle += Math.atan2(last[0] * ball.v[1] - last[1] * ball.v[0], last[0] * ball.v[0] + last[1] * ball.v[1]);
        last = [...ball.v];
      },
      reading() {
        const got = stage.time ? angle / stage.time / rate : 0;
        return { what: 'Ball’s rate / table’s rate', expected: (2 / 7).toFixed(4), got: got.toFixed(4), ok: stage.time < 1 ? null : near(got, 2 / 7, 0.01) };
      },
    };
  },
};

const dome = {
  id: 'dome',
  title: 'Ball coming off a ball',
  text: 'A ball starts near the top of a larger fixed one and comes off on its own before it gets half way down: at cos θ = 10/17 (54°) if it rolls, 2/3 (48°) if it slides. Starting a little off the top brings that down slightly, which is counted here.',
  source: { name: 'Putnam competition 1958, problem A2', url: 'https://mks.mff.cuni.cz/kalva/putnam/psoln/psol582.html' },
  options: { way: { label: 'The ball', value: 'rolls', choices: choices(['rolls', 'rolls'], ['slides', 'slides']) } },
  view: { yaw: -90, pitch: 8, centre: [0.6, 0, 0.3], width: 4.4 },
  seconds: 2.5,
  build(stage, { way }) {
    const rolls = way === 'rolls';
    const friction = rolls ? 100 : 0; // enough never to slip
    const [big, r, start] = [1, 0.1, 0.1];
    stage.hold({ ball: big }, { p: [0, 0, 0], friction });
    const ball = stage.body({ ball: r }, { p: [(big + r) * Math.sin(start), 0, (big + r) * Math.cos(start)], friction, colour: 'b' });
    const expected = Math.acos(Math.cos(start) * (rolls ? 10 / 17 : 2 / 3));
    const out = (angle, far) => [far * Math.sin(angle), 0, far * Math.cos(angle)];
    let from = ball.p.slice();
    let speed = 0;
    let left = null;
    let free = 0;
    return {
      trails: [ball],
      lines: [[out(expected, 0), out(expected, 1.7)]],
      after() {
        // Off once its speed changes by gravity alone, for 20 ms.
        const falling = Math.abs(ball.v[2] - speed + G * stage.dt) < 1e-9;
        if (!falling) free = 0;
        else if (free++ === 0) left = Math.atan2(from[0], from[2]);
        from = ball.p.slice();
        speed = ball.v[2];
      },
      reading() {
        const off = free * stage.dt >= 0.02;
        return {
          what: 'Leaves at',
          expected: `${(expected * DEGREES).toFixed(1)}°`,
          got: off ? `${(left * DEGREES).toFixed(1)}°` : 'still on',
          ok: off ? near(left, expected, 0.02) : stage.time < 2 ? null : false,
        };
      },
    };
  },
};

const cue = {
  id: 'cue',
  title: 'Billiard ball with spin',
  text: 'A ball struck with spin across its path slides along a parabola, then rolls straight on. Where it ends up going is 5/7 of its first velocity plus 2/7 of what its spin alone would give, whatever the friction. The dashed line is the exact path.',
  source: { name: 'Alciatore, technical proof TP A.4', url: 'https://billiards.colostate.edu/technical_proofs/new/TP_A-4.pdf' },
  options: { friction: { label: 'Cloth friction', value: '0.2', choices: choices([0.1, '0.1'], [0.2, '0.2'], [0.4, '0.4']) } },
  view: { yaw: -90, pitch: 65, centre: [1.3, 0.3, 0], width: 3.4 },
  seconds: 1.5,
  build(stage, options) {
    const friction = Number(options.friction);
    const r = 0.0286;
    const v = [2, 0, 0];
    const w = [-3 / r, -1.5 / r, 0];
    stage.plane([0, 0, 1], 0, { friction });
    stage.picture({ box: [1.5, 0.9, 0.02] }, [1.3, 0.3, -0.02], { colour: 'cloth' });
    const ball = stage.body({ ball: r }, { mass: 0.17, p: [0, 0, r], v, w, friction, colour: 'b' });
    const spin = cross(w, [0, 0, r]);
    const end = add(scale(v, 5 / 7), spin, 2 / 7);
    const slip = add(v, spin, -1); // where it touches
    const slides = (2 * length(slip)) / (7 * friction * G);
    const pull = scale(slip, (-friction * G) / length(slip));
    const path = Array.from({ length: 76 }, (_, i) => {
      const t = i / 50;
      const s = Math.min(t, slides);
      return add(add([0, 0, r], v, s), add(scale(pull, 0.5 * s * s), end, t - s));
    });
    const say = (a) => `${Math.hypot(a[0], a[1]).toFixed(3)} m/s at ${(Math.atan2(a[1], a[0]) * DEGREES).toFixed(1)}°`;
    return {
      trails: [ball],
      lines: [path],
      reading: () => ({
        what: 'Rolls off at',
        expected: say(end),
        got: say(ball.v),
        ok: stage.time < slides + 0.05 ? null : length(add(ball.v, end, -1)) < 0.01 * length(end),
      }),
    };
  },
};

const cannon = {
  id: 'cannon',
  title: 'Small ball on a big ball',
  text: 'Drop a small ball just above one ten times its mass. The big one bounces first and meets the small one coming down, which leaves at 3 − 4/11 ≈ 2.64 times the speed it fell with. That takes two bounces one after the other: nearly touching, the engine has to solve both in one step.',
  source: { name: 'Galilean cannon, Wikipedia', url: 'https://en.wikipedia.org/wiki/Galilean_cannon' },
  options: { gap: { label: 'Gap between them', value: '0.05', choices: choices([0.05, '5 cm'], [0.001, '1 mm']) } },
  view: { yaw: -90, pitch: 6, centre: [0, 0, 1.95], width: 6.8 },
  seconds: 1.1,
  build(stage, { gap }) {
    const [R, r, drop] = [0.2, 0.07, 0.5];
    stage.plane([0, 0, 1], 0, { friction: 0, restitution: 1 });
    stage.picture({ box: [1, 0.4, 0.01] }, [0, 0, -0.01]);
    const ball = (mass, radius, z, colour) => stage.body({ ball: radius }, { mass, p: [0, 0, z], friction: 0, restitution: 1, colour });
    ball(1, R, R + drop, 'a');
    const small = ball(0.1, r, 2 * R + drop + Number(gap) + r, 'b');
    const fall = Math.sqrt(2 * G * drop);
    let best = 0;
    return {
      trails: [small],
      after() {
        best = Math.max(best, small.v[2] / fall);
      },
      reading: () => ({
        what: 'Leaves at, × landing speed',
        expected: (3 - 4 / 11).toFixed(2),
        got: best.toFixed(2),
        ok: stage.time < 0.5 ? null : near(best, 3 - 4 / 11, 0.03),
      }),
    };
  },
};

const flip = {
  id: 'flip',
  title: 'The flipping box',
  text: 'In free fall, a box spun about its middle axis turns over, again and again: the tennis racket effect. Blue is the engine’s box. Grey is the same box by Euler’s equations, solved on their own with much finer steps.',
  source: { name: 'Tennis racket theorem, Wikipedia', url: 'https://en.wikipedia.org/wiki/Tennis_racket_theorem' },
  options: {},
  view: { yaw: -60, pitch: 20, centre: [0, 0, 0], width: 3.4 },
  seconds: 20,
  build(stage) {
    stage.world.setGravity(0, 0, 0);
    const half = [0.5, 0.25, 0.1];
    const w = [0.05, 5, 0.05];
    const box = stage.body({ box: half }, { p: [-0.75, 0, 0], w, colour: 'a' });
    const exact = stage.picture({ box: half }, [0.75, 0, 0], { colour: 'exact', layer: 1 });
    const free = freeBox(half, w);
    return {
      after() {
        exact.q = free(stage.time);
      },
      reading() {
        const off = between(box.q, exact.q) * DEGREES;
        return { what: 'Angle from the exact box', expected: '0°', got: `${off.toFixed(1)}°`, ok: stage.time < 1 ? null : off < 5 };
      },
    };
  },
};

// A box turning freely: its attitude at a time (asked for in order), by
// Euler's equations for the spin in the body's frame and the quaternion's
// own, with fourth-order Runge-Kutta steps of 0.1 ms.
function freeBox(half, spin) {
  const [x, y, z] = half.map((h) => h * h);
  const [a, b, c] = [y + z, x + z, x + y]; // the moments of inertia, but for a factor
  const rate = ([p, q, r, i, j, k, l]) => [
    ((b - c) / a) * q * r, ((c - a) / b) * r * p, ((a - b) / c) * p * q,
    0.5 * (l * p + j * r - k * q), 0.5 * (l * q + k * p - i * r), 0.5 * (l * r + i * q - j * p), -0.5 * (i * p + j * q + k * r),
  ];
  const along = (s, d, h) => s.map((n, i) => n + h * d[i]);
  let state = [...spin, ...LEVEL];
  let done = 0;
  const STEP = 1e-4;
  return (time) => {
    for (; done < Math.round(time / STEP); done++) {
      const k1 = rate(state);
      const k2 = rate(along(state, k1, STEP / 2));
      const k3 = rate(along(state, k2, STEP / 2));
      const k4 = rate(along(state, k3, STEP));
      state = state.map((n, i) => n + (STEP / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
    }
    const q = state.slice(3);
    const size = Math.hypot(...q);
    return q.map((n) => n / size);
  };
}

export const GROUPS = { Bodies: [logs, pi, tower, turntable, dome, cue, cannon, flip], Cars: CARS, 'Regression test': [manoeuvres, trackCar] };
export const SCENARIOS = Object.values(GROUPS).flat();

// What a scenario's options are until someone changes them.
export const defaults = (scenario) => Object.fromEntries(Object.entries(scenario.options).map(([key, o]) => [key, o.value]));
