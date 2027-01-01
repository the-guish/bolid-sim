// One world of an engine and what stands in it: what each thing looks like
// and, after every step, where it is. No drawing here, so the scenarios run
// in Node as they do in the browser.

import {
  BODY, BODY_STATE, CAR_RESET, CAR_SAMPLE, POSE, WHEEL, WHEEL_SAMPLE, carResetLength, carSampleLength,
} from '../../js/bolid.mjs';
import { add, after, LEVEL, rotate, turned } from './maths.mjs';

const GRIP = 1; // the tyres' own grip on everything
const ACROSS = turned([1, 0, 0], Math.PI / 2); // a wheel, from a cylinder standing on its end

export class Stage {
  constructor(engine, dt) {
    this.engine = engine;
    this.world = engine.world();
    this.state = engine.buffer(BODY_STATE);
    this.pose = engine.buffer(POSE);
    this.dt = dt;
    this.steps = 0;
    this.things = []; // everything drawn: { shape, p, q, colour, layer, body? }
    this.bodies = []; // the things that move, by the engine's index
    this.held = []; // bodies the stage carries along itself
    this.cars = [];
  }

  get time() {
    return this.steps * this.dt;
  }

  free() {
    for (const { readout } of this.cars) readout.free();
    this.state.free();
    this.pose.free();
    this.world.free();
  }

  // A half-space: everything where n . p <= offset.
  plane(n, offset, { friction = 0.6, restitution = 0 } = {}) {
    const index = this.world.addPlane(...n, offset, friction, GRIP);
    this.world.setStaticRestitution(index, restitution);
  }

  // A box that never moves.
  block(half, p, { friction = 0.6, restitution = 0, ...look } = {}) {
    this.pose.values.set([...p, ...LEVEL]);
    const index = this.world.addStaticBox(this.pose, ...half, friction, GRIP);
    this.world.setStaticRestitution(index, restitution);
    this.picture({ box: half }, p, look);
  }

  // Something only drawn: the engine knows nothing of it.
  picture(shape, p, look = {}) {
    const thing = { shape, p: [...p], q: [...LEVEL], colour: 'still', layer: 0, ...look };
    this.things.push(thing);
    return thing;
  }

  // A body that moves. shape: { ball: radius }, { box: half extents } or
  // { cylinder: [radius, half height] }, along its z axis.
  body(shape, { mass = 1, p, q = LEVEL, v = [0, 0, 0], w = [0, 0, 0], friction = 0.6, restitution = 0, ...look }) {
    const { world } = this;
    const body = shape.ball ? world.addBall(mass, shape.ball)
      : shape.box ? world.addBox(mass, ...shape.box)
        : world.addCylinder(mass, ...shape.cylinder);
    world.setBodyFriction(body, friction);
    world.setBodyRestitution(body, restitution);
    const thing = { shape, mass, body, p: [...p], q: [...q], v: [...v], w: [...w], colour: 'a', layer: 1, ...look };
    this.put(thing);
    this.things.push(thing);
    this.bodies.push(thing);
    return thing;
  }

  // A car going forward at `speed` from p, its centre of mass: in `gear` with
  // the engine at `rpm`, or with its clutch held open if it is given no gear,
  // so that only the brakes and the tyres act on it. `config` is [name,
  // index, value] entries; `wheels` says where its wheels are and how large,
  // for the engine and for the picture. Its wheels' loads are in car.wheels
  // after a step.
  car(config, wheels, { p, speed, half, offset, cabin, gear, rpm = 800 }) {
    const { world } = this;
    const entries = [
      ...config,
      ...half.map((n, i) => ['chassis_half', i, n]), ...offset.map((n, i) => ['chassis_offset', i, n]),
      ...wheels.flatMap(({ at, radius }, i) => [['wheel.x', i, at[0]], ['wheel.y', i, at[1]], ['wheel.z', i, at[2]], ['wheel.radius', i, radius]]),
    ];
    this.pose.values.set([...p, ...LEVEL]);
    const index = world.addCar(entries, this.pose);
    const reset = this.engine.buffer(carResetLength(wheels.length));
    reset.values.set([...p, ...LEVEL, speed, 0, 0, 0, 0, 0]);
    reset.values[CAR_RESET.gear] = gear ?? 1;
    reset.values[CAR_RESET.rpm] = rpm;
    wheels.forEach(({ radius }, i) => {
      reset.values[CAR_RESET.wheels + i] = speed / radius;
    });
    world.resetCar(index, reset);
    reset.free();
    world.setDeclutched(index, gear === undefined);
    const part = (shape, at, colour) => Object.assign(this.picture(shape, add(p, at), { colour, layer: 1 }), { at });
    const car = {
      index, p: [...p], q: [...LEVEL], v: [speed, 0, 0], w: [0, 0, 0],
      readout: this.engine.buffer(carSampleLength(wheels.length)),
      // The body's box as the engine has it, or a lower one with a cabin on it.
      body: cabin ? part({ box: [half[0], half[1], 0.6 * half[2]] }, add(offset, [0, 0, -0.4 * half[2]]), 'a') : part({ box: half }, offset, 'a'),
      wheels: wheels.map(({ at, radius }) => Object.assign(part({ cylinder: [radius, 0.1] }, at, 'tyre'), { angle: 0, load: 0 })),
    };
    if (cabin) {
      car.cabin = part({ box: [0.5 * half[0], 0.85 * half[1], 0.4 * half[2]] }, add(offset, [-0.15 * half[0], 0, 0.6 * half[2]]), 'glass');
      car.cabin.beside = { body: car.body, side: 0 };
    }
    for (const wheel of car.wheels) {
      wheel.q = ACROSS;
      wheel.beside = { body: car.body, side: Math.sign(wheel.at[1]) };
    }
    this.cars.push(car);
    return car;
  }

  drive(car, steering, braking, throttle = 0) {
    this.world.setInputs(car.index, steering, throttle, braking);
  }

  put({ body, p, q, v, w }) {
    this.state.values.set([...p, ...q, ...v, ...w]);
    this.world.setBodyState(body, this.state);
  }

  // A body the stage holds in place (turning, if it is given a spin): very
  // heavy, put back before every step, with its weight carried.
  hold(shape, look) {
    const thing = this.body(shape, { mass: 1e9, colour: 'still', layer: 0, ...look });
    const start = { ...thing, p: [...thing.p], q: [...thing.q], v: [0, 0, 0], w: [...thing.w] };
    this.held.push({ thing, start });
    return thing;
  }

  step() {
    const { world, state } = this;
    for (const { thing, start } of this.held) {
      const half = 0.5 * start.w[2] * this.time; // held things turn about z only
      this.put({ ...start, q: [0, 0, Math.sin(half), Math.cos(half)] });
      world.addForce(thing.body, 0, 0, thing.mass * 9.81, ...start.p);
    }
    world.step(this.dt);
    this.steps++;
    for (const thing of this.bodies) {
      world.bodyState(thing.body, state);
      const s = state.values;
      for (let i = 0; i < 3; i++) {
        thing.p[i] = s[BODY.position + i];
        thing.v[i] = s[BODY.velocity + i];
        thing.w[i] = s[BODY.angularVelocity + i];
      }
      for (let i = 0; i < 4; i++) thing.q[i] = s[BODY.quaternion + i];
    }
    for (const car of this.cars) this.follow(car);
  }

  // Reads a car, and puts its parts where they are.
  follow(car) {
    this.world.sampleCar(car.index, car.readout);
    const s = car.readout.values;
    const part = (from, n) => Array.from(s.subarray(from, from + n));
    car.p = part(BODY.position, 3);
    car.q = part(BODY.quaternion, 4);
    car.v = part(BODY.velocity, 3);
    car.w = part(BODY.angularVelocity, 3);
    for (const box of [car.body, car.cabin]) {
      if (box) Object.assign(box, { p: add(car.p, rotate(car.q, box.at)), q: car.q });
    }
    car.wheels.forEach((wheel, i) => {
      const at = CAR_SAMPLE.wheels + WHEEL_SAMPLE * i;
      wheel.angle += s[at + WHEEL.spin] * this.dt;
      wheel.load = s[at + WHEEL.load];
      wheel.p = add(car.p, rotate(car.q, add(wheel.at, [0, 0, s[at + WHEEL.travel]])));
      wheel.q = after(car.q, after(turned([0, 0, 1], s[at + WHEEL.steer]), after(turned([0, 1, 0], wheel.angle), ACROSS)));
    });
  }
}
