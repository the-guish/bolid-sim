// One world of an engine and what stands in it: what each thing looks like
// and, after every step, where it is. No drawing here, so the scenarios run
// in Node as they do in the browser.

import { BODY, BODY_STATE, POSE } from '../../js/bolid.mjs';
import { LEVEL } from './maths.mjs';

const GRIP = 1; // the tyres' share of a surface's grip: no cars here

export class Stage {
  constructor(engine, dt) {
    this.world = engine.world();
    this.state = engine.buffer(BODY_STATE);
    this.pose = engine.buffer(POSE);
    this.dt = dt;
    this.steps = 0;
    this.things = []; // everything drawn: { shape, p, q, colour, layer, body? }
    this.bodies = []; // the things that move, by the engine's index
    this.held = []; // bodies the stage carries along itself
  }

  get time() {
    return this.steps * this.dt;
  }

  free() {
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
  }
}
