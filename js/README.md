# js: the engines from JavaScript

`bolid.mjs` is both engines' C interface (`crates/*/src/ffi.rs`, the same
in bolid-sim and bolid-sim-lite) as a world with methods. One file, no
dependencies, for Node and browsers: a game ships it next to the `.wasm`
file of the engine it uses. The bench's two adapters
(`bench/engines/bolid-sim*/`) call the engines through it.

```js
import { BODY, CAR_SAMPLE, POSE, carSampleLength, loadEngine } from './bolid.mjs';

const engine = await loadEngine(new URL('./bolid_sim.wasm', import.meta.url));
const world = engine.world();
world.addPlane(0, 0, 1, 0, 0.6, 1); // the ground z = 0: friction 0.6, the tyres' own grip

const pose = engine.buffer(POSE);
pose.values.set([0, 0, 0.6, 0, 0, 0, 1]); // position, then quaternion x y z w
const car = world.addCar([['mass', 0, 1400], ['wheel.spring_rate', 0, 30000]], pose);
pose.free(); // the world copied it

const sample = engine.buffer(carSampleLength(world.wheelCount(car)));
for (let i = 0; i < 240; i++) {
  world.setInputs(car, 0.1, 0.5, 0); // steering, throttle, braking
  world.step(1 / 240);
  world.sampleCar(car, sample);
}
const s = sample.values;
console.log(s[BODY.position], s[BODY.position + 1], s[CAR_SAMPLE.rpm]);
world.free();
```

## Loading

`loadEngine(source)` takes the `.wasm` file as a `URL` (read from disk when
it is a `file:` URL, fetched otherwise), as its bytes, or as a compiled
`WebAssembly.Module`. Each call makes an engine with a memory of its own;
a game loads one and keeps it.

## Buffers

The engine keeps its numbers in its own memory. `engine.buffer(n)` is `n`
f64 values there: write a pose or a state into its `values`, or read one
back, and hand the buffer to the world. `free()` gives it back.

Read `values` again after calling the engine rather than keeping the array
it returned: the engine's memory moves when it grows (adding to a world, a
first step), and an array made before that is then empty. `values` makes a
new one only then, so nothing is allocated per step.

What a buffer holds, by position (the names are exported):

| Buffer | Length | Layout |
|---|---|---|
| a pose | `POSE`, 7 | position (3), quaternion x y z w (4) |
| a body's state | `BODY_STATE`, 13 | `BODY`: a pose, velocity (3), angular velocity (3), world frame |
| a car's reset | `carResetLength(wheels)` | `CAR_RESET`: a body state, gear, engine rpm, then each wheel's spin speed |
| a car's sample | `carSampleLength(wheels)` | `CAR_SAMPLE`: a body state, engine rpm, gear, then `WHEEL_SAMPLE` (12) values per wheel |
| a boat's reset | `BOAT_RESET`, 14 | a body state, then the propeller's speed (turns per second, negative astern) |
| a boat's sample | `BOAT_SAMPLE`, 19 | `BOAT`: a reset (so a sample is one too), engine rpm, thrust, the propeller's share under water, the bottom's wet share, the wetted length |
| contacts | `CONTACT` (11) each | `CONTACT_AT`: the body, the kind of the other thing, its index, the point (3), the normal (3), the depth, the impulse |

A wheel's values in a sample (`WHEEL`): spin speed, steering angle, normal
load, suspension travel, in contact (0 or 1), the tyre's force forward and
left, the contact point's slip velocity forward and left, and the contact
point (3). A buffer shorter than a call needs is refused.

## A world

| | Methods |
|---|---|
| The world | `step(dt)`, `setGravity(x, y, z)`, `free()` |
| What met what | `contactCount()`, `contacts(buffer)` |
| What never moves | `addPlane(nx, ny, nz, offset, friction, grip)`, `addStaticBox(pose, hx, hy, hz, friction, grip)`, `addMesh(vertices, triangles, friction, restitution, grip)`, `setStaticRestitution(index, restitution)` |
| Bodies | `addBox(mass, hx, hy, hz)`, `addBall(mass, radius)`, `addCylinder(mass, radius, halfHeight)`, `bodyState(body, buffer)`, `setBodyState(body, buffer)`, `addForce(body, fx, fy, fz, px, py, pz)`, `setBodyEnabled(body, enabled)`, `setBodyRestitution(body, restitution)`, `setBodyFriction(body, friction)` |
| Cars | `addCar(entries, pose)`, `carBody(car)`, `wheelCount(car)`, `setInputs(car, steering, throttle, braking)`, `setGear(car, gear, automatic)`, `setDeclutched(car, open)`, `resetCar(car, buffer)`, `sampleCar(car, buffer)`, `setWheelGrip(car, wheel, grip)`, `setWheelBrake(car, wheel, share)` |
| Water | `setWater(level, density, currentX, currentY)`, `addWave(amplitude, length, heading, phase)`, `clearWaves()`, `waterHeight(x, y)`, `waterTime()`, `setWaterTime(time)`, `floatBody(body, drag)` |
| Boats | `addBoat(entries, pose)`, `boatBody(boat)`, `setBoatInputs(boat, steering, throttle, trim)`, `resetBoat(boat, buffer)`, `sampleBoat(boat, buffer)` |

Water and boats: [docs/boats.md](../docs/boats.md).

`friction` is for bodies sliding on a surface or on each other: the square
root of the two values multiplied counts, and a body has 0.6 until set (a
car's body, its config's `body_friction`). `grip` multiplies the tyres'
own grip on it. `restitution` is how much of the closing speed comes back
when two things meet, from 0 to 1: the larger of their two values counts,
and under 1 m/s nothing bounces. A plane, a static box and a body have 0.1
until set (a car's body, its config's `body_restitution`); `index` is what
`addPlane` or `addStaticBox` returned. A car's config is a list of `[name, index, value]` entries
(`crates/*/src/config.rs`: `mass`, `wheel.spring_rate` with the wheel as
index, and in bolid-sim `feature.<name>`...); an unknown name or a bad
index is refused.
Wheels ride a mesh and boxes hit it; a ball or a cylinder goes through it. A
cylinder's axis is its own z, so until turned it stands on its end, like a
can or a disc lying flat.

`contacts(buffer)` reads what met what in the last step, one record per
contact point (two things can have several): it writes as many as the buffer
holds whole, in the order the step found them, returns how many, and
`contactCount()` says how many there were. The other thing's kind is in
`CONTACT_KIND`: a body, a static (the index `addPlane` or `addStaticBox`
returned) or a mesh (`addMesh`'s). Of two bodies, "body" is the one added
later. The normal points from the other thing to the body. A point is found
up to 2 cm before the shapes touch (a negative depth); its impulse is 0 when
they did not push each other, and can be above 0 before they touch, as the
step stops or bounces what would otherwise pass. Points and depths are from
where things were before the step moved them. A car's wheels are rays, not
contacts; its body's box is reported like any other.

```js
const contacts = engine.buffer(64 * CONTACT); // made once
world.step(1 / 240);
const n = world.contacts(contacts);
const c = contacts.values;
for (let at = 0; at < n * CONTACT; at += CONTACT) {
  if (c[at + CONTACT_AT.impulse] > 0) console.log(c[at + CONTACT_AT.body], c[at + CONTACT_AT.kind], c[at + CONTACT_AT.other]);
}
```

A world needs no cars. With gravity off and forces of the host's own it is
a plain world of bodies:

```js
const world = engine.world();
world.setGravity(0, 0, 0);
const box = world.addBox(800, 2, 1, 0.5); // mass, half extents
const state = engine.buffer(BODY_STATE);
state.values.set([0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0]);
world.setBodyState(box, state);
world.addForce(box, 400, 0, 0, 0, 1, 0); // N, at a point of the world, for the next step only
world.step(1 / 120);
world.bodyState(box, state);
```

Axes are ISO 8855 (x forward, y left, z up), units SI, steering in
[-1, 1] with positive turning left, pedals in [0, 1].

## Tests

```bash
cd js && npm test
```

It builds both engines' WebAssembly first (needs the
`wasm32-unknown-unknown` Rust target) and runs every test on both. One test
holds the file to the engines: it must name every function they export and
no other, so a change to `ffi.rs` comes with its change here.
