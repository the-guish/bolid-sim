// bolid-sim and bolid-sim-lite from JavaScript: their C interface
// (crates/*/src/ffi.rs, the same in both engines) as a world with methods.
// One file with no dependencies, for Node and browsers: a game ships it
// next to the engine's .wasm file.
//
// The engine keeps its numbers in its own memory. A buffer (engine.buffer)
// is a run of f64 values there: the caller writes a pose or a state into
// its `values`, or reads one back, and hands the buffer to the world.
// Nothing here allocates once the buffers are made: a step, a readout or a
// setter is one call into the engine.
//
// Axes are ISO 8855 (x forward, y left, z up), units SI, steering in
// [-1, 1] with positive turning left, pedals in [0, 1].

// ---------- what a buffer holds ----------

export const POSE = 7; // values in a pose: position (3), quaternion x y z w (4)
export const BODY_STATE = 13; // in a body's state: a pose, velocity (3), angular velocity (3), world frame
export const WHEEL_SAMPLE = 12; // per wheel in a car's sample

// Where each part of a body's state starts.
export const BODY = Object.freeze({ position: 0, quaternion: 3, velocity: 7, angularVelocity: 10 });

// A car's reset: a body state, the gear, the engine's rpm, then each
// wheel's spin speed.
export const CAR_RESET = Object.freeze({ gear: 13, rpm: 14, wheels: 15 });

// A car's sample: a body state, the engine's rpm, the gear (the other way
// round from a reset), then WHEEL_SAMPLE values per wheel.
export const CAR_SAMPLE = Object.freeze({ rpm: 13, gear: 14, wheels: 15 });

// A wheel's values in a sample, counted from its first: spin speed,
// steering angle, normal load, suspension travel, in contact (0 or 1), the
// tyre's force forward and left, the contact point's slip velocity forward
// and left (along the ground), and the contact point (3).
export const WHEEL = Object.freeze({
  spin: 0, steer: 1, load: 2, travel: 3, contact: 4,
  forceForward: 5, forceLeft: 6, slipForward: 7, slipLeft: 8, point: 9,
});

export const CONTACT = 11; // in one contact point of the last step

// A contact's values, counted from its first: the body, the kind of the
// other thing (CONTACT_KIND), the other thing's index, the point (3), the
// normal from the other thing to the body (3), the depth (m; negative: not
// yet touching) and the impulse along the normal that the step applied (N s;
// 0: they did not push).
export const CONTACT_AT = Object.freeze({
  body: 0, kind: 1, other: 2, point: 3, normal: 6, depth: 9, impulse: 10,
});

// What the other thing of a contact is: a body, a static (a plane or a
// static box) or a mesh.
export const CONTACT_KIND = Object.freeze({ body: 0, static: 1, mesh: 2 });

// A boat's reset: a body state, then the propeller's speed (turns per second,
// negative astern). A sample begins with one, so a sample is a reset too.
export const BOAT_RESET = 14;

// A boat's sample: a reset, the engine's rpm (never under idle), the
// propeller's thrust (N, negative astern) and the share of it under water, the
// share of the bottom that is wet (0: in the air) and the wetted length along
// the keel (m).
export const BOAT_SAMPLE = 19;
export const BOAT = Object.freeze({ spin: 13, rpm: 14, thrust: 15, immersion: 16, wet: 17, wetLength: 18 });

// How many values a car's reset and its sample take.
export const carResetLength = (wheels) => CAR_RESET.wheels + wheels;
export const carSampleLength = (wheels) => CAR_SAMPLE.wheels + WHEEL_SAMPLE * wheels;

// ---------- loading ----------

// Loads one build of an engine: its .wasm file as a URL (read from disk
// when it is a file: URL, fetched otherwise), as its bytes, or as a compiled
// WebAssembly.Module. Each call makes an engine with a memory of its own.
export async function loadEngine(source) {
  if (typeof source === 'string') throw new Error('bolid: loadEngine takes a URL object, bytes or a WebAssembly.Module');
  let from = source;
  if (source instanceof URL) {
    if (source.protocol === 'file:') {
      // (the comment keeps a bundler from following this into a browser build)
      const fs = await import(/* @vite-ignore */ 'node:fs/promises');
      from = await fs.readFile(source);
    } else {
      const response = await fetch(source);
      if (!response.ok) throw new Error(`bolid: ${source} answered ${response.status}`);
      from = await response.arrayBuffer();
    }
  }
  const made = await WebAssembly.instantiate(from, {});
  return new Engine((made.instance ?? made).exports);
}

// One loaded build: its buffers and its worlds.
class Engine {
  constructor(exports) {
    this.exports = exports; // the C interface itself
    this.keys = new Map(); // config names in the engine's memory, written once
  }

  // `length` f64 values in the engine's memory.
  buffer(length) {
    return new Values(this.exports, length);
  }

  // An empty world with gravity 9.81 m/s² down.
  world() {
    return new World(this);
  }
}

// A run of f64 values in the engine's memory.
class Values {
  constructor(exports, length) {
    this.exports = exports;
    this.length = length;
    this.ptr = exports.bolid_alloc(8 * length);
    this.view = null;
  }

  // The values, to read and to write. The engine's memory moves when it
  // grows (adding to a world, a first step), and a Float64Array made before
  // that is then empty: read `values` again after calling the engine rather
  // than keeping it.
  get values() {
    const memory = this.exports.memory.buffer;
    if (!this.view || this.view.buffer !== memory) this.view = new Float64Array(memory, this.ptr, this.length);
    return this.view;
  }

  free() {
    if (this.ptr) this.exports.bolid_dealloc(this.ptr, 8 * this.length);
    this.ptr = 0;
    this.length = 0;
    this.view = null;
  }
}

// The buffer's place in memory, once it is known to hold `length` values.
function at(buffer, length, what) {
  if (!(buffer.length >= length)) throw new Error(`bolid: ${what} needs a buffer of ${length} values, not ${buffer.length}`);
  return buffer.ptr;
}

// What makes, sets and frees a car's config, and a boat's.
const carConfig = (x) => ({ make: x.bolid_config_new, set: x.bolid_config_set, free: x.bolid_config_free });
const boatConfig = (x) => ({ make: x.bolid_boat_config_new, set: x.bolid_boat_config_set, free: x.bolid_boat_config_free });

// A config from [name, index, value] entries, to free after use.
function configFrom(engine, entries, kind) {
  const x = engine.exports;
  const { make, set, free } = kind(x);
  const config = make();
  for (const [name, index, value] of entries) {
    let key = engine.keys.get(name);
    if (!key) {
      const bytes = new TextEncoder().encode(name);
      const ptr = x.bolid_alloc(bytes.length);
      new Uint8Array(x.memory.buffer, ptr, bytes.length).set(bytes);
      key = [ptr, bytes.length];
      engine.keys.set(name, key);
    }
    const r = set(config, key[0], key[1], index, value);
    if (r !== 0) {
      free(config);
      throw new Error(`bolid config ${name}[${index}]: ${r === -1 ? 'unknown name' : 'bad index'}`);
    }
  }
  return config;
}

// One world: what never moves, bodies, cars, water and boats. Everything it is given is
// copied: a buffer can be reused or freed as soon as the call returns.
class World {
  constructor(engine) {
    this.engine = engine;
    this.x = engine.exports;
    this.ptr = this.x.bolid_world_new();
    this.wheels = []; // each car's number of wheels
  }

  // Frees the world with everything in it.
  free() {
    if (this.ptr) this.x.bolid_world_free(this.ptr);
    this.ptr = 0;
  }

  // Moves everything by dt seconds. Fixed steps give the same results on
  // every device.
  step(dt) {
    this.x.bolid_world_step(this.ptr, dt);
  }

  // m/s²; (0, 0, -9.81) in a new world.
  setGravity(x, y, z) {
    this.x.bolid_world_set_gravity(this.ptr, x, y, z);
  }

  // ---------- what met what ----------
  // The contact points of the last step, CONTACT values each, as CONTACT_AT.
  // Of two bodies, "body" is the one added later. Points and depths are from
  // where things were before the step moved them.

  contactCount() {
    return this.x.bolid_world_contact_count(this.ptr);
  }

  // Writes as many as the buffer holds whole, in the order the step found
  // them, and returns how many. A buffer shorter than one is refused.
  contacts(buffer) {
    const ptr = at(buffer, CONTACT, 'a contact');
    return this.x.bolid_world_contacts(this.ptr, ptr, Math.floor(buffer.length / CONTACT));
  }

  // ---------- what never moves ----------
  // friction: of bodies sliding on it. grip: what it multiplies the tyres'
  // own grip by. Each returns its index.

  // Everything on the side of a plane where n . p <= offset: the ground
  // z = 0 is addPlane(0, 0, 1, 0, friction, grip).
  addPlane(nx, ny, nz, offset, friction, grip) {
    return this.x.bolid_world_add_plane(this.ptr, nx, ny, nz, offset, friction, grip);
  }

  // A box at a pose (its centre and orientation), by its half extents.
  addStaticBox(pose, hx, hy, hz, friction, grip) {
    return this.x.bolid_world_add_static_box(this.ptr, at(pose, POSE, 'a pose'), hx, hy, hz, friction, grip);
  }

  // How much of a body's speed into a plane or a static box comes back (0.1
  // until set; 1: all of it), by the index adding it returned; a mesh is
  // given its own when added. Where two things meet, the larger of their two
  // values counts, and a closing speed under 1 m/s does not bounce.
  setStaticRestitution(index, restitution) {
    this.x.bolid_static_set_restitution(this.ptr, index, restitution);
  }

  // Triangles, solid from both sides, for a track: its ground, banking,
  // walls, ramps and bridges. Wheels ride them and boxes hit them; a ball
  // or a cylinder goes through. vertices: x y z of each; triangles: three vertex indices
  // each. restitution: how much of a box's speed into it comes back.
  addMesh(vertices, triangles, friction, restitution, grip) {
    const x = this.x;
    const vp = x.bolid_alloc(8 * vertices.length);
    const tp = x.bolid_alloc(4 * triangles.length);
    new Float64Array(x.memory.buffer, vp, vertices.length).set(vertices);
    new Uint32Array(x.memory.buffer, tp, triangles.length).set(triangles);
    const mesh = x.bolid_world_add_mesh(this.ptr, vp, vertices.length / 3, tp, triangles.length / 3, friction, restitution, grip);
    x.bolid_dealloc(vp, 8 * vertices.length);
    x.bolid_dealloc(tp, 4 * triangles.length);
    return mesh;
  }

  // ---------- bodies ----------

  // A solid box that moves, by its mass and half extents, at the origin
  // until its state is set. Returns the body's index.
  addBox(mass, hx, hy, hz) {
    return this.x.bolid_world_add_body(this.ptr, mass, hx, hy, hz, 0);
  }

  // A solid ball that moves.
  addBall(mass, radius) {
    return this.x.bolid_world_add_body(this.ptr, mass, 0, 0, 0, radius);
  }

  // A solid cylinder that moves, along its own z axis: it stands on its end,
  // like a can or a disc lying flat, until its state turns it. Like a ball,
  // it goes through meshes.
  addCylinder(mass, radius, halfHeight) {
    return this.x.bolid_world_add_cylinder(this.ptr, mass, radius, halfHeight);
  }

  // Reads a body's state into a buffer of BODY_STATE values.
  bodyState(body, buffer) {
    this.x.bolid_body_get_state(this.ptr, body, at(buffer, BODY_STATE, 'a body state'));
  }

  // Puts a body where, and moving as, a buffer of BODY_STATE values says.
  setBodyState(body, buffer) {
    this.x.bolid_body_set_state(this.ptr, body, at(buffer, BODY_STATE, 'a body state'));
  }

  // A force (N) at a point, both in the world's frame, for the next step
  // only.
  addForce(body, fx, fy, fz, px, py, pz) {
    this.x.bolid_body_add_force(this.ptr, body, fx, fy, fz, px, py, pz);
  }

  // Takes a body out of the world (no forces, contacts or motion), or puts
  // it back.
  setBodyEnabled(body, enabled) {
    this.x.bolid_body_set_enabled(this.ptr, body, enabled ? 1 : 0);
  }

  // The same for a body: how much of the speed between it and what it meets
  // comes back (0.1 until set).
  setBodyRestitution(body, restitution) {
    this.x.bolid_body_set_restitution(this.ptr, body, restitution);
  }

  // A body's friction against what it slides on and what slides on it (0.6
  // until set). Where two things meet, the square root of their two values
  // multiplied counts, so with 0 on either side nothing rubs.
  setBodyFriction(body, friction) {
    this.x.bolid_body_set_friction(this.ptr, body, friction);
  }

  // ---------- cars ----------

  // A car from a config's [name, index, value] entries (crates/*/src/config.rs:
  // 'mass', 'wheel.spring_rate' with the wheel as index, and in bolid-sim
  // 'feature.<name>'...) at a pose. Returns the car's index.
  addCar(entries, pose) {
    const place = at(pose, POSE, 'a pose');
    const config = configFrom(this.engine, entries, carConfig);
    const car = this.x.bolid_world_add_car(this.ptr, config, place);
    this.x.bolid_config_free(config);
    this.wheels[car] = this.x.bolid_car_wheel_count(this.ptr, car);
    return car;
  }

  // The car's body, for bodyState, addForce, setBodyEnabled,
  // setBodyRestitution and setBodyFriction.
  carBody(car) {
    return this.x.bolid_car_body(this.ptr, car);
  }

  wheelCount(car) {
    return this.wheels[car];
  }

  // What the driver does, until set again.
  setInputs(car, steering, throttle, braking) {
    this.x.bolid_car_set_inputs(this.ptr, car, steering, throttle, braking);
  }

  // Selects a gear (-1 reverse, 0 neutral, 1 and up), and whether the
  // gearbox shifts by itself from there.
  setGear(car, gear, automatic) {
    this.x.bolid_car_set_gear(this.ptr, car, gear, automatic ? 1 : 0);
  }

  // Holds the clutch open, as with a driver's foot on the pedal, or lets it
  // work.
  setDeclutched(car, open) {
    this.x.bolid_car_set_declutched(this.ptr, car, open ? 1 : 0);
  }

  // Starts the car again from a buffer laid out as CAR_RESET.
  resetCar(car, buffer) {
    this.x.bolid_car_reset(this.ptr, car, at(buffer, carResetLength(this.wheels[car]), "a car's reset"));
  }

  // Reads the car into a buffer laid out as CAR_SAMPLE.
  sampleCar(car, buffer) {
    this.x.bolid_car_sample(this.ptr, car, at(buffer, carSampleLength(this.wheels[car]), "a car's sample"));
  }

  // What the surface under a wheel multiplies its grip by (1: as the ground
  // gives), when the game knows it better than the ground does.
  setWheelGrip(car, wheel, grip) {
    this.x.bolid_car_set_wheel_grip(this.ptr, car, wheel, grip);
  }

  // The share of a wheel's brake torque let through (1: all), as an
  // anti-lock system eases it.
  setWheelBrake(car, wheel, share) {
    this.x.bolid_car_set_wheel_brake(this.ptr, car, wheel, share);
  }

  // ---------- water ----------

  // Water everywhere under a level (m): dry land is what stands above it.
  // density: 1000 kg/m³ fresh, 1025 salt, 0 none. The current (m/s) carries
  // everything afloat, the waves too: changing it under way moves them.
  setWater(level, density = 1000, currentX = 0, currentY = 0) {
    this.x.bolid_world_set_water(this.ptr, level, density, currentX, currentY);
  }

  // Waves of one length, running towards a heading (rad, anticlockwise from
  // x). amplitude: from the still surface to a crest, m; length: from crest
  // to crest, m. They run as fast as waves that long do. Several add up.
  addWave(amplitude, length, heading, phase = 0) {
    this.x.bolid_world_add_wave(this.ptr, amplitude, length, heading, phase);
  }

  clearWaves() {
    this.x.bolid_world_clear_waves(this.ptr);
  }

  // Seconds the waves have run for. Set it back with the boats to start a
  // race again on the same water.
  waterTime() {
    return this.x.bolid_world_water_time(this.ptr);
  }

  setWaterTime(time) {
    this.x.bolid_world_set_water_time(this.ptr, time);
  }

  // The height of the surface over a point, now: to draw it.
  waterHeight(x, y) {
    return this.x.bolid_world_water_height(this.ptr, x, y);
  }

  // Makes a loose body (addBox, addBall, addCylinder) float: a buoy, a log.
  // drag: its faces' drag coefficient. Whether it floats or sinks is up to
  // its mass and its size.
  floatBody(body, drag = 1) {
    if (!this.x.bolid_body_float(this.ptr, body, drag)) throw new Error("bolid: a boat's body floats already");
  }

  // ---------- boats ----------

  // A motorboat from a config's [name, index, value] entries
  // (crates/*/src/boat.rs: 'mass', 'length', 'power'...) at a pose, its
  // centre of mass com_z above the keel. Returns the boat's index.
  addBoat(entries, pose) {
    const place = at(pose, POSE, 'a pose');
    const config = configFrom(this.engine, entries, boatConfig);
    const boat = this.x.bolid_world_add_boat(this.ptr, config, place);
    this.x.bolid_boat_config_free(config);
    return boat;
  }

  // The boat's body, as carBody.
  boatBody(boat) {
    return this.x.bolid_boat_body(this.ptr, boat);
  }

  // What the driver does, until set again. throttle: -1 (full astern) to 1;
  // there are no brakes. trim: the drive's, -1 (bow down) to 1 (bow up).
  setBoatInputs(boat, steering, throttle, trim = 0) {
    this.x.bolid_boat_set_inputs(this.ptr, boat, steering, throttle, trim);
  }

  // Starts the boat again from a buffer of BOAT_RESET values, or from a
  // sample of it. Its inputs stay as they were set.
  resetBoat(boat, buffer) {
    this.x.bolid_boat_reset(this.ptr, boat, at(buffer, BOAT_RESET, "a boat's reset"));
  }

  // Reads the boat into a buffer laid out as BOAT.
  sampleBoat(boat, buffer) {
    this.x.bolid_boat_sample(this.ptr, boat, at(buffer, BOAT_SAMPLE, "a boat's sample"));
  }
}
