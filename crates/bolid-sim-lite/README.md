# bolid-sim-lite

A small, deterministic car physics engine for games, in Rust with no
dependencies, built for WebAssembly. It is held to 15,000 lines (counted
after `cargo fmt`, tests included) and is about 9,000 now; see [Size](#size).

```bash
cargo test -p bolid-sim-lite
cargo build --release --target wasm32-unknown-unknown -p bolid-sim-lite
# -> target/wasm32-unknown-unknown/release/bolid_sim_lite.wasm (about 220 KB)
```

## What it simulates

- **A rigid body world** at a fixed step: dynamic boxes, spheres
  and cylinders, static boxes, spheres and planes (`shape.rs`), and static triangle meshes
  for tracks (`mesh.rs`: ground, banking, walls, ramps and bridges as
  two-sided triangles in a grid, that wheels ride and boxes hit,
  while spheres and cylinders pass through; a box
  catches on a mesh's edges only where they are sharp, its border or a
  bend of more than 30°, so it slides over a smooth surface's grid, and a
  corner past a wall's top or a ledge's edge isn't through its face);
  contacts found by separating axes
  with face clipping for boxes (`collide.rs`), and for a cylinder in any
  attitude against a box or another cylinder by GJK, EPA and a last step to
  the exact normal (`convex.rs`: the way out it finds is within 0.01% of the
  shortest, or 0.1% a metre deep in round shapes), solved by sequential impulses
  with Coulomb friction, restitution and speculative contacts
  (`solver.rs`). A body caught deep inside something is eased out at 2 m/s
  at most (`max_push`), and one turning freely in the air keeps its angular
  momentum and its energy (`body.rs`). Cars can roll over and land on their roof, drive off a
  platform and fall, and hit each other or loose boxes.
- **Cars** (`car.rs`): one body carries the whole car's mass and inertia,
  plus a collision box. Each wheel casts a ray along the body's down axis
  against the statics and other bodies, so wheels follow ramps and
  platforms and lose contact over an edge.
  - Suspension: linear spring with preload (the car rests at its measured
    height under its measured loads), separate bump and rebound damping,
    a progressive, damped bump stop that gives back little of what it
    takes (no bounce off a hard landing), droop limited by the spring's
    free length, an anti-roll bar per axle.
  - Suspension geometry: a roll centre height per wheel and an anti-pitch
    (anti-dive, anti-squat, anti-lift) angle. The links carry part of the
    load transfer straight to the tyres, so a higher roll centre means less
    body roll for the same lateral load transfer.
  - Tyres (`tyre.rs`): TMeasy-style force-slip curves (initial slope, peak,
    sliding value) per direction, changing with load (grip per newton
    falls as load rises), combined through a normalised slip vector so
    braking or driving in a turn costs side grip; rolling resistance.
    Surfaces scale grip (`StaticCollider::grip`, `TriMesh::grip`), and so
    does the host, wheel by wheel (`Car::wheel_grip`: the surface under each
    wheel, when the game knows it better than the ground does).
  - Wheels spin up and lock: each wheel's spin is integrated implicitly in
    the tyre's slope, which keeps stiff tyres stable at 240 Hz or lower.
  - Drivetrain (`drivetrain.rs`): engine on a torque curve with friction,
    idle governor, rev limiter and inertia; a torque converter with stall
    speed, torque multiplication and a lock-up clutch (a clutch car is a
    converter that locks early); automatic or manual gearbox with shift
    time; per-wheel torque shares (open differentials) with viscous
    couplings on each axle and between axles.
  - Aerodynamic drag, and downforce (or lift) at each axle.
- **Water and motorboats** (`water.rs`, `boat.rs`): waves, a current, loose
  things that float, and planing boats with a steerable drive; see
  [docs/boats.md](../../docs/boats.md).
- **Determinism**: a fixed order of operations, `f64` throughout, no
  threads, no allocation per step once warm. WebAssembly's floating point
  is deterministic, so the same inputs give the same bits on every device.

Not simulated: tyre relaxation (forces follow slip instantly), camber,
compliance steer beyond a steering gain per wheel, wheel mass separate from
the body, joints between bodies.

## Using it

From Rust, build a `World`, add statics, bodies and cars, set each car's
`inputs`, and call `world.step(dt)`:

```rust
use bolid_sim_lite::{CarConfig, Inputs, Quat, StaticCollider, Vec3, World};

let mut world = World::new();
world.add_static(StaticCollider::ground());
let car = world.add_car(CarConfig::default(), Vec3::new(0.0, 0.0, 0.6), Quat::IDENTITY);
world.cars[car].inputs = Inputs { steering: 0.1, throttle: 0.5, braking: 0.0 };
for _ in 0..240 {
    world.step(1.0 / 240.0);
}
```

From JavaScript, use `js/bolid.mjs` (see `js/README.md`): the C interface
below as a world with methods, in one file to ship next to the `.wasm`
file. Underneath, it instantiates the `.wasm` file (it imports nothing) and
uses the C interface in `src/ffi.rs`: `bolid_world_new`, `bolid_world_add_plane`
/ `_add_static_box` / `_add_mesh` / `_add_body` / `_add_cylinder`, `bolid_config_new` and `bolid_config_set`
(values by name, such as `wheel.spring_rate` or `tyre.mu_y`, with an index
for the wheel, gear or curve point; see `src/config.rs`),
`bolid_world_add_car`, `bolid_car_set_inputs`, `bolid_world_step`,
`bolid_car_sample`. What met what in the last step is read with
`bolid_world_contact_count` and `bolid_world_contacts` (11 values per contact
point: both things, the point, the normal, the depth and the impulse). A game adds its own forces with `bolid_body_add_force`
(for the next step), sets each wheel's surface grip with
`bolid_car_set_wheel_grip`, eases each wheel's brake with
`bolid_car_set_wheel_brake` (an anti-lock system), holds the clutch open
with `bolid_car_set_declutched` (a driver at rest off the throttle),
takes a car out of the world and back with
`bolid_body_set_enabled`, and sets how much of a closing speed a body or a
static plane or box gives back with `bolid_body_set_restitution` and
`bolid_static_set_restitution` (0.1 until set; a mesh is given its own when
added), and a body's friction with `bolid_body_set_friction` (0.6 until
set). `bench/engines/bolid-sim-lite/` is a complete
example.

Axes are ISO 8855 (x forward, y left, z up), units SI, steering in
[-1, 1] with positive turning left, pedals in [0, 1].

## How well it matches the reference vehicles

The bench (`bench/`) tunes it to each Project Chrono reference vehicle and
scores it on held-out runs, next to the other engines. Its global score is
0.365, against 0.516 for Jolt and 0.498 for Rapier (lower is better); see
`bench/README.md` and `bench/engines/bolid-sim-lite/README.md`.

## Size

The crate must stay under 15,000 lines of Rust after `cargo fmt`,
counting `src/` and `tests/`:

```bash
cargo fmt && cat crates/bolid-sim-lite/src/*.rs crates/bolid-sim-lite/tests/*.rs | wc -l
```
