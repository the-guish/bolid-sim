# bolid-sim

The deterministic car physics engine, in Rust with no dependencies, built
for WebAssembly. It started from bolid-sim-lite's core (the rigid body
world, collisions and contact solver are the same) and grows by features
that are measured against the reference vehicles one at a time. Every
vehicle model feature sits behind a switch (`Features` in
`src/features.rs`, `feature.<name>` in the C interface), so a game can turn
off what it does not need and the bench can measure what each one buys.

```bash
cargo test -p bolid-sim
cargo build --release --target wasm32-unknown-unknown -p bolid-sim
```

## Features

With every switch off, the car is a basic game car: rigid body,
spring-damper suspension, tyres whose force grows linearly with slip up to
a friction ellipse, wheels that roll with the ground, and a clutch that
slips at launch and then locks. Each switch adds one model:

| Switch | Adds | Off |
|---|---|---|
| `wheel_spin` | wheel spin integrated against the tyre (implicitly), so wheels spin up and lock | wheels roll with the ground; drive and brakes are a force demand on the tyre |
| `tyre_curve` | TMeasy-style curve: rounded peak, sliding fall-off | linear to the peak force, flat after it |
| `load_sensitivity` | grip and stiffness per newton fall as load rises | forces in proportion to load |
| `combined_slip` | TMeasy normalised slip vector | pure forces clipped to a friction ellipse |
| `anti_roll` | anti-roll bars | none |
| `link_geometry` | roll centres and anti-pitch: links carry load transfer to the tyres | all load transfer through the springs |
| `converter` | torque converter (stall speed, torque multiplication) with lock-up | clutch slipping at a launch speed, then locked |
| `couplings` | viscous couplings in the axle and centre differentials | open differentials |
| `relaxation` | tyre forces build up over a relaxation length | forces follow slip at once |
| `steer_compliance` | bump (and so roll) steer, and compliance steer with side force | steering is input x gain |
| `camber` | lean from body roll with camber recovery, static camber, camber thrust | upright wheels |

## How much each feature buys

See [What the features buy](#what-the-features-buy), measured with the
bench (`bench/engines/bolid-sim`).

## What the features buy

(Filled in from the bench's feature ladder.)
