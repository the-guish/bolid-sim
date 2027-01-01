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

The world, the C interface and the car's inputs and readouts are
bolid-sim-lite's (see its README): static planes, boxes and triangle
meshes for tracks, loose boxes, spheres and cylinders, per-wheel surface grip and brake share set by the
host, a clutch it can hold open, downforce at each axle, forces added by
the host, how much bodies and statics bounce, cars taken out of the
world and put back, and the last step's contacts read out (what met what,
where, and with what impulse).

Both also have open water, things that float and motorboats:
[docs/boats.md](../../docs/boats.md).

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

## On the bench

With the default features, bolid-sim's global score is **0.317**, against
0.365 for bolid-sim-lite, 0.498 for Rapier and 0.516 for Jolt (lower is
better; median over all 11 vehicles 0.363). For a vehicle whose
powertrain behaves like a torque-converter automatic, switch on
`converter` (on `hmmwv`, 1.07 to about 0.79). Details: `bench/engines/bolid-sim/README.md`.

## Default features

On by default (`Features::DEFAULT`): `wheel_spin`, `tyre_curve`,
`load_sensitivity`, `combined_slip`, `anti_roll`. The others are off by
default because they did not measurably improve the fit (below); each can
be switched on in the config (`feature.<name>`, or `Features` from Rust).

## What the features buy

Measured with the bench (`bench/engines/bolid-sim`) on the six reference
vehicles scored on every stage (`sedan`, `audi`, `g500`, `uaz469`,
`uazbus`, `duro`). Scores are the bench's held-out NRMSE (lower is better);
"global" is the median over the six vehicles.

**1. Feature ladder** (one feature added per step, budget 1500 per vehicle):

| Step | global | longitudinal | steady | transient | combined |
|---|---:|---:|---:|---:|---:|
| every switch off | 0.427 | 0.243 | 1.173 | 0.231 | 0.717 |
| + wheel_spin | 0.424 | 0.256 | 0.879 | 0.218 | 0.689 |
| + tyre_curve | 0.372 | 0.224 | 0.637 | 0.222 | 0.577 |
| + load_sensitivity | 0.369 | 0.244 | 0.683 | 0.180 | 0.662 |
| + combined_slip | 0.382 | 0.259 | 0.707 | 0.215 | 0.677 |
| + anti_roll | 0.358 | 0.272 | 0.607 | 0.197 | 0.629 |
| + link_geometry | 0.370 | 0.253 | 0.702 | 0.186 | 0.667 |
| + converter | 0.397 | 0.245 | 0.666 | 0.205 | 0.674 |
| + couplings | 0.409 | 0.225 | 0.788 | 0.186 | 0.807 |
| + relaxation | 0.463 | 0.237 | 0.955 | 0.239 | 0.896 |
| + steer_compliance | 0.451 | 0.283 | 0.971 | 0.184 | 0.926 |
| + camber | 0.447 | 0.305 | 0.590 | 0.198 | 0.945 |

**2. Feature sets at full budget** (3000 per vehicle), with every
switchable feature's parameters starting where the feature does nothing,
so turning one on starts the fit from the car without it:

| Set | Features | global | longitudinal | steady | transient | combined |
|---|---|---:|---:|---:|---:|---:|
| A | wheel_spin, tyre_curve, anti_roll | 0.339 | 0.235 | 0.653 | 0.187 | 0.604 |
| **B (default)** | A + load_sensitivity, combined_slip | **0.317** | 0.244 | **0.539** | 0.175 | 0.635 |
| C | B + link_geometry | 0.345 | 0.337 | 0.588 | 0.181 | 0.658 |
| D | C + converter, couplings | 0.411 | **0.212** | 0.783 | **0.174** | 0.981 |
| E | every feature | 0.368 | 0.217 | 0.689 | 0.183 | 0.775 |
| F | every feature but relaxation | 0.401 | 0.264 | 0.680 | 0.180 | 0.760 |
| G | A + camber | 0.390 | 0.246 | 0.802 | 0.204 | 0.696 |
| H | C + camber | 0.400 | 0.261 | 0.672 | 0.199 | 0.916 |

What this says, in order of value:

1. **The basics carry most of it.** With every switch off the engine
   already scores 0.427, better than Jolt (0.516) and Rapier (0.498) with
   twice the budget: a suspension laid out at the measured geometry and
   loads, tyres with a real slip stiffness and the measured drivetrain.
2. **`tyre_curve`** is the largest single gain (0.424 to 0.372 on the
   ladder), mostly in steady cornering.
3. **`anti_roll`** comes next (0.382 to 0.358), again in steady cornering.
4. **`load_sensitivity` and `combined_slip`** pay together once their
   parameters start neutral (A 0.339 to B 0.317): steady 0.653 to 0.539.
5. **`converter` and `couplings`** buy the best longitudinal and transient
   scores (D) but lose more in steady and combined cornering than they
   gain: worth switching on where launches and engine speed matter more
   than cornering balance.
6. **`link_geometry`, `camber`, `steer_compliance` and `relaxation`** did
   not improve the fit. Relaxation makes even the transient stage worse:
   the reference tyres respond with little lag at these speeds.

Two cautions. Every feature adds parameters, and at a fixed budget the fit
then explores less: differences under about 0.02 in the global score, and
0.05 for one vehicle, are within the spread between fits, so B's lead over
A (0.022) is at the edge of what one seed can show; its steady-state gain
(0.653 to 0.539) is clearer. Starting values matter: the ladder used
non-neutral starts, and with them (the first run of set B) load
sensitivity and combined slip seemed to cost 0.022 (0.361 against 0.339)
instead of buying 0.022.
