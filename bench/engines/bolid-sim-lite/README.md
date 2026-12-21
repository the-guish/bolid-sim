# bolid-sim-lite adapter

This adapter fits bolid-sim-lite, this repository's small engine
(`crates/bolid-sim-lite`, no dependencies), through its WebAssembly build:
the bench runs the same `.wasm` file a game would ship. Build it first:

```bash
npm run build   # cargo build --release --target wasm32-unknown-unknown -p bolid-sim-lite
```

(`npm test` in `bench/` builds it too.)

Each car gets its own world with a flat ground plane, stepped at 240 Hz.
Measured values are used as they are: mass and inertia, wheel positions,
toe, rolling radius, static loads, steering gains (rear included), gear
ratios, the engine's torque curve, idle and maximum speed, the driven
wheels and the front/rear torque split. The suspension is laid out so the
car rests at its measured height under its measured loads, whatever the
spring rate.

Tuned (`src/params.mjs`): spring frequency and damping ratio per axle, a
rebound scale, anti-roll bars, roll centre height per axle (as a share of
the centre of mass height) and anti-pitch per axle; tyres: lateral peak
friction and cornering stiffness per axle, longitudinal peak friction and
slip stiffness, slip at the peak and sliding value in each direction, load
sensitivity of friction and of stiffness, rolling resistance; wheel spin
inertia, brake and steering scales; engine torque scale, inertia and
friction; converter stall speed and torque ratio, lock-up speed ratio;
shift speeds and time; axle and centre differential couplings; drag.

Unlike Jolt and Rapier, nothing is added in the adapter: the engine has
the drivetrain, anti-roll bars, rolling resistance and drag itself.

## Results

Fitted to the 11 reference vehicles with the default protocol (budget
3000, seed 1): **global score 0.365**, against 0.516 for Jolt and 0.498
for Rapier; median over all 11 vehicles 0.452 (Jolt 0.548, Rapier
0.526). It is the best of the three on 9 of the 11 vehicles (not on `artcar`,
0.484 against Jolt's 0.475, nor on `gator`, 0.720 against Rapier's
0.593; both have only one or two stages of data). Stage medians: longitudinal 0.282, steady
0.747, transient 0.185, combined 0.797.

Steady cornering gains the most: tyres with load sensitivity and a slip
curve, wheels that spin, and roll-centre load transfer bring the steady
stage from 1.07 (Jolt) and 1.29 (Rapier) to 0.75. Fits are also quick: a
vehicle takes 2 to 5 minutes with 2 workers, against 8 to 17 minutes with
4 for the other two.

The worst vehicle is `nissan_patrol` (0.937), as it is for every engine:
its measured description is degenerate (a one-point torque curve, because
Chrono's powertrain for it holds a nearly constant engine speed).
