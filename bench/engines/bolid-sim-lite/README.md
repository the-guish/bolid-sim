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
