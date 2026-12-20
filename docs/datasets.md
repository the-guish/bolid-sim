# Reference datasets

What `python -m bolid_refgen generate` writes, and how the runs are driven.

## Layout

```
<out>/
  manifest.json            generator version and commit, catalogue hash, backend,
                           and one entry per run (termination, phases, quality, hashes)
  NOTICE.txt               what the folders hold and their licences
  vehicles/
    LICENSE-chrono.txt     BSD-3-Clause licence of the copied Chrono files
    <vehicle>/params.json  static parameters measured on the settled model
    <vehicle>/files/...    copies of the vehicle's Chrono data files (JSON, .tir)
  runs/<vehicle>__<run id>/
    state.csv.gz           every channel at the output rate (200 Hz by default)
    inputs.csv.gz          steering, throttle and braking applied at every step
    run.json               scenario, sweep values, resolved settings, phase times,
                           termination, static parameters, numerical quality, hashes
```

File hashes are SHA-256 of the uncompressed CSV text. The gzip files carry
no name or time, so identical runs give identical files.

## Conventions

- ISO 8855 axes: x forward, y left, z up. Positive yaw turns left, positive
  roll lowers the right side, positive pitch lowers the nose.
- SI units, angles in radians, wheel speeds in rad/s.
- Inputs: `steering` in [-1, 1], positive turns left, scaled to the
  vehicle's maximum steering angle (`params.json`); `throttle` and
  `braking` in [0, 1].
- Body-frame quantities are in the vehicle reference frame, at the vehicle's
  centre of mass (including the wheels). Accelerations are kinematic: gravity
  is not included.

## state.csv.gz columns

| Column | Meaning |
|---|---|
| `t` | simulation time (s) |
| `phase` | `settle`, `runup`, `manoeuvre`, or `done` on the final row |
| `steering`, `throttle`, `braking` | inputs applied in the step that starts at `t` |
| `gear` | current gear |
| `x`, `y`, `z` | centre-of-mass position on the ground plane (z: height above the ground) |
| `roll`, `pitch`, `yaw` | body angles (ZYX); the settled model is not level (`static_pitch`) |
| `vx`, `vy`, `vz` | centre-of-mass velocity in the body frame |
| `roll_rate`, `pitch_rate`, `yaw_rate` | angular velocity in the body frame |
| `ax`, `ay`, `az` | centre-of-mass acceleration in the body frame |
| `speed` | horizontal speed, `hypot(vx, vy)` |
| `sideslip` | `atan2(vy, abs(vx))` |
| `engine_rpm`, `engine_torque` | engine speed and output torque (N·m) |

Then, for each wheel `fl`, `fr`, `rl`, `rr` (front/rear, left/right):

| Column | Meaning |
|---|---|
| `<w>_steer` | road-wheel steering angle relative to the chassis (includes static toe) |
| `<w>_omega` | wheel spin speed |
| `<w>_slip_ratio`, `<w>_slip_angle` | slip as Chrono's tyre model reports it. Chrono's sign: a negative slip angle gives a positive (leftward) lateral force |
| `<w>_camber` | camber angle as Chrono reports it |
| `<w>_vx`, `<w>_vy` | wheel-centre velocity in the tyre frame (heading of the wheel, on the road plane), so any slip convention can be recomputed |
| `<w>_fx`, `<w>_fy`, `<w>_fz` | tyre force on the wheel in the tyre frame |
| `<w>_mz` | aligning moment about the tyre frame's vertical axis |
| `<w>_spindle_z` | wheel-centre height in the vehicle reference frame; suspension travel is its change from `static_spindle_z` |

## params.json

Measured on the model once it has settled on its suspension, before it
moves: mass, inertia about the centre of mass, centre-of-mass height and
position in the reference frame, wheelbase and tracks, maximum steering
angle, static roll and pitch, and per wheel the centre position relative to
the centre of mass, static load, static spindle height, static steering
angle (toe), tyre radius and width, wheel and tyre mass. Everything else
(engine map, gear ratios, suspension geometry, spring and damper curves, tyre
coefficients) is in the copied data files.

## How a run is driven

Each run goes through three phases:

1. **settle** (3 s): brakes on while the car settles on its suspension.
2. **run-up**: the speed controller and the path follower bring the car to
   the entry speed on the run-up path (a straight line, or the circle for
   cornering tests). The run-up ends once the speed has stayed within
   0.15 m/s of the target for 2 s. Skipped when the entry speed is 0.
3. **manoeuvre**: each input channel follows its own mode, for the
   scenario's duration or until a stop condition.

There are three kinds of driver:

- **Open-loop profiles** give an input as a function of time only:
  `step`, `ramp`, `sine`, `sine_dwell` (one sine held at its second peak)
  and `chirp` (linear frequency sweep). `"from": "hold"` starts a profile
  from the value the channel had when the manoeuvre began.
- **Closed-loop controllers** act like a test driver: a PI speed controller
  (throttle, and braking when too fast) and a pure-pursuit path follower
  (steering) on a line, circle or lane-change path.
- **Hold** keeps the steering, or the cruising throttle (mean over the
  steady part of the run-up), as it was when the manoeuvre began.

Steering modes: `path`, `profile`, `hold`. Longitudinal modes: `speed`
(hold the entry speed, optionally with `accel`), `pedals` (throttle and
braking as numbers or profiles), `hold`.

Whichever driver is used, `inputs.csv.gz` holds the inputs applied at every
step. An engine is fitted by replaying them open loop: a run from rest can
be replayed whole; a window of a run starts from the recorded state at its
first row. The closed-loop drivers decide which data is collected, never
what an engine is compared against.

Stop conditions: `duration`, `stopped` (below the stopped speed for 0.5 s),
`spin` (sideslip above 0.5 rad), `rollover` (roll above 0.8 rad), `off_path`
(more than 4 m from the path), `path_end`, `runup_timeout`, `time_limit`.

## Catalogue format

`refgen/catalogue/scenarios.json` has `defaults` and `scenarios`. Any list
of values in a scenario is a sweep: the scenario expands into one run per
combination, with ids like `step_steer__speed20__amplitude0.04`. Two sweeps
in one scenario must not share a key name.

## Numerical quality

Every run checks that the reference simulation is numerically sound:

- **Tyre-force chatter.** At too large a step, Chrono's slip-based tyre
  models chatter: wheel speeds alternate from one step to the next and tyre
  forces flip sign, mostly at low speed. Each run measures, at every step
  above 1 m/s, the second difference of each tyre's horizontal force over
  its load. A run with more than 0.1 % of its steps above 0.05 is marked not
  clean (`quality` in `run.json`, `clean` in the manifest). Below 1 m/s
  slip-based tyre models are unreliable whatever the step (slip is divided by
  the speed): those steps are only counted (`steps_below_min_speed`), so data
  near standstill should be read with care. At 1 ms the bundled saloon's
  tyres chatter below about 10 m/s; at 0.25 ms, the default step (about
  2.2 s of computing per simulated second), its runs are clean.
- **Finite values.** A run whose state becomes NaN or infinite stops with
  termination `non_finite` and is marked not clean.
- **Same results in every process** (tested): the same run gives the same
  bytes in separate processes.

Two Chrono 10 pitfalls found on the way, both handled in the backend:

- `ChVehicle::GetPointAcceleration` does not agree with the velocities
  Chrono reports once the car turns, so refgen computes accelerations from
  the chassis body's own state.
- Vectors read from temporary objects Chrono returns (`GetCOMFrame().GetPos()`,
  `GetState().lin_vel`, a tyre report's `force`) refer into those objects and
  read garbage once Python frees them: the backend copies them out and keeps
  every object it hands to Chrono referenced.

## The bundled vehicle

`sedan` is Chrono's sample mid-size saloon: rear-wheel drive, double
wishbones, TMeasy tyres, mapped engine, automatic gearbox, 1671 kg.
It is a consistent model, not a copy of a real car, and two of its traits
shape the data:

- its centre of mass is high (about 0.89 m on a 1.6 m track), so it tips
  over at about 0.8 g before its tyres slide: limit-cornering runs end in
  `rollover`, not `spin`;
- every wheel sits at about 1° of toe-out, so each tyre carries a lateral
  force of about 1 kN when driving straight at 20 m/s.

It uses Chrono's TMeasy tyre file for this car, not its Pacejka 2002 file:
that file lacks several sections, and with it Chrono 10 gives different
results from one process to the next (NaN in about half of them), most
likely from coefficients left uninitialised.

Chrono's generic two-axle vehicle was tried as a second reference and left
out: its Fiala tyres chatter at every speed tried, even at 0.25 ms.
