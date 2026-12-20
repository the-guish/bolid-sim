# Reference datasets

What `python -m bolid_refgen generate` writes, and how the runs are driven.

## Layout

```
<out>/
  manifest.json            generator version and commit, catalogue hash, backend,
                           vehicles with their qualification, one entry per run
                           (termination, phases, quality, hashes), skipped runs
  qualification.json       qualification of every vehicle asked for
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

## Qualification

Before any run, `generate` qualifies each vehicle (`python -m bolid_refgen
qualify` does it alone). A vehicle qualifies when, on flat ground:

- separate processes give byte-identical results;
- once settled, its tyre loads add up to its weight (within 2 %);
- a 40 s full-throttle run stays finite, free of tyre-force chatter, and
  under 100 m/s.

A vehicle that fails gets no runs (`skipped` in the manifest, with the
reason). The full-throttle run also gives the top speed: runs whose entry
speed is above 90 % of it are skipped instead of timing out. That top speed
is the one reached within 40 s, so a slow-accelerating vehicle may lose runs
it could reach given longer.

## The vehicles

`refgen/catalogue/vehicles.json` lists Chrono's published two-axle models.
They are consistent models, not copies of the real vehicles they are named
after, and they are reference data only. Measured on Chrono 10.0.0 at the
0.25 ms step:

| Vehicle | Built from | Mass (kg) | Top speed in 40 s (m/s) | Notes |
|---|---|---|---|---|
| `sedan` | JSON | 1671 | 80 | centre of mass about 0.9 m high: tips over at about 0.8 g; about 1° toe-out on every wheel; no aerodynamic drag, hence the top speed |
| `audi` | JSON | 1767 | 53 | |
| `nissan_patrol` | JSON | 2581 | 19 | |
| `g500` | JSON | 2891 | 49 | four-wheel drive |
| `uaz469` | JSON | 2790 | 32 | separate front and rear tyres |
| `uazbus` | JSON | 2790 | 32 | separate front and rear tyres |
| `hmmwv` | JSON | 2573 | 20 | four-wheel drive |
| `feda` | PyChrono class | 6389 | 30 | |
| `duro` | JSON | 5566 | 31 | |
| `gator` | JSON | 906 | 6 | separate front and rear tyres |
| `artcar` | PyChrono class | 6.8 | 14 | 1:10 electric RC car; reports the saloon's wheelbase (measured: 0.465 m); its tyre forces chatter between 1 and 3 m/s, so its data is judged, and trustworthy, from 3 m/s only (`min_speed`) |

All use Chrono's TMeasy tyre files: the saloon's Pacejka 2002 file makes
Chrono 10 give different results from one process to the next.

Left out (`"enabled": false`, with the reason in `disabled_reason`):

| Vehicle | Why |
|---|---|
| `bmw_e90` | tyre-force chatter across its speed range (1.0 % of steps at 0.25 ms, 0.2 % at 0.1 ms) |
| `vw_microbus` | tyre-force chatter across its speed range (3.3 % at 0.25 ms, 0.8 % at 0.1 ms) |
| `man_5t` | reaches 236 m/s at full throttle, and chatters |
| `polaris` | reaches 160 m/s at full throttle |
| `citybus` | dual rear wheels: the backend supports one wheel per side |

Not listed: vehicles with three or more axles (MAN 7t and 10t, MTV, the
truck), tracked vehicles (M113, Marder), and Chrono's generic test vehicles
(their Fiala tyres chatter at every speed).

Wheelbases and tracks in `params.json` are measured from the wheel centres;
Chrono's own figures are kept as `reported_wheelbase` and `reported_track`.

## A full generation

The whole catalogue for the 11 qualified vehicles (generator 0.0.1, Chrono
10.0.0): 319 runs, 176 skipped (entry speed above 90 % of the vehicle's top
speed), 1.5 GB, about 19 hours of computing (5.5 hours on 4 cores).

| Vehicle | Runs | Clean | Not clean |
|---|---:|---:|---|
| `sedan` | 45 | 44 | straight braking at 35 m/s, full braking (locked wheels, spin) |
| `audi` | 45 | 45 | |
| `g500` | 45 | 42 | braking and lifting off in a turn at 15 m/s |
| `uaz469`, `uazbus` | 36 each | 36 each | |
| `duro` | 36 | 36 | |
| `feda` | 36 | 26 | every ramp steer, three of four steady circles, three combined runs: its tyres chatter in hard cornering |
| `nissan_patrol` | 14 | 14 | |
| `hmmwv` | 14 | 14 | |
| `artcar` | 7 | 7 | |
| `gator` | 5 | 5 | |

The slow vehicles (`gator` at 6 m/s, `artcar` at 14 m/s, `nissan_patrol`
and `hmmwv` at about 19 m/s) miss most scenarios, because the catalogue's
entry speeds are those of full-size cars. Three lift-off runs at 26 m/s
(`duro`, `uazbus`, `feda`) end in `runup_timeout`: those vehicles cannot
reach that speed on the 100 m circle.
