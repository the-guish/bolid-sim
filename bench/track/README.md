# track: a real car in place of a simulated one

Fits our engines to recordings of a real racing car on a track, and writes
down the car they arrive at, [viewer/cars/track-car.json](../../viewer/cars/track-car.json).

The recordings are [2014 Targa Sixty-Six](https://purl.stanford.edu/hd122pw0365)
by John C. Kegelman, Lene K. Harbott and J. Christian Gerdes, Stanford Digital
Repository, 2016, under the
[Open Data Commons Attribution License v1.0](https://opendatacommons.org/licenses/by/1-0/):
a mid-engined racing car of the 1960s at Palm Beach International Raceway,
with what its driver did and how it moved, 1,000 times a second. Its terms
forbid identifying the driver.

**The recordings are never committed**, nor anything cut from them. The car's
specs are: `car.json`, what was measured of it, and the fitted file above.

## Use

```bash
cd bench && npm install && npm run build --workspaces --if-present
```

```bash
cd bench && npm run track -- all
```

It does four things, which can also be asked for one at a time (`-- download`,
`-- import`, `-- fit`, `-- specs`):

| Step | What it does | Takes |
|---|---|---|
| `download` | two recordings, 590 MB, to `datasets/track/`, checked against the published hashes | a minute or so |
| `import` | cuts them into 346 stretches of 3 s, as a dataset the bench reads | 10 s |
| `fit` | fits both engines to the first recording, scores them on the second; `--engine`, `--budget`, `--jobs`, `--seed` | about 5 minutes an engine, on 4 cores |
| `specs` | writes the fitted cars to `viewer/cars/track-car.json` | – |

The same `--seed`, `--budget` and `--jobs` give the same car. Behind a proxy,
Node needs `NODE_USE_ENV_PROXY=1` (22.21, 24 or later) to download.

`specs` changes what the viewer's regression test drives, so its baselines
move too. That needs a human's agreement ([AGENTS.md](../../AGENTS.md)); then:

```bash
cd viewer && npm run baseline -- track-car
```

## How close they come

On the recording the fit never saw, starting each 3 s stretch as the real car
was and then given only what its driver did. RMS errors:

| Driving | Engine | NRMSE | RMS error |
|---|---|---:|---|
| accelerating and braking, straight | bolid-sim | 0.22 | speed 0.4 m/s, pitch 0.2° |
|  | bolid-sim-lite | 0.23 | speed 0.4 m/s, pitch 0.2° |
| cornering | bolid-sim | 0.21 | speed 0.5 m/s, turn rate 1.9°/s, sideways 0.10 g, sideslip 0.4°, roll 0.3° |
|  | bolid-sim-lite | 0.19 | speed 0.5 m/s, turn rate 1.8°/s, sideways 0.08 g, sideslip 0.4°, roll 0.3° |
| braking into a turn | bolid-sim | 0.17 | speed 0.5 m/s, turn rate 1.9°/s, sideways 0.09 g, sideslip 0.4°, roll 0.2°, pitch 0.2° |
|  | bolid-sim-lite | 0.15 | speed 0.5 m/s, turn rate 1.7°/s, sideways 0.07 g, sideslip 0.3°, roll 0.2°, pitch 0.2° |

NRMSE is the bench's yardstick: 1 is as good as supposing that nothing changes
for 3 s, 0 is perfect. The recording fitted on scores about the same
(0.16 to 0.26), so the cars are not fitted to its accidents.

- **Speed while braking is not a prediction.** The brake reading is almost on
  or off (near its top it goes with anything from 0.4 to 0.75 g), so how hard
  the brakes work is taken from how hard the real car slowed. What those
  stretches do test is how the car pitches, turns and holds the road
  meanwhile.
- **How much grip the rear tyres have is not known.** The car understeers:
  its front tyres give up first, and the recordings never ask the rear ones
  for all they have. The fit's rear grip (`tyre.mu_y`) is enough, not right.
  Do not trust either car in a slide.
- Everything is fitted together, so one wrong number can hide behind another.
  The two engines arrive at different cars that drive alike.

## From a recording to a run

The bench's world is flat and its references are exact. A track is neither:

- **Which stretches.** Above 10 m/s, with every signal there, GPS speed good
  to 5 cm/s and heading to 0.5°. They are sorted by what the car does:
  accelerating, braking, cornering, braking into a turn (`protocol.json`, the
  same for every engine).
- **Accelerations** come from the change of speed, not from the
  accelerometers, which also feel gravity on a slope.
- **Roll and pitch** come from the suspension, not from the body's angle to
  the horizon. In corners the body leans about 1.3° per g to the horizon and
  the suspension says 2.8°: the corners are probably banked. The bank itself
  is ignored, so the fitted grip has its help in it.
- **The gear** is not recorded: it is the one that engine speed and road speed
  agree with, and the clutch is open above 40 % of its pedal.
- **Wheel speeds** are not recorded either: a stretch starts with every wheel
  rolling without slip.
- **Steering** is the steering wheel's angle, full at 360°, with what it reads
  when going straight taken out.

## What was guessed

Measured: the mass and how the wheels share it, the wheelbase, the tracks,
the wheels' circumference, the gears and the steering's ratio (`car.json`).
No published values were found for the rest. `src/car.mjs` guesses it, and the fit moves these,
next to each engine's own parameters (`../shared/src/unknowns.mjs`):

| Guess | Starts at | bolid-sim | bolid-sim-lite |
|---|---|---:|---:|
| height of the centre of mass | 0.42 m | 0.37 m | 0.45 m |
| inertia in turning and pitching | mass × a × b = 1,397 kg m² | × 0.93 | × 1.01 |
| full torque below 5,500 rpm | 250 N·m at 3,000 | × 1.24 | × 1.13 |
| full torque above it | 290 N·m at 7,000 | × 1.03 | × 0.80 |
| throttle knee: how early in the pedal the torque comes | 0.15 | 0.28 | 0.37 |

The height and the inertia are weakly held by the recordings. Engine torque
starts from the published 295 N·m at 5,500 rpm. The size of the wheels' own
inertia, how the body resists rolling, and an open differential are assumed
and, but for what an engine tunes itself, stay so.
