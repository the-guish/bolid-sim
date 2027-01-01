# Desirable: comparisons with other people's data

**Status: none started.** The viewer checks the engines against textbook
answers, and the bench against Project Chrono. These three would add other
engines, a real car and flight. They are in order of what they would teach
us about cars.

| Source | What it is | Licence | Ready to start? |
|---|---|---|---|
| [Stanford, 1965 Ferrari 250 LM](#a-real-car-stanfords-ferrari-250-lm) | a real car, measured on a track | ODC-By 1.0 (open, attribution) | yes, as a fit-then-predict comparison; no engine change needed |
| [SimBenchmark](#other-engines-simbenchmark) | physics engines compared on simple scenes | none stated | yes, by writing the scenes ourselves |
| [NASA check cases](#flight-nasa-check-cases) | flight simulators compared with each other | none stated | the tumbling brick yes; the aircraft no |

## A real car: Stanford's Ferrari 250 LM

[2014 Targa Sixty-Six](https://purl.stanford.edu/hd122pw0365), Stanford
Digital Repository: Kegelman, Harbott and Gerdes, 2016. Nine recordings of a
1965 Ferrari 250 LM raced at Palm Beach International Raceway on 21 and 22
February 2014. CSV files of 170 to 467 MB, 1,000 rows a second, free to
download without an account.

### What the files hold

Looked at in January 2027: five recordings read whole, the other four
sampled in 19 places each.

- **Controls:** steering wheel angle, throttle, brake, clutch, engine speed.
- **Motion:** position (GPS, about 5 to 10 cm), speed forwards and sideways,
  acceleration, heading, roll, pitch, turn rate, suspension movement at each
  wheel. Heading and turn rate agree with each other (slope 1.00), and
  sideways acceleration agrees with the one worked out from speed and turn
  rate within 0.3 m/s² RMS.
- **The car** (`250lm.csv`): wheelbase 2.40 m, tracks 1.35 m, 982 kg with the
  load on each wheel, centre of mass 1.33 m behind the front axle, wheel
  circumferences, gear and final drive ratios, suspension motion ratios, and
  road-wheel angle against steering wheel angle.
- **The track is nearly flat**: slopes within about 1.2 %.

Not every recording is complete:

| Recording | Usable | Why |
|---|---|---|
| `20140222_01_01`, `20140222_02_01` | **yes** | everything recorded; 34 km, 367 separate 3 s stretches above 10 m/s, up to 61 m/s and about 1.1 g |
| `20140221_01_01` | yes, little in it | everything recorded, but a slower run |
| `20140221_01_02` | partly | no rear left suspension |
| `20140221_03_02`, `20140221_03_03` | partly | no clutch |
| `20140221_02_01`, `20140221_03_01`, `20140221_04_01` | cornering and throttle only | no brake, no clutch (the first also lacks the rear left suspension) |

### What is missing, and where it can come from

The files do not hold these, and no published value was found for the car as
raced. Each has to be fitted, as the bench already does for Chrono's cars:

| Missing | Evidence in the recordings |
|---|---|
| Engine torque curve | good: 54 s of full throttle on straights, 3rd to 5th gear, 5,000 to 7,500 rpm; published peak about 295 N·m at 5,500 rpm, though sources differ |
| Brake force against pedal | fair: 97 s of braking on straights, up to 0.8 g. The pedal reading is a share of its sensor's range, tops out at 100, and is not proportional to the braking: it needs a curve |
| Tyre grip and stiffness | good up to the limit: the car understeers by 0.6° at 4 m/s² and about 3° at 10 m/s² |
| Springs and anti-roll bars | fair: suspension movement, and about 1.3° of roll per g (body and road together) |
| Drag | fair, mixed with engine torque: the same rpm in different gears separates them |
| Height of the centre of mass, yaw inertia | weak: guess (yaw inertia about mass × a × b = 1,400 kg m²) and let the fit move it within bounds |
| Differential, wheel speeds, tyre model and pressures | none: assume, and say so |

So the question it answers is **"fitted on one recording, how well does the
engine predict another?"**, not "does the engine predict this car from its
specifications?". The fit can hide a wrong guess in one number behind
another, so the scores are to be read on the recording never fitted.

### What to build

Neither engine needs changing: both already take a gear and an open clutch
from outside (`setGear`, `setDeclutched` in `js/bolid.mjs`). The bench does:

1. **An importer**: download, average to 200 Hz, convert to the dataset's
   units and columns (docs/datasets.md). Heading is counted from north,
   anticlockwise; a positive steering wheel angle turns left, as here. The
   gear is not recorded: take it from engine speed over road speed, which is
   within 1 % of the published ratio in 3rd, 2 % in 4th and 4 % in 5th, far
   less than the 20 % or more between gears. Wheel speeds at the start of a
   stretch: road speed, assuming no slip.
2. **A vehicle description from `250lm.csv`.** `describeVehicle` measures
   wheel forces and torque from Chrono's runs, which a real car does not
   have: the description needs a second way in.
3. **Gear and clutch in the replay.** The bench's cars take steering,
   throttle and braking, and shift by themselves; here the driver shifts.
   This changes the contract for every engine: one without a clutch pedal
   (Jolt, Rapier) needs a fallback, the same protocol still holding for all.
4. **Parameters for the engine torque and brake curves**, which the bench
   takes as given today.
5. **Windows and scores**: 3 s stretches compared on speed, turn rate,
   sideways acceleration and sideslip. Fit on `20140222_01_01`, score on
   `20140222_02_01`. Leave out stretches where the accuracy columns are poor.

Differences that are not the engine's fault set a floor on the error: bumps,
kerbs, banking, tyres warming up, fuel burning off, other cars' air. Measure
it first, for example from how much laps with the same controls differ.

### To agree with the owner first

- **Licence.** ODC-By 1.0 is open but is not on AGENTS.md's list (MIT, BSD,
  Apache-2.0, zlib). Using the recordings without committing them fits the
  rule on datasets. Committing anything made from them (checkpoints, a
  fitted car) needs an exception, and the attribution next to the file.
- **The name.** AGENTS.md allows real makes as reference data for Chrono's
  vehicles only. Agree on showing this one's, or on a neutral label.
- **The driver** is "Participant 3": the terms forbid identifying them.

## Other engines: SimBenchmark

[SimBenchmark](https://leggedrobotics.github.io/SimBenchmark) compares RaiSim,
Bullet, ODE, MuJoCo and DART. **It was made by RaiSim's developers**, and says
so: read its ranking with that in mind, and use its scenes more than its
results.

- **[Rolling](https://leggedrobotics.github.io/SimBenchmark/rolling/index.html):**
  a 10 kg box on the ground with 25 balls of 1 kg on top, pushed with 150 N;
  friction 0.8 between balls and box, 0.4 between box and ground. Scored by
  speed against the exact answer, which makes it the more useful of the two.
- **[Bouncing](https://leggedrobotics.github.io/SimBenchmark/bouncing/index.html):**
  a 7 × 7 grid of 10 kg balls dropped without friction or loss. Scored by the
  energy kept, not by an exact path. Both engines are already known to gain
  energy in lossless bounces.

The pages leave out sizes, drop height and duration, and its repository
states no licence: take the missing numbers from its code if needed, but
write our scenes from scratch and copy none of it. It fits the viewer, as
body problems.

## Flight: NASA check cases

[NASA's flight simulation check cases](https://nescacademy.nasa.gov/flightsim/2015)
run from a dropped sphere and a tumbling brick to an F-16 and a two-stage
rocket. They are **simulated, not measured**: several simulators ran the same
case, and how closely they agree is the reference. The results are CSV files
in US units, one per simulator. No licence is stated on the page.

- **Start with the tumbling brick** (case 2, no air). The Earth is round in
  these cases, so the fall is not comparable with ours, but the brick's own
  rotation rates are: no force turns it. It would put NASA's numbers next to
  the viewer's tumbling problem.
- **With air** (case 3) the forces have to be computed outside and applied
  (`addForce`): the engines have no air for bodies.
- **The F-16** is out of reach without an aerodynamics model and a round
  Earth, neither of which a car engine needs.
