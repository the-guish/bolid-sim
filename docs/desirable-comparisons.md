# Comparisons with other people's data

The viewer checks the engines against textbook answers, and the bench against
Project Chrono. Of the three below, the real car is done; the other two would
add other engines and flight, and are **not started**.

| Source | What it is | Licence | State |
|---|---|---|---|
| [Stanford's track recordings](#a-real-car-stanfords-track-recordings) | a real racing car, measured on a track | ODC-By 1.0 (open, attribution) | **done**: [bench/track](../bench/track/README.md) |
| [SimBenchmark](#other-engines-simbenchmark) | physics engines compared on simple scenes | none stated | to do, by writing the scenes ourselves |
| [NASA check cases](#flight-nasa-check-cases) | flight simulators compared with each other | none stated | to do: the tumbling brick yes, the aircraft no |

## A real car: Stanford's track recordings

[2014 Targa Sixty-Six](https://purl.stanford.edu/hd122pw0365), Stanford
Digital Repository: Kegelman, Harbott and Gerdes, 2016. Nine recordings of a
mid-engined racing car of the 1960s at Palm Beach International Raceway on 21
and 22 February 2014, 1,000 rows a second.

Both our engines are fitted to one of them and scored on another. How, what
was guessed and how close they come: [bench/track](../bench/track/README.md).
The specs are committed; the recordings are not.

Only the two recordings of the second day hold every signal. The others, if
more are wanted:

| Recording | What it lacks |
|---|---|
| `20140221_01_01` | nothing, but it is a slower run |
| `20140221_01_02` | rear left suspension |
| `20140221_03_02`, `20140221_03_03` | clutch |
| `20140221_02_01`, `20140221_03_01`, `20140221_04_01` | brake and clutch (the first also rear left suspension) |

Still to do with it:

- **Commit some of the driving**, to hold the engines to the real car itself
  in the viewer. Today's test there holds them to their own past. It needs
  the owner's agreement: only the car's specs were agreed.
- **Measure the floor**: how much two laps with the same controls differ is
  how close any engine could come.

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
