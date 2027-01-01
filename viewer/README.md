# viewer: textbook problems, drawn

Fourteen mechanics problems with a published answer, eight of bodies and six
of cars, run by bolid-sim or
bolid-sim-lite in a browser. Each shows the answer, what the engine gets,
and a link to the source.

With Docker, and nothing else installed:

```bash
scripts/viewer.sh
```

It prints the address when the page is ready; `scripts/viewer.sh down` stops
it.

Or with Node 20 or later and Rust with its `wasm32-unknown-unknown` target:

```bash
cd viewer && npm start
```

Either builds both engines' WebAssembly and serves the page at
http://localhost:8123 (`PORT` changes it), to this computer only.

Change the engine, its steps per second and the problem's own numbers, slow
it down, or go one step at a time. Drag the picture to look from elsewhere.

## The problems

What both engines do at 240 steps a second:

| Problem | Published answer | The engines |
|---|---|---|
| `logs`, three stacked logs | stand if friction is at least 2 − √3 between logs and a third of that on the floor | right on both sides of both limits |
| `pi`, counting π | 3, 31 and 314 collisions for mass ratios 1, 100 and 10 000 | 3 and 31; **58** instead of 314 (right from 1000 steps a second) |
| `tower`, leaning tower of blocks | stands up to an overhang of 1/2 + 1/4 + 1/6… of a block | **its blocks slide**, and it comes down at 97 % of that; see below |
| `turntable`, a ball on a turntable | circles at 2/7 of the table's rate | right |
| `dome`, a ball coming off a fixed ball | leaves at cos θ = 10/17 rolling, 2/3 sliding | right, within 0.2° |
| `cue`, a billiard ball with spin | ends at 5/7 of its velocity and 2/7 of its spin's | right |
| `cannon`, a small ball on a big one | leaves at 2.64 times its landing speed | right with 5 cm between them; **1.0** with 1 mm |
| `flip`, the flipping box | Euler's equations | right for 5 s; **lost** by 20 s (right from 1000 steps a second) |
| `stop`, emergency stop | v²/(2μg) | right, within 0.3 % |
| `brakes`, steady braking | brake force / (mass + the wheels' own I/r²) | **3 % weak** |
| `transfer`, weight on the front wheels | mass × deceleration × height / wheelbase moves forward | right, within 1 % |
| `circle`, slow turn | front wheels on a circle of wheelbase / sin(angle) | right, within 0.2 % |
| `critical`, too fast to go straight | unstable above V² = 2k(a + b)²/(M(a − b)) | right 5 % either side of it |
| `tip`, tipping over | inner wheels lift at half the track over the height, in g | 3 % sooner; a car on springs goes a little sooner |

What is wrong is listed under [Known issues](#known-issues-to-solve).

The cars are plain ones whose tyres do what the formulas take for granted
(`src/cars.mjs`). They say whether the engines solve their own model, not
whether a car behaves like a real one: that is what the bench is for, against
Chrono's cars.

## Known issues, to solve

What the engines are known to get wrong. Each has tests that fail until it
is solved, on purpose, in `test/known-issues.mjs`:

```bash
cd viewer && npm run known-issues
```

They are kept out of `npm test`, so that a failure there is always new. On
GitHub they are the check **Known issues to solve**, which is red until the
last of them is solved; **Engine checks** is the one that must be green.
Both engines have all five, by the same amounts.

| Issue | Should be | Is, at 240 steps a second | Smaller steps |
|---|---|---|---|
| **Piles of blocks slide** | stay put | see below | slower, never still |
| **Collisions close together are lost** | 314 collisions; 2.64 times the landing speed | 58; 1.00 | 314 from 1000; the 1 mm gap needs about 20 000 |
| **Long tumbling drifts** | as Euler's equations | 141° off after 20 s (right for 5 s) | right from 1000 |
| **Brakes are weak**, short of locking | 6.30 m/s² | 6.11 (and 5.59 at 60) | 6.29 at 2000 |
| **A stopped car creeps** | stand still | stands still; at 60 steps a second, 6 cm/s with the brakes full on | |

None of them has been looked into: what they share is that smaller steps
help, which points at the step and the contact solver rather than at a wrong
formula. A solved case becomes a normal test.

### Piles of blocks

The viewer counts a tower as fallen once its top block is 10 cm from where it
was put, which is long before it comes down. At 240 steps a second, over the
320 s it runs:

| Blocks | Overhang, of the limit | Counted as fallen | Comes down |
|---:|---|---:|---:|
| 3 | none, straight up | 113 s | – |
| 3 | 80 % | 37 s | 266 s |
| 3 | 90 % | 31 s | 269 s |
| 3 | 97 % | 0.9 s | 1.0 s |
| 5 | none, straight up | 30 s | – |
| 5 | 80 % | 9 s | 302 s |
| 5 | 90 % | 7 s | 250 s |
| 5 | 97 % | 0.5 s | 0.6 s |

Smaller steps slow the sliding. At 2000 a second the top block moves 6 to
69 mm in 40 s, and at 97 % the towers still come down, within 3 s.

## The regression test for cars

**Standard manoeuvres** drives each engine's default car through nine of
them (full throttle, braking, a step of steering, a sine with dwell...) and
holds it to checkpoints every half second, in `baselines/<engine>.json`. The
page draws them as gates.

The checkpoints are the engine's own, from when they were recorded. They say
that cars still drive as they did, **not that this is right**;
[docs/chrono-checkpoints.md](../docs/chrono-checkpoints.md) is the plan to
take them from Chrono.

The limits, at 240 steps a second: 1 % of the distance driven (at least
0.1 m), 0.5° of heading, 0.2 m/s and 0.5°/s of turn. They notice 2 % less
grip, 2 % more mass or 2 % weaker brakes; 5 % less cornering stiffness slips
through.

When a change to an engine is meant to change how cars drive, and a human has
agreed to it (mandatory: [AGENTS.md](../AGENTS.md)):

```bash
cd viewer && npm run baseline
```

It says how far each manoeuvre moved. Commit the files with the change.

### The track car

**Track car** does the same with a real car's fitted specs,
`cars/track-car.json`: a mid-engined racing car of the 1960s, 982 kg, fitted
for each engine to recordings of it on a track
([bench/track](../bench/track/README.md)). None of the recorded driving is
here: what it does is written for this test.

| Driving | What it freezes |
|---|---|
| `through_the_gears` | engine, gears, clutch and drag: full throttle from 22 m/s, 2nd to 5th |
| `braking_into_a_turn` | brakes, downshifts and the weight moving forward as the car starts to turn, from 55 m/s |
| `at_the_limit` | grip: steering a little more every second at 25 m/s until the tyres give no more |
| `left_right` | how quickly it changes direction at 30 m/s |

Its checkpoints are in `baselines/track-car/`, with the limits above. They are
the engines' own past, too: **how close the car is to the real one** is in
`bench/track/README.md`. To record only these:

```bash
cd viewer && npm run baseline -- track-car
```

## The files

- `src/scenarios.mjs`, `src/cars.mjs`: the problems. Each puts its bodies
  on a stage and measures them. No drawing, so the tests run them in Node.
- `src/manoeuvres.mjs`, `baseline.mjs`, `baselines/`: the regression test for
  cars, what records it, and what it is held to.
- `src/track-car.mjs`, `cars/track-car.json`: the same for the track car, and
  its specs.
- `src/stage.mjs`: a world, through `../js/bolid.mjs`, and what stands in it.
- `src/draw.mjs`, `src/main.mjs`, `index.html`: the page.
- `test/known-issues.mjs`, `test/github-summary.mjs`: the tests that fail until
  an issue is solved, and what writes the tables GitHub shows.
- `serve.mjs`: serves the page, the baselines, the track car and the two `.wasm` files,
  nothing else.
- `Dockerfile`, `compose.yaml`: the same in a container, for
  `../scripts/viewer.sh`.

To add a problem, add it to `GROUPS`, or to `CARS` if it is a car's, with the
link its answer comes from, and a line to the tests for each thing the
engines get right. What they get wrong goes in the known issues, with a test.

## Tests

```bash
cd viewer && npm test
```

GitHub runs them, and the known issues, on every pull request and on `main`
and the release branches (`.github/workflows/viewer.yml`). Each check writes a
table of its results on the run's page.
