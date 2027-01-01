# viewer: textbook problems, drawn

Thirteen mechanics problems with a published answer, eight of bodies and
five of cars, run by bolid-sim or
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
| `transfer`, weight on the front wheels | mass × deceleration × height / wheelbase moves forward | right, within 1 % |
| `circle`, slow turn | front wheels on a circle of wheelbase / sin(angle) | right, within 0.2 % |
| `critical`, too fast to go straight | unstable above V² = 2k(a + b)²/(M(a − b)) | right 5 % either side of it |
| `tip`, tipping over | inner wheels lift at half the track over the height, in g | 3 % sooner; a car on springs goes a little sooner |

Piles of blocks slide, though they should not move at all. The viewer
counts a tower as fallen once its top block is 10 cm from where it was put,
which is long before it comes down. At 240 steps a second, over the 320 s
it runs:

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

The cars are plain ones whose tyres do what the formulas take for granted
(`src/cars.mjs`). They say whether the engines solve their own model, not
whether a car behaves like a real one: that is what the bench is for, against
Chrono's cars. Two things they get wrong at larger steps:

- **Brakes are weak.** Short of locking the wheels, a car slows by 2 % less
  than its brake torque gives at 240 steps a second, 4 % at 120 and 8 % at
  60. At 4000 it is right. `transfer` does not show it: it takes the
  deceleration as the engine has it.
- **A stopped car creeps at 60 steps a second**, at 6 cm/s in `stop` on the
  dry road with the brakes full on. At 120 it stands still.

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

## The files

- `src/scenarios.mjs`, `src/cars.mjs`: the problems. Each puts its bodies on a stage and
  measures them. No drawing, so the tests run them in Node.
- `src/manoeuvres.mjs`, `baseline.mjs`, `baselines/`: the regression test for
  cars, what records it, and what it is held to.
- `src/stage.mjs`: a world, through `../js/bolid.mjs`, and what stands in it.
- `src/draw.mjs`, `src/main.mjs`, `index.html`: the page.
- `serve.mjs`: serves the page, the baselines and the two `.wasm` files,
  nothing else.
- `Dockerfile`, `compose.yaml`: the same in a container, for
  `../scripts/viewer.sh`.

To add a problem, add it to `GROUPS`, or to `CARS` if it is a car's, with the
link its answer comes from, and a line to the tests for each thing the
engines get right. What they get wrong is written down above.

## Tests

```bash
cd viewer && npm test
```

GitHub runs them on every pull request, and on `main` and the release
branches (`.github/workflows/viewer.yml`).
