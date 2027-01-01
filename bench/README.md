# bench: fitting existing engines to the reference data

The bench tunes an existing physics engine's car to each reference vehicle
of a refgen dataset (see `../docs/datasets.md`), then scores every fitted
car on the same metrics, so engines can be compared with each other and,
later, with bolid-sim's own engine.

```
bench/
  package.json        npm workspaces: shared and every engine
  shared/             engine-independent tooling (@bolid-bench/shared)
    src/protocol.json   the stages, windows, channels and summaries every engine is held to
    src/cli.mjs         fit, report, describe, engines
  engines/
    jolt/             Jolt Physics, through JoltPhysics.js (@bolid-bench/jolt)
    rapier/           Rapier, through its deterministic WebAssembly build (@bolid-bench/rapier)
    bolid-sim/        this repository's engine (crates/bolid-sim), as WebAssembly, any feature set
    bolid-sim-lite/   this repository's small engine (crates/bolid-sim-lite), as WebAssembly
                      (both through ../js/bolid.mjs, the engines' JavaScript interface)
    <next>/           one folder per engine, nothing engine-specific anywhere else
  track/              a real car's recordings in place of a dataset (track/README.md)
  results/            written by `fit` (ignored by git)
```

Requires Node 20 or later.

```bash
cd bench && npm install
npm test
npm run bench -- fit --engine jolt --dataset ../datasets/<name> --jobs 4
npm run bench -- report
```

With the default budget a vehicle takes 5 to 20 minutes with 4 worker
threads (`--jobs`), depending on how many runs it has.

`fit` writes `results/<engine>/<vehicle>.json` (the measured description,
every parameter with its fitted value, the fitting history and the scores)
and refreshes `results/report.md` and `results/report.json`. Options:
`--vehicle a,b` (default: every vehicle in the dataset), `--budget`
(evaluations per vehicle, default 2000), `--seed`, `--out`.

## How a car is fitted

1. **Description.** `shared/src/describe.mjs` measures, from the dataset,
   what every engine takes as given: mass, inertia, centre of mass, wheel
   positions, toe, rolling radius, the steering gain of each wheel (road-wheel
   angle per unit of input), the driven wheels and the front/rear torque
   split, the overall ratio of each gear, the shift speeds, the full-throttle
   torque curve, the brake torque per wheel, the rolling resistance of the
   free-rolling wheels and the coasting resistance. A gear held too briefly
   to measure gets the geometric mean of its neighbours' ratios.
2. **Parameters.** The engine adapter maps the description onto its own
   car and lists the parameters it cannot take as given (springs, dampers,
   tyre friction curves, anti-roll bars...), each with a starting value,
   bounds and the stages that may move it.
3. **Replay.** The recorded inputs are replayed open loop in windows. Each
   window starts the engine from the recorded state at its first row
   (pose, velocities, wheel spin, gear, engine speed) and feeds it the
   inputs the reference applied, averaged over each engine step. Short
   windows (2–3 s) keep open-loop drift out of the comparison; the straight
   runs are replayed whole or in long windows.
4. **Loss.** For each window and channel, the RMS error divided by a
   yardstick: the RMS of how far that channel moves from its value at the
   start of the window, over all the scenario's windows (`loss.mjs`, with a
   floor per channel, and at least 10 % of the channel's typical level in
   the scenario, for channels that hardly move within a window). So a
   normalised error of 1.0 is about what an engine gets by just keeping the
   state it was started in, and 0 is a perfect match.
   Each sample's normalised error is clipped at 10, so a blown-up window
   counts as very bad, not infinite. Samples below the vehicle's minimum
   speed are left out. A window's loss is the mean over its channels of the
   mean squared normalised error; a scenario's loss is the mean over its
   windows; a stage's loss is the geometric mean over its scenarios, so each
   scenario counts by how much it improves, whatever the size of its errors.
5. **Stages.** CMA-ES (`cmaes.mjs`, seeded) on the unit box, stage by stage:
   longitudinal, steady cornering, transients. Each stage moves only its own
   parameters but is judged on itself and every stage before it (geometric
   mean of their losses), so a later stage cannot undo an earlier one
   through the parameters they share. Then a joint pass over every
   parameter on the geometric mean of the stage losses, as a local
   refinement (a smaller starting step) from where the stages ended
   (`protocol.json`).
6. **Scores.** The middle run of every scenario (by run id) is never fitted:
   the scores are on those runs. The `combined` stage (braking and lifting
   off in a turn) is never fitted at all. A vehicle's score is the geometric
   mean of its stages' NRMSE (square root of the stage loss); an engine's
   global score is the median over the vehicles scored on every stage
   (slow vehicles miss the scenarios whose entry speeds they cannot reach,
   and runs that are not numerically clean are left out, so some vehicles
   lack a stage). Each scenario also has a plain
   summary (stopping distance, peak lateral acceleration, final yaw rate...)
   reported as a relative error.

The protocol is the same for every engine: change `protocol.json`, never
an engine's copy of it.

## Adding an engine

Make `engines/<name>/` a workspace package named `@bolid-bench/<name>`
whose default export is:

```js
export default {
  name: 'jolt',
  version: '1.1.2',
  description: 'one line, shown in the report',
  init: async () => {},                  // load the engine (WebAssembly etc.)
  parameterSpace: (desc) => [            // what the bench may tune
    { name, init, min, max, log, stages: ['longitudinal', 'steady', 'transient'] },
  ],
  createCar: async (desc, values, { dt }) => car,
};
```

and a car with:

| Method | Does |
|---|---|
| `reset(state)` | put the car in a recorded state: `pos` (centre of mass, world, z up, ground at z = 0), `quat` [x, y, z, w] of the reference vehicle frame, `vel` and `angVel` (world), `wheelOmega` (fl, fr, rl, rr), `gear`, `engineRPM` |
| `step(steering, throttle, braking)` | advance one fixed step `dt`; inputs as in the dataset (steering in [-1, 1], positive left) |
| `sample(out)` | fill `out` (`shared/src/kinematics.mjs` `newSample`) with the state in the same terms, plus `wheelSteer`, `wheelFz`, `wheelTravel` |
| `dispose()` | free the car |
| `gear(gear, open)` | optional: the gear a driver has selected and whether the clutch is open, in place of the automatic gearbox. Called before each step for a car whose driver shifts (`desc.manual`); an engine without it goes on shifting by itself |

An engine whose car is a list of numbers can also export `configEntries(desc,
values)`, which returns them as `[name, index, value]`: that is what lets a
fitted car be written down and driven outside the bench (`track/src/specs.mjs`).

The body frame must be the dataset's reference vehicle frame (x forward,
y left, z up) with its origin at the centre of mass; `kinematics.mjs`
turns samples into the dataset's channels. Engines that are not JavaScript
need a JavaScript or WebAssembly build, or a thin adapter that runs them
in another process. An engine must be deterministic: the same parameters
must give the same results (each engine's `test/` checks it).

Only engines under a permissive licence (MIT, BSD, Apache-2.0, zlib) may be
added as dependencies; see `../AGENTS.md`.

## Engines

| Engine | Folder | Notes |
|---|---|---|
| Jolt Physics | [engines/jolt](engines/jolt/README.md) | JoltPhysics.js (WebAssembly), MIT |
| Rapier | [engines/rapier](engines/rapier/README.md) | rapier3d deterministic build (WebAssembly), Apache-2.0; ray-cast vehicle with a drivetrain written in the adapter |
| bolid-sim | [engines/bolid-sim](engines/bolid-sim/README.md) | this repository's engine, `crates/bolid-sim` (WebAssembly), MIT; fits any set of its feature switches |
| bolid-sim-lite | [engines/bolid-sim-lite](engines/bolid-sim-lite/README.md) | this repository's small engine, `crates/bolid-sim-lite` (WebAssembly), MIT |

Results with the default protocol, budget 3000, seed 1, on the full
generation's 11 vehicles (held-out runs; lower is better):

| Engine | Global score | longitudinal | steady | transient | combined |
|---|---:|---:|---:|---:|---:|
| Jolt | 0.516 | 0.334 | 1.073 | 0.355 | 0.931 |
| Rapier | 0.498 | 0.258 | 1.288 | 0.229 | 0.824 |
| bolid-sim-lite | 0.365 | 0.282 | 0.747 | 0.185 | 0.797 |
| bolid-sim (default features) | **0.317** | 0.261 | **0.610** | **0.171** | **0.667** |

Global score: median over the 6 vehicles scored on every stage; stage
columns: median over the vehicles scored on that stage.
