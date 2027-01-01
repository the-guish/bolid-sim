# To do: take the car checkpoints from Chrono

**Status: not started.** For a session with a few hours of computing time.

`viewer/baselines/<engine>.json` holds where each engine's default car was
every half second of nine standard manoeuvres, and `npm test` in `viewer/`
fails when a car strays from them by more than the limits in the file. They
are the engine's own past: the test says that cars still drive as they did,
not that this is right. This is the plan to replace them with checkpoints
from Project Chrono, so that the same test also says how far from the
reference each engine is.

## What to end up with

- One text file per reference vehicle, 15 to 25 KB (an estimate), committed.
  Start with one vehicle (`audi`: all 45 of its runs are clean) and look at
  the size and the limits before adding others.
- For each manoeuvre, taken from a run the fit never saw (the bench's
  held-out runs, `splitRuns` in `bench/shared/src/fit.mjs`):
  - the state the car starts from, as `stateFromRow` gives it
    (`bench/shared/src/kinematics.mjs`);
  - the inputs Chrono applied. Where they are a function of time alone, that
    function; where a driver followed a path or held a speed, samples often
    enough to replay (a few hundred numbers);
  - Chrono's own checkpoints: position, heading, speed and turn rate.
- For each engine, its fitted parameters for that vehicle, and its limits.
- The same test and the same gates in the viewer, now Chrono's.

## How

1. Generate the vehicle's dataset (README.md, "refgen"): one to three and a
   half hours on one core, less with `--jobs 4`. It stays out of git.
2. Fit both engines to it (bench/README.md): 5 to 20 minutes each.
3. Write a bench command that makes the text file from the dataset and the
   two results, so that refitting and refreshing it is one step. It belongs
   in `bench/shared/`, which names no engine.
4. Make `viewer/src/manoeuvres.mjs` read that file, and keep
   `npm run baseline` only if the engines' own baselines are kept too.

## Decide while doing it

- **Limits.** The engines do not match Chrono (see the scores in
  bench/README.md), so a limit drawn tightly around Chrono fails from the
  first day. Set each engine's limit to its error when the file is made plus
  a margin, and keep Chrono's value next to it: the test then means "no
  further from Chrono than before", and the real error can be read. Never
  widen a limit without saying why in the commit.
- **Length.** Errors add up over an open-loop replay. Keep each stretch to
  the 2 to 3 seconds the bench uses, or the limits end up too wide to catch
  anything; `NOTICED` in `viewer/test/baseline.test.mjs` is the check on
  that, and should be kept.
- **The engines' own baselines.** They catch small changes that limits
  around Chrono will miss. Keeping both costs 6 KB an engine.

## Rules this touches

- AGENTS.md says datasets and bench results are never committed. These files
  are made from both, so the rule needs an exception for them, agreed with
  the owner first.
- Chrono's data is BSD-3-Clause: put its notice
  (`refgen/licenses/chrono-LICENSE.txt`) next to the files.
- Some of Chrono's vehicles are named after real makes, and the viewer would
  show the names. Agree on neutral labels or on showing them.
