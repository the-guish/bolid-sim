# bolid-sim

A car physics engine, fitted against reference simulations.

Version 0.0.1 holds the first part: **refgen**, a tool that drives reference
vehicles through standard handling manoeuvres in
[Project Chrono](https://projectchrono.org) (an engineering multibody
simulator) and writes the results as datasets. The engine will be fitted to
reproduce these datasets.

## refgen

The tool:

- runs every scenario of a catalogue (straight-line, braking, steady
  cornering, steering steps and sweeps, lane changes…; see
  [`refgen/catalogue/scenarios.json`](refgen/catalogue/scenarios.json));
- for each run, records every channel (pose, velocities, accelerations,
  engine, and per wheel: steering angle, spin, slip, forces, suspension) at
  200 Hz, and the inputs actually applied at every simulation step;
- copies the vehicle's data files and measured static parameters (mass,
  inertia, centre of mass, geometry, static loads) next to the runs;
- first qualifies every vehicle: identical results across processes, tyre
  loads that carry its weight, no numerical chatter, a plausible top speed.

It uses Chrono's published two-axle vehicles; 11 of the 16 qualify (see
[docs/datasets.md](docs/datasets.md#the-vehicles)).

Datasets are generated, not committed. What a dataset contains, column by
column: [docs/datasets.md](docs/datasets.md).

### Install

PyChrono comes from the `projectchrono` conda channel. The package called
`pychrono` on PyPI is an unrelated library.

```bash
micromamba create -f refgen/environment.yml
```

```bash
micromamba activate bolid-refgen
```

### Use

```bash
cd refgen && python -m bolid_refgen list --runs
```

```bash
cd refgen && python -m bolid_refgen generate --out ../datasets/reference
```

`--only <scenario or run id>` and `--vehicle <id>` (both repeatable) select
part of the catalogue; `--jobs N` simulates N runs in parallel; `--resume`
keeps the runs an interrupted generation already finished. Each
vehicle's full catalogue (up to 45 runs) takes about an hour of computing on
one desktop core.

`python -m bolid_refgen qualify` checks which vehicles are fit to make
datasets with (`generate` does it first, for the vehicles it runs).

### Test

```bash
cd refgen && python -m pytest -q
```

The tests that run Chrono are skipped when PyChrono is not installed.

## Licence

MIT, see [LICENSE](LICENSE). Generated datasets include copies of Project
Chrono's vehicle data files, which stay under Chrono's BSD-3-Clause licence
([refgen/licenses/chrono-LICENSE.txt](refgen/licenses/chrono-LICENSE.txt)).
