# bolid-sim

A car physics engine, fitted against reference simulations.

Version 0.0.1 holds the groundwork:

- **refgen**, a tool that drives reference vehicles through standard
  handling manoeuvres in [Project Chrono](https://projectchrono.org) (an
  engineering multibody simulator) and writes the results as datasets. The
  engine will be fitted to reproduce these datasets.
- **bench**, which tunes game physics engines (Jolt Physics, Rapier, and
  this repository's own) to each reference vehicle and scores them all on
  the same metrics: see [bench/README.md](bench/README.md).
- **bolid-sim**, the engine: deterministic, in Rust, built for
  WebAssembly, with each vehicle model feature behind a switch and the
  default set chosen by measuring each feature on the bench. See
  [crates/bolid-sim/README.md](crates/bolid-sim/README.md).
- **bolid-sim-lite**, a small deterministic car engine in Rust (under
  15,000 lines, no dependencies) that builds to WebAssembly: rigid bodies
  and collisions, ray-cast cars with TMeasy-style tyres, wheel spin,
  suspension geometry and a full drivetrain. See
  [crates/bolid-sim-lite/README.md](crates/bolid-sim-lite/README.md).
- **js**, both engines from JavaScript: their C interface as a world with
  methods, in one file with no dependencies that a game ships next to the
  `.wasm` file. See [js/README.md](js/README.md).
- **Water and motorboats**, in both engines: waves, a current, buoys and
  planing boats. See [docs/boats.md](docs/boats.md).
- **viewer**, a page that runs textbook mechanics problems on either engine
  next to their published answers. See [viewer/README.md](viewer/README.md).

The bench also fits our two engines to a **real car**, a racing car recorded
on a track: [bench/track/README.md](bench/track/README.md). Comparisons we
would still like to add (other engines, flight), and what each needs:
[docs/desirable-comparisons.md](docs/desirable-comparisons.md).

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
vehicle's full catalogue (up to 45 runs) takes one to three and a half hours
of computing on one core; the whole catalogue, about 19 hours
([docs/datasets.md](docs/datasets.md#a-full-generation)).

`python -m bolid_refgen qualify` checks which vehicles are fit to make
datasets with (`generate` does it first, for the vehicles it runs).

### Test

```bash
cd refgen && python -m pytest -q
```

The tests that run Chrono are skipped when PyChrono is not installed.

## bench

```bash
cd bench && npm install && npm test
```

```bash
cd bench && npm run bench -- fit --engine jolt --dataset ../datasets/reference --jobs 4
```

The real car, from downloading its recordings to its fitted specs:

```bash
cd bench && npm run track -- all
```

## crates

```bash
rustup target add wasm32-unknown-unknown
cargo test
cargo build --release --target wasm32-unknown-unknown -p bolid-sim
cargo build --release --target wasm32-unknown-unknown -p bolid-sim-lite
```

On the bench (11 Chrono vehicles, held-out runs; lower is better)
bolid-sim scores 0.317 and bolid-sim-lite 0.365, against 0.516 for Jolt
and 0.498 for Rapier.

## js

```bash
cd js && npm test
```

To embed an engine, a game ships its `.wasm` file and `js/bolid.mjs`:
[js/README.md](js/README.md).

## viewer

```bash
scripts/viewer.sh
```

It needs only Docker. Without it, with Node and Rust:
[viewer/README.md](viewer/README.md).

## Licence

MIT, see [LICENSE](LICENSE). Generated datasets include copies of Project
Chrono's vehicle data files, which stay under Chrono's BSD-3-Clause licence
([refgen/licenses/chrono-LICENSE.txt](refgen/licenses/chrono-LICENSE.txt)).
The track car's specs (`bench/track/car.json`, `viewer/cars/track-car.json`)
are made from [2014 Targa Sixty-Six](https://purl.stanford.edu/hd122pw0365)
by Kegelman, Harbott and Gerdes, Stanford Digital Repository, under the
[Open Data Commons Attribution License v1.0](https://opendatacommons.org/licenses/by/1-0/).
