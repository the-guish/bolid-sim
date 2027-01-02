# Notes for agents (bolid-sim)

bolid-sim is a standalone car physics engine project under the MIT licence.
Version 0.0.1 has `refgen/`, the reference dataset generator (Python,
PyChrono), `bench/`, which fits engines to its datasets and scores them
(Node), `crates/` (Rust): `bolid-sim`, the engine, and
`bolid-sim-lite`, a small one, `js/`, both engines from JavaScript, and
`viewer/`, textbook problems drawn in a browser.
See README.md, docs/datasets.md, bench/README.md, js/README.md,
viewer/README.md and each crate's README.

- **Standalone.** bolid-sim does not depend on, import from or name any
  particular game or app that may use it.
- **Built to be embedded in games.** The engine to come must run in a
  browser and on low-end phones, called from JavaScript (plain JS or
  WebAssembly): deterministic fixed-step simulation, no allocation per step,
  no DOM, graphics or audio dependencies, and the same results on every
  device.
- **Licences.** Only permissive code and data (MIT, BSD, Apache-2.0, zlib)
  may be depended on or copied in. GPL programs (Speed Dreams, TORCS and
  the like) may only be run as separate programs to produce data: any
  plug-in or patch for them lives in its own GPL repository, never here, and
  their code is never copied or closely rewritten here. Record the source
  and licence of every copied file (as with `refgen/licenses/`).
- **Reference vehicles.** Any vehicle model Project Chrono publishes may be
  used as a reference, including those named after real makes: they are
  reference data only and are not shipped in any game.
- **The track car** (`bench/track/`) is a real car, from recordings Stanford
  publishes under ODC-By 1.0. The owner agreed to commit its specs
  (`bench/track/car.json`, and as fitted, `viewer/cars/track-car.json`), which
  keep their `source` with the attribution. Its recordings, anything cut from
  them and the fit's results are never committed. Do not name its make.
- **Datasets are generated, never committed** (they are large and can be
  regenerated from the catalogue). `datasets/` is ignored.
- **Conventions:** ISO 8855 axes (x forward, y left, z up), SI units,
  radians, steering input in [-1, 1] with positive turning left, pedals in
  [0, 1].
- **Reference quality.** A run is only useful if the reference simulation
  is numerically clean: keep the wheel-chatter check in `runner.py`, and
  investigate any run whose `quality.clean` is false rather than shipping
  it. Check new channels against the kinematics they must satisfy (see
  `refgen/tests/test_chrono.py`).
- **One folder per engine in the bench.** Everything about one engine
  (adapter, parameter space, its dependency, its tests) lives in
  `bench/engines/<name>/` and nowhere else. `bench/shared/` stays
  engine-independent: it never imports or names a particular engine. Every
  engine is held to the same `bench/shared/src/protocol.json`; never give
  one engine its own windows, channels, weights or split.
- **Bench results are generated, never committed** (`bench/results/`).
  Report scores on the held-out runs, not the training runs.
- **bolid-sim-lite stays small:** under 15,000 lines of Rust after
  `cargo fmt`, `src/` and `tests/` together. Simplify rather than grow
  past it. It has no dependencies.
- **bolid-sim grows by measured features.** Each vehicle model feature
  sits behind a switch in `Features` (`crates/bolid-sim/src/features.rs`)
  with a simpler fallback when off, and is measured on the bench (a
  `BOLID_FEATURES` variant) before it becomes a default. Record what it
  buys in the crate's README.
- **Water and boats** (docs/boats.md) are `water.rs` and `boat.rs`, the same
  in both crates. Chrono has no boats to fit, so the hull is held to
  Savitsky's planing equations in `tests/boat.rs`: keep it within them when
  changing the hull, and a world without water exactly as it was.
- **Rust crates** have no dependencies unless one is clearly worth it (and
  permissive), use `f64`, and keep a step free of allocation (each crate's
  `tests/alloc.rs` checks it).
- **One JavaScript interface.** `js/bolid.mjs` is the engines' C interface
  (`src/ffi.rs`, the same in both crates) for JavaScript: one file with no
  dependencies, for Node and browsers, that a game ships next to the
  `.wasm` file. Nothing else calls the engines' exports by hand: the bench's
  two adapters go through it. Change it in the same commit as `ffi.rs`
  (`js/test` holds it to every function the engines export), and keep a
  step, a readout and a setter free of allocation in it too.
- **The viewer** has no dependencies and is never shipped with an engine.
  Every problem in it names the published source of its answer. What the
  engines get wrong is never hidden by a loose limit: it is listed in its
  README, "Known issues, to solve", with a test in
  `viewer/test/known-issues.mjs` that fails until it is solved. Those are
  meant to be red (`npm run known-issues`, and the check "Known issues to
  solve"); `npm test` and the check "Engine checks" must be green.
- **Car baselines** (`viewer/baselines/`) are each engine's own past driving,
  committed as a regression test, not a dataset or a reference. Record them
  again (`npm run baseline`) only when a change was meant to change how cars
  drive, with a human's consent (next rule), in the same commit, and say why.
  To do: take them from Chrono (docs/chrono-checkpoints.md).
  `viewer/baselines/track-car/` holds the track car's, under the same rules;
  fitting it again (`viewer/cars/track-car.json`) moves them, and is such a
  change too.
- **Changing the viewer's tests needs a human's consent.** This is mandatory.
  - It covers everything that decides whether they pass: `viewer/test/`, the
    baselines, `viewer/cars/`, `.github/workflows/viewer.yml`, and the setup,
    published answers, limits and step rates in `viewer/src/` and
    `viewer/baseline.mjs`. Changing means editing, recording again,
    loosening, skipping or removing. Adding a test is free.
  - **Ask first.** Before changing one, tell the human which test, what it
    checks now, what it would check, and why, and wait for a clear yes to
    that change. A general request ("fix the tests", "make CI pass") is not
    one. Without it, leave the test failing and say so.
  - **Show it in the pull request.** Its description starts, before anything
    else, with this warning, one line for each test changed:

    ```markdown
    > [!WARNING]
    > **This pull request changes tests** (agreed with a human)
    > - `<test>`: <what it checked> → <what it checks now>, because <why>
    ```

    Keep the list true as the pull request changes. A baseline recorded again
    is one line for each engine and manoeuvre that moved, and by how much, as
    `npm run baseline` prints it.
- **Checks before committing:** `cd refgen && python -m pytest -q` in the
  `bolid-refgen` conda environment (refgen/environment.yml), so the Chrono
  tests run instead of being skipped; `cargo fmt --check`, `cargo clippy
  --all-targets` with no warnings and `cargo test` at the repository root;
  and `npm test` in `bench`, `js` and `viewer` (which build the crates'
  WebAssembly first; they need the `wasm32-unknown-unknown` Rust target).
  On GitHub, "Rust tests" and "JavaScript tests" (`.github/workflows/engines.yml`)
  and the viewer's checks run on every pull request; `bench` and `refgen` only
  run where you do.
