# Notes for agents (bolid-sim)

bolid-sim is a standalone car physics engine project under the MIT licence.
Version 0.0.1 has only `refgen/`, the reference dataset generator (Python,
PyChrono). See README.md and docs/datasets.md.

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
- **Checks before committing:** `cd refgen && python -m pytest -q` in the
  `bolid-refgen` conda environment (refgen/environment.yml), so the Chrono
  tests run instead of being skipped.
