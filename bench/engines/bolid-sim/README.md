# bolid-sim adapter

This adapter fits bolid-sim (`crates/bolid-sim`) through its WebAssembly
build, as the lite adapter does for bolid-sim-lite: one world per car with
a flat ground plane, stepped at 240 Hz, measured values used as they are,
nothing added in the adapter. Build it first with `npm run build` (or let
`npm test` in `bench/` do it).

The engine's model features are switches, and the adapter fits any set of
them. `BOLID_FEATURES` picks the set: `default` (the engine's default set,
used when it is unset), `all`, `none`, a comma list of features to turn on
(`none,wheel_spin,tyre_curve`, `default,converter`), or features to turn
off (`all-camber-relaxation`). A parameter that belongs to a switched-off
feature is not tuned, and a switchable feature's parameters start where the
feature does nothing. Results for a set other than the default go under
`results/bolid-sim@<label>/`, named by `BOLID_LABEL` or by the features, so
several sets can be compared in one report:

```bash
BOLID_FEATURES=none,wheel_spin BOLID_LABEL=spin npm run bench -- fit --engine bolid-sim --dataset ../datasets/<name>
```

Tuned (`src/params.mjs`): bolid-sim-lite's parameters, plus the tyre
relaxation lengths (as multiples of the wheel radius), bump steer and
compliance steer per axle, and static camber and camber recovery per axle
with a camber thrust coefficient.

## Results

With the default features, budget 3000, seed 1, on the 11 reference
vehicles: **global score 0.317** (bolid-sim-lite 0.365, Rapier 0.498, Jolt
0.516); median over all 11 vehicles 0.363 (lite 0.452). Stage medians:
longitudinal 0.261, steady 0.610, transient 0.171, combined 0.667. A
vehicle fits in 1 to 3 minutes with 4 workers.

`hmmwv` is the exception (1.071, lite 0.785): its reference powertrain
behaves like one with a torque converter, which is off by default. With
`default,converter` it
scores about 0.79 (longitudinal 0.613, steady 0.989, combined 0.815), so
the converter is worth switching on for such vehicles. `nissan_patrol`
gains nothing from it, held back by its degenerate measured description.

How the default set was chosen: `crates/bolid-sim/README.md`.
