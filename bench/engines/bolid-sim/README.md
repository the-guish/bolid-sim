# bolid-sim adapter

This adapter fits bolid-sim (`crates/bolid-sim`) through its WebAssembly
build, as the lite adapter does for bolid-sim-lite: one world per car with
a flat ground plane, stepped at 240 Hz, measured values used as they are,
nothing added in the adapter. Build it first with `npm run build` (or let
`npm test` in `bench/` do it).

The engine's model features are switches, and the adapter fits any set of
them. `BOLID_FEATURES` picks the set: `all` (the default), `none`, a comma
list of features to turn on (`none,wheel_spin,tyre_curve`), or features to
turn off (`all-camber-relaxation`). A parameter that belongs to a
switched-off feature is not tuned. Results for a set other than `all` go
under `results/bolid-sim@<label>/`, named by `BOLID_LABEL` or by the
features, so several sets can be compared in one report:

```bash
BOLID_FEATURES=none,wheel_spin BOLID_LABEL=spin npm run bench -- fit --engine bolid-sim --dataset ../datasets/<name>
```

Tuned (`src/params.mjs`): bolid-sim-lite's parameters, plus the tyre
relaxation lengths (as multiples of the wheel radius), bump steer and
compliance steer per axle, and static camber and camber recovery per axle
with a camber thrust coefficient.
