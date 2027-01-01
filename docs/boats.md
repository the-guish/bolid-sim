# Water and motorboats

Both engines have open water, loose things that float, and motorboats, in
`src/water.rs` and `src/boat.rs` (the same files in both crates). A world
without water steps as it did before.

```js
import { BOAT, BOAT_SAMPLE, BODY, BODY_STATE, POSE, loadEngine } from './bolid.mjs';

const engine = await loadEngine(new URL('./bolid_sim.wasm', import.meta.url));
const world = engine.world();
world.setWater(0, 1000, 0.3, 0); // level, density, current
world.addWave(0.08, 9, 0.6); // amplitude, length, heading

const pose = engine.buffer(POSE);
pose.values.set([0, 0, 0.2, 0, 0, 0, 1]);
const boat = world.addBoat([['mass', 0, 1100], ['power', 0, 150e3]], pose);

const buoy = world.addBall(40, 0.5); // mass, radius
const state = engine.buffer(BODY_STATE);
state.values.set([60, 5, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0]);
world.setBodyState(buoy, state);
world.floatBody(buoy);

const sample = engine.buffer(BOAT_SAMPLE);
for (let i = 0; i < 1200; i++) {
  world.setBoatInputs(boat, 0.1, 1); // steering, throttle
  world.step(1 / 120);
}
world.sampleBoat(boat, sample);
console.log(sample.values[BODY.velocity], sample.values[BOAT.rpm]);
```

`js/test/boat.test.mjs` has a whole race: eight boats, two laps round six
buoys, on waves and a current.

## Water

- It lies everywhere under its level: dry land is what stands above it. Put
  banks, walls and islands in as meshes or static boxes.
- Waves are sums of sines that run at the speed of their length on deep
  water. `waterHeight(x, y)` is the surface the boats feel, to draw it.
- The surface depends only on the waves, the current and `waterTime()`. To
  start a race again exactly, set the time back with the boats: `resetBoat`
  takes a boat's own sample.
- Loose boxes, balls and cylinders float once `floatBody` is called on them. A
  buoy on a chain is a ball with a force towards its anchor (`addForce`).
- Cars do not feel the water.

## Boats

- **No brakes.** Throttle goes from -1 (full astern) to 1. Going astern is how
  a boat stops.
- **Steering turns the drive**, so there is little of it without throttle.
- **The bow lifts on the way to planing**, then the boat rises and runs level.
- **It leans into turns**, and its propeller races when it leaves the water.
- **Trim** tilts the drive: -1 holds the bow down, 1 lifts it.
- `BOAT.immersion`, `wet`, `wetLength`, `rpm` and `thrust` are there for
  sound and spray.

The default is a 6.5 m sports boat of 1100 kg and 150 kW. It reaches 26 m/s
and turns at about 0.75 g with full steering. Every value of `BoatConfig`
(`src/boat.rs`) can be set by its name.

`righting` is a game's aid, not physics. It turns back a boat that leans more
than about 30°, upside down ones too. Without it, steering hard (60 % or full)
at speed in waves rolled the default boat over in 25 of 108 runs; with it, in
none. Set it to 0 to go without.

Use 60 steps a second or more. 60 and 240 agree within 3 % over a run of 19 s
with a turn in it, and for a boat of 12 m, 8000 kg and 700 kW too.

## How well it matches

There are no reference runs for boats, as Chrono's are for cars. The bare hull
is held to Savitsky's planing equations instead (D. Savitsky, "Hydrodynamic
Design of Planing Hulls", Marine Technology 1(1), 1964). Over the 41 cases of
`tests/boat.rs` in which they apply (seven hulls, 6 to 25 m/s):

| | Typical miss (rms) | Limit for one case |
|---|---:|---:|
| Trim | 0.27° | 1° |
| Resistance | 16 % | 40 % |

- The hull's constants were chosen on much the same cases, so this is a
  fit and not a prediction.
- Nothing published was compared for turning, waves, landings or the
  propeller. Those were set to behave plausibly.

## Not simulated

- **Wakes**: boats do not feel each other's waves.
- Air under the hull: a fast boat does not blow over backwards.
- Shallow water, waves that break or bounce off walls, and water coming
  aboard.
