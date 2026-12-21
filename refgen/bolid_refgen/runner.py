"""Runs one scenario variant on a backend and writes its files."""

import math
import time

from . import drivers, writer

# A step chatters when a tyre force alternates between steps: the second
# difference of a wheel's horizontal tyre force, over that wheel's load,
# above this value. Smooth motion stays far below it at sub-millisecond
# steps; the small spin jitter of a locked wheel leaves its force steady.
CHATTER_FORCE = 0.05
# Below this speed slip-based tyre models are unreliable whatever the step
# (slip is divided by the speed): those steps are counted, not judged.
CHATTER_MIN_SPEED = 1.0


class ChatterMeter:
    """Detects numerical chatter: tyre forces alternating step to step."""

    def __init__(self, min_speed=None):
        self.min_speed = CHATTER_MIN_SPEED if min_speed is None else min_speed
        self.prev = self.prev2 = None
        self.steps = 0
        self.slow = 0
        self.chattering = 0
        self.max = 0.0

    def add(self, forces, vehicle_speed):
        """`forces`: (fx, fy, fz) of each tyre."""
        if self.prev2 is not None:
            if vehicle_speed < self.min_speed:
                self.slow += 1
            else:
                worst = 0.0
                for (ax, ay, az), (bx, by, _), (cx, cy, _) in zip(forces, self.prev, self.prev2):
                    d2 = math.hypot(ax - 2 * bx + cx, ay - 2 * by + cy)
                    worst = max(worst, d2 / max(az, 100.0))
                self.max = max(self.max, worst)
                self.steps += 1
                if worst > CHATTER_FORCE:
                    self.chattering += 1
        self.prev2, self.prev = self.prev, forces

    def report(self):
        share = self.chattering / self.steps if self.steps else 0.0
        return {"force_chatter_max": self.max,
                "force_chatter_share": share,
                "force_chatter_threshold": CHATTER_FORCE,
                "steps_judged": self.steps,
                "steps_below_min_speed": self.slow,
                "min_speed": self.min_speed,
                "clean": share < 0.001}


def _quality(chatter, termination):
    q = (chatter or ChatterMeter()).report()
    if termination == "non_finite":
        q["clean"] = False
        q["non_finite"] = True
    return q


def run_one(backend_factory, vehicle_def, run, out_dir, progress=None):
    """Simulate `run` and write `state.csv.gz`, `inputs.csv.gz` and `run.json`.

    File hashes are of the uncompressed CSV text.

    Returns the run's metadata (also written to `run.json`).
    """
    backend = backend_factory(vehicle_def, run)
    dt = run["step"]
    every = max(1, round(1.0 / (run["output_rate"] * dt)))
    driver = drivers.PhaseDriver(run, backend.wheelbase(), backend.max_steer_angle(), dt)
    state_out = writer.CsvWriter(out_dir / "state.csv.gz", backend.columns)
    inputs_out = writer.CsvWriter(out_dir / "inputs.csv.gz",
                                  ["t", "phase", "steering", "throttle", "braking"])
    params = None
    wall = time.perf_counter()
    i = 0
    # Hard cap on steps, in case a stop condition never triggers.
    limit = run["settle"] + run["runup"]["timeout"] + run["manoeuvre"]["duration"] + 1.0
    applied = drivers.Inputs()
    chatter = None
    while True:
        st = backend.state()
        if not all(math.isfinite(v) for v in (st.x, st.y, st.yaw, st.speed, st.yaw_rate)):
            driver._finish(st.t, "non_finite")
        inp = driver.inputs(st)
        if driver.done:
            # Final state, with the inputs that led to it.
            state_out.row(backend.record(driver.phase, applied))
            break
        if params is None and driver.phase != drivers.SETTLE:
            params = backend.params()
            chatter = ChatterMeter(vehicle_def.get("min_speed"))
        inputs_out.row([st.t, driver.phase, inp.steering, inp.throttle, inp.braking])
        if i % every == 0:
            state_out.row(backend.record(driver.phase, inp))
        backend.step(inp)
        if chatter is not None:
            chatter.add(backend.tire_forces(), st.speed)
        applied = inp
        i += 1
        if st.t > limit:
            driver._finish(st.t, "time_limit")
        if progress and i % max(1, round(10.0 / dt)) == 0:
            progress(run["run_id"], st.t, driver.phase)
    state_out.close()
    inputs_out.close()

    meta = {
        "run_id": run["run_id"],
        "scenario": run["scenario"],
        "description": run.get("description", ""),
        "sweep": run["sweep"],
        "vehicle": vehicle_def["id"],
        "backend": backend.info(),
        "step": dt,
        "output_rate": 1.0 / (every * dt),
        "phases": driver.times,
        "termination": driver.termination,
        "steps": i,
        "wall_time": round(time.perf_counter() - wall, 3),
        "static_params": params,
        "quality": _quality(chatter, driver.termination),
        "run": {k: v for k, v in run.items() if k not in ("sweep", "run_id", "scenario", "description")},
        "files": {
            "state.csv.gz": state_out.sha256(),
            "inputs.csv.gz": inputs_out.sha256(),
        },
    }
    writer.write_json(out_dir / "run.json", meta)
    return meta
