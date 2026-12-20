"""Runs one scenario variant on a backend and writes its files."""

import time

from . import drivers, writer

# Second difference of a wheel's spin speed between consecutive steps above
# which the step counts as chattering (rad/s). Smooth physical motion stays
# orders of magnitude below it at sub-millisecond steps.
CHATTER_THRESHOLD = 0.01


class ChatterMeter:
    """Detects numerical chatter: wheel speeds alternating step to step."""

    def __init__(self):
        self.prev = self.prev2 = None
        self.steps = 0
        self.chattering = 0
        self.max = 0.0

    def add(self, speeds):
        if self.prev2 is not None:
            d2 = max(abs(a - 2 * b + c) for a, b, c in zip(speeds, self.prev, self.prev2))
            self.max = max(self.max, d2)
            self.steps += 1
            if d2 > CHATTER_THRESHOLD:
                self.chattering += 1
        self.prev2, self.prev = self.prev, list(speeds)

    def report(self):
        share = self.chattering / self.steps if self.steps else 0.0
        return {"wheel_chatter_max": self.max,
                "wheel_chatter_share": share,
                "wheel_chatter_threshold": CHATTER_THRESHOLD,
                "clean": share < 0.001}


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
    chatter = ChatterMeter()
    while True:
        st = backend.state()
        inp = driver.inputs(st)
        if driver.done:
            # Final state, with the inputs that led to it.
            state_out.row(backend.record(driver.phase, applied))
            break
        if params is None and driver.phase != drivers.SETTLE:
            params = backend.params()
        inputs_out.row([st.t, driver.phase, inp.steering, inp.throttle, inp.braking])
        if i % every == 0:
            state_out.row(backend.record(driver.phase, inp))
        backend.step(inp)
        if driver.phase != drivers.SETTLE:
            chatter.add(backend.wheel_speeds())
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
        "quality": chatter.report(),
        "run": {k: v for k, v in run.items() if k not in ("sweep", "run_id", "scenario", "description")},
        "files": {
            "state.csv.gz": state_out.sha256(),
            "inputs.csv.gz": inputs_out.sha256(),
        },
    }
    writer.write_json(out_dir / "run.json", meta)
    return meta
