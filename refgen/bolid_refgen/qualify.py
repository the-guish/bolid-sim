"""Vehicle qualification: is a reference vehicle fit to make datasets with?

A vehicle qualifies when, on flat ground:

- separate processes give byte-identical results (no uninitialised memory,
  no dangling objects);
- once settled, its tyre loads add up to its weight;
- a full-throttle run stays finite and free of tyre-force chatter, and its
  top speed is plausible (under 100 m/s).

The full-throttle run also gives the vehicle's top speed, so runs it cannot
reach are skipped instead of timing out.
"""

import hashlib
import json
import math
import subprocess
import sys
from pathlib import Path

from . import drivers, paths, runner

G = 9.81
LOAD_TOLERANCE = 0.02
# No vehicle Chrono ships is a land-speed car: a top speed above this means
# the model is broken (for example an engine map with no drag to stop it).
MAX_PLAUSIBLE_SPEED = 100.0
ROOT = Path(__file__).resolve().parents[1]

_FINGERPRINT = """
import json, sys
sys.path.insert(0, {root!r})
from bolid_refgen.qualify import fingerprint
print(fingerprint(json.loads(sys.argv[1]), float(sys.argv[2])))
"""


def _backend(vdef, step):
    from .backends.chrono import ChronoBackend
    return ChronoBackend(vdef, {"step": step, "friction": 0.9})


def fingerprint(vdef, step, settle=3.0, drive=1.0):
    """Hash of a short settle-and-drive sequence (used across processes)."""
    b = _backend(vdef, step)
    h = hashlib.sha256()
    n_settle, n = int(settle / step), int((settle + drive) / step)
    for i in range(n):
        inp = drivers.Inputs(0.0, 0.0, 1.0) if i < n_settle else drivers.Inputs(0.05, 1.0, 0.0)
        if i % 100 == 0:
            h.update(repr(b.record("x", inp)).encode())
        b.step(inp)
    return h.hexdigest()


def _deterministic(vdef, step, processes=2):
    code = _FINGERPRINT.format(root=str(ROOT))
    procs = [subprocess.Popen([sys.executable, "-c", code, json.dumps(vdef), str(step)],
                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
             for _ in range(processes)]
    outs = [p.communicate()[0].strip().splitlines() for p in procs]
    hashes = {o[-1] if o else "" for o in outs}
    return len(hashes) == 1 and "" not in hashes


def qualify(vdef, step=0.00025, settle=3.0, full_throttle=40.0, check_processes=True):
    reasons = []
    result = {"vehicle": vdef["id"], "step": step}

    if check_processes:
        result["deterministic"] = _deterministic(vdef, step)
        if not result["deterministic"]:
            reasons.append("separate processes give different results")

    b = _backend(vdef, step)
    for _ in range(int(settle / step)):
        b.step(drivers.Inputs(0.0, 0.0, 1.0))
    params = b.params()
    load = sum(w["static_fz"] for w in params["wheels"].values())
    result["mass"] = params["mass"]
    result["load_ratio"] = load / (params["mass"] * G)
    if not abs(result["load_ratio"] - 1.0) <= LOAD_TOLERANCE:
        reasons.append(f"settled tyre loads are {result['load_ratio']:.3f} of the weight")

    follower = drivers.PurePursuit(paths.Line(), b.wheelbase(), b.max_steer_angle())
    meter = runner.ChatterMeter(vdef.get("min_speed"))
    top = 0.0
    finite = True
    for _ in range(int(full_throttle / step)):
        st = b.state()
        if not all(math.isfinite(x) for x in (st.x, st.y, st.speed, st.yaw)):
            finite = False
            break
        top = max(top, st.speed)
        b.step(drivers.Inputs(follower.steering(st), 1.0, 0.0))
        meter.add(b.tire_forces(), st.speed)
    quality = meter.report()
    result.update(top_speed=top, finite=finite, chatter=quality,
                  wheelbase=params["wheelbase"], com_height=params["com_height"])
    if not finite:
        reasons.append("state became non-finite at full throttle")
    if not quality["clean"]:
        reasons.append(f"tyre-force chatter in {quality['force_chatter_share']:.1%} of steps")
    if top > MAX_PLAUSIBLE_SPEED:
        reasons.append(f"implausible top speed of {top:.0f} m/s at full throttle")
    if top < 3.0:
        reasons.append(f"reaches only {top:.1f} m/s at full throttle")
    result["reasons"] = reasons
    result["ok"] = not reasons
    return result
