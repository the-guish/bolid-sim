"""Checks against the real Chrono backend. Skipped when PyChrono is missing."""

import json
import subprocess
import sys
from pathlib import Path

import pytest

from bolid_refgen import dataset, runner, scenarios, writer
from bolid_refgen.backends import chrono as chrono_backend

pytestmark = pytest.mark.skipif(not chrono_backend.available(),
                                reason="PyChrono (projectchrono conda channel) not installed")

G = 9.81


def _run():
    cat = scenarios.load(dataset.CATALOGUE_DIR / "scenarios.json")
    run = next(r for r in scenarios.runs(cat) if r["run_id"] == "step_steer__speed20__amplitude0.04")
    run = json.loads(json.dumps(run))
    run["speed"] = 10.0
    run["runup"]["steady_time"] = 0.5
    run["manoeuvre"]["duration"] = 2.0
    return run


@pytest.fixture(scope="module")
def sedan_run(tmp_path_factory):
    vdef = dataset.load_vehicles()["sedan"]
    out = tmp_path_factory.mktemp("sedan")
    meta = runner.run_one(chrono_backend.ChronoBackend, vdef, _run(), out)
    return meta, writer.read_csv(out / "state.csv.gz"), out


def test_run_is_free_of_wheel_chatter(sedan_run):
    meta, _, _ = sedan_run
    assert meta["quality"]["clean"], meta["quality"]


def test_acceleration_matches_the_velocity_it_comes_from(sedan_run):
    _, s, _ = sedan_run
    # Body-frame kinematics: ax = dvx/dt - r vy, ay = dvy/dt + r vx.
    for i in range(len(s["t"]) - 300, len(s["t"]) - 2, 50):
        dt = s["t"][i + 1] - s["t"][i - 1]
        ax = (s["vx"][i + 1] - s["vx"][i - 1]) / dt - s["yaw_rate"][i] * s["vy"][i]
        ay = (s["vy"][i + 1] - s["vy"][i - 1]) / dt + s["yaw_rate"][i] * s["vx"][i]
        assert s["ax"][i] == pytest.approx(ax, abs=0.15)
        assert s["ay"][i] == pytest.approx(ay, abs=0.15)


def test_static_loads_carry_the_weight(sedan_run):
    meta, _, _ = sedan_run
    p = meta["static_params"]
    total = sum(w["static_fz"] for w in p["wheels"].values())
    assert total == pytest.approx(p["mass"] * G, rel=0.01)


def test_left_steer_turns_left_and_lateral_acceleration_is_consistent(sedan_run):
    meta, s, _ = sedan_run
    assert meta["termination"] == "duration"
    i = len(s["t"]) - 2                     # late in the manoeuvre, near steady state
    assert s["steering"][i] == pytest.approx(0.04)
    assert s["yaw_rate"][i] > 0 and s["ay"][i] > 0
    assert s["ay"][i] == pytest.approx(s["speed"][i] * s["yaw_rate"][i], rel=0.1)
    assert s["fl_fy"][i] > 0 and s["rl_fy"][i] > 0


def test_runs_are_repeatable(sedan_run, tmp_path):
    meta, _, _ = sedan_run
    vdef = dataset.load_vehicles()["sedan"]
    again = runner.run_one(chrono_backend.ChronoBackend, vdef, _run(), tmp_path)
    assert again["files"] == meta["files"]


REPEAT = """
import hashlib, sys
sys.path.insert(0, {root!r})
from bolid_refgen import dataset
from bolid_refgen.backends.chrono import ChronoBackend
from bolid_refgen.drivers import Inputs
b = ChronoBackend(dataset.load_vehicles()["sedan"], {{"step": 0.00025, "friction": 0.9}})
h = hashlib.sha256()
for i in range(16000):
    inp = Inputs(0.0, 0.0, 1.0) if i < 12000 else Inputs(0.05, 1.0, 0.0)
    if i % 100 == 0:
        h.update(repr(b.record("x", inp)).encode())
    b.step(inp)
print(h.hexdigest())
"""


def test_separate_processes_give_identical_results():
    # Within one process a run can repeat while still reading uninitialised
    # memory; separate processes expose it (as Chrono's Pac02 tyre did).
    code = REPEAT.format(root=str(Path(__file__).resolve().parents[1]))
    procs = [subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE,
                              stderr=subprocess.DEVNULL, text=True) for _ in range(4)]
    outs = {p.communicate()[0].strip() for p in procs}
    assert len(outs) == 1 and "" not in outs


def test_sedan_qualifies():
    from bolid_refgen import qualify
    q = qualify.qualify(dataset.load_vehicles()["sedan"], full_throttle=6.0, check_processes=False)
    assert q["ok"], q["reasons"]
    assert q["load_ratio"] == pytest.approx(1.0, abs=0.02)
    assert q["wheelbase"] == pytest.approx(2.776, abs=0.01)
