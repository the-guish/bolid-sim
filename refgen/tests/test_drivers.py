import math

import pytest

from bolid_refgen import drivers, paths
from bolid_refgen.drivers import Inputs, profile_value

from .toy import ToyBackend


def test_step_rises_linearly_then_holds():
    spec = {"profile": "step", "amplitude": 0.2, "rise_time": 0.1}
    assert profile_value(spec, 0.0) == 0.0
    assert profile_value(spec, 0.05) == pytest.approx(0.1)
    assert profile_value(spec, 0.1) == pytest.approx(0.2)
    assert profile_value(spec, 5.0) == pytest.approx(0.2)


def test_step_from_hold_starts_at_the_held_value():
    spec = {"profile": "step", "from": "hold", "amplitude": 1.0, "rise_time": 0.1}
    assert profile_value(spec, 0.0, start=0.3) == pytest.approx(0.3)
    assert profile_value(spec, 0.05, start=0.3) == pytest.approx(0.65)


def test_ramp_is_limited():
    spec = {"profile": "ramp", "rate": -0.5, "limit": 0.8}
    assert profile_value(spec, 1.0) == pytest.approx(-0.5)
    assert profile_value(spec, 10.0) == pytest.approx(-0.8)


def test_sine_with_dwell_holds_the_second_peak():
    spec = {"profile": "sine_dwell", "amplitude": 0.1, "frequency": 0.5, "dwell": 0.5}
    assert profile_value(spec, 0.5) == pytest.approx(0.1)      # first peak at 1/(4f)
    assert profile_value(spec, 1.5) == pytest.approx(-0.1)     # second peak at 3/(4f)
    assert profile_value(spec, 1.9) == pytest.approx(-0.1)     # held during the dwell
    assert profile_value(spec, 2.5) == pytest.approx(0.0, abs=1e-12)  # back to zero
    assert profile_value(spec, 3.0) == 0.0


def test_chirp_frequency_rises():
    spec = {"profile": "chirp", "amplitude": 1.0, "f0": 0.5, "f1": 4.0, "sweep_time": 10.0}
    ts = [i * 0.001 for i in range(10001)]
    vals = [profile_value(spec, t) for t in ts]
    crossings = [t for t, a, b in zip(ts, vals, vals[1:]) if a < 0 <= b]
    early = sum(1 for t in crossings if t < 2)
    late = sum(1 for t in crossings if t > 8)
    assert late > 3 * early
    assert profile_value(spec, 11.0) == 0.0


def test_unknown_profile_is_an_error():
    with pytest.raises(ValueError):
        profile_value({"profile": "triangle"}, 0.0)


def _drive(path, start, speed, seconds, dt=0.01):
    """Toy car following `path` at `speed`; returns the lateral errors."""
    b = ToyBackend({}, {"step": dt})
    b.x, b.y, b.yaw = start
    b.v = speed
    pp = drivers.PurePursuit(path, b.wheelbase(), b.max_steer_angle())
    sc = drivers.SpeedController()
    errs = []
    for _ in range(int(seconds / dt)):
        st = b.state()
        thr, brk = sc.update(dt, speed, st.speed)
        b.step(Inputs(pp.steering(st), thr, brk))
        errs.append(path.lateral_error(b.x, b.y, pp.s))
    return errs, b


def test_pure_pursuit_converges_onto_a_line():
    errs, _ = _drive(paths.Line(), (0.0, 1.5, 0.0), 15.0, 10.0)
    assert abs(errs[-1]) < 0.05


def test_pure_pursuit_holds_a_circle():
    errs, b = _drive(paths.Circle(40.0, "right"), (0.0, 0.0, 0.0), 12.0, 30.0)
    assert max(abs(e) for e in errs[-500:]) < 0.5
    assert b.state().yaw < -3.0           # turned right, more than half a lap


def test_speed_controller_reaches_and_holds_target():
    b = ToyBackend({}, {"step": 0.01})
    sc = drivers.SpeedController()
    for _ in range(3000):
        thr, brk = sc.update(0.01, 20.0, b.v)
        b.step(Inputs(0.0, thr, brk))
    assert b.v == pytest.approx(20.0, abs=0.1)
    # And brakes when the target drops well below the speed.
    thr, brk = sc.update(0.01, 10.0, b.v)
    assert thr == 0.0 and brk > 0.0


def _run(**over):
    run = {
        "run_id": "t", "scenario": "t", "sweep": {}, "step": 0.01, "output_rate": 50,
        "settle": 0.5, "friction": 0.9, "speed": 10.0, "path": {"type": "straight"},
        "runup": {"tolerance": 0.15, "steady_time": 1.0, "timeout": 30.0},
        "stop": {"max_roll": 0.8, "max_sideslip": 0.5, "min_speed_for_slip": 3.0,
                 "max_path_error": 4.0, "stopped_speed": 0.3, "stopped_time": 0.5},
        "manoeuvre": {"duration": 2.0,
                      "steering": {"mode": "profile", "profile": "step", "amplitude": 0.1,
                                   "rise_time": 0.1},
                      "longitudinal": {"mode": "hold"}},
    }
    run.update(over)
    return run


def _simulate(run):
    b = ToyBackend({}, run)
    d = drivers.PhaseDriver(run, b.wheelbase(), b.max_steer_angle(), run["step"])
    log = []
    while True:
        st = b.state()
        inp = d.inputs(st)
        if d.done:
            break
        log.append((st.t, d.phase, inp))
        b.step(inp)
    return d, log, b


def test_phase_driver_runs_settle_runup_manoeuvre():
    d, log, _ = _simulate(_run())
    phases = [p for _, p, _ in log]
    assert phases[0] == "settle" and "runup" in phases and phases[-1] == "manoeuvre"
    assert d.termination == "duration"
    settle = [inp for _, p, inp in log if p == "settle"]
    assert all(i.braking == 1.0 and i.throttle == 0.0 for i in settle)
    m = [(t, inp) for t, p, inp in log if p == "manoeuvre"]
    t0 = m[0][0]
    assert m[0][1].steering == pytest.approx(0.0)
    late = [inp for t, inp in m if t - t0 > 0.2]
    assert all(i.steering == pytest.approx(0.1) for i in late)
    # Throttle held at the run-up's cruising value, so speed stays put.
    assert len({round(i.throttle, 12) for i in late}) == 1
    assert d.times["runup_end"] - d.times["settle_end"] >= 1.0


def test_phase_driver_skips_runup_from_rest():
    run = _run(speed=0, manoeuvre={"duration": 3.0, "steering": {"mode": "path"},
                                   "longitudinal": {"mode": "pedals", "throttle": 1.0}})
    d, log, b = _simulate(run)
    assert "runup" not in {p for _, p, _ in log}
    assert b.v > 5.0


def test_phase_driver_stops_when_stopped():
    run = _run(manoeuvre={"duration": 20.0, "steering": {"mode": "path"},
                          "longitudinal": {"mode": "pedals", "throttle": 0.0, "braking": 1.0}})
    d, log, _ = _simulate(run)
    assert d.termination == "stopped"


def test_phase_driver_follows_an_anchored_lane_change():
    run = _run(manoeuvre={"duration": 30.0, "path": {"type": "lane_change", "offset": 3.5},
                          "steering": {"mode": "path"}, "longitudinal": {"mode": "speed"}})
    d, log, b = _simulate(run)
    assert d.termination == "path_end"
    assert abs(b.y) < 0.5                       # back in the original lane
    assert any(p == "manoeuvre" for _, p, _ in log)


def test_phase_driver_reports_runup_timeout():
    run = _run(speed=200.0)
    d, _, _ = _simulate(run)
    assert d.termination == "runup_timeout"


def test_path_geometry():
    c = paths.Circle(10.0, "left")
    assert c.point(0.0) == pytest.approx((0.0, 0.0))
    assert c.heading_at(0.0) == pytest.approx(0.0)
    x, y = c.point(math.pi * 10.0)                 # half a lap
    assert (x, y) == pytest.approx((0.0, 20.0), abs=1e-9)
    assert c.lateral_error(0.0, 1.0) > 0           # inside the left turn = left
    lap = 2 * math.pi * 10.0
    assert c.project(0.0, 0.0, hint=lap) == pytest.approx(lap)
    pl = paths.build({"type": "lane_change", "offset": 3.5}, 5.0, 0.0, 0.0)
    assert pl.point(0.0) == pytest.approx((5.0, 0.0))
    assert pl.point(pl.length)[1] == pytest.approx(0.0, abs=1e-9)
    mid = pl.point(15.0 + 30.0 + 12.5)
    assert mid[1] == pytest.approx(3.5)
    assert pl.lateral_error(20.0, 1.0) > 0
