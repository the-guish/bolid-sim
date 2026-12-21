"""Drivers: what produces the steering and pedal inputs of a reference run.

Three kinds, all pure Python so they can drive any simulator backend:

- open-loop profiles: inputs as a function of time only (step, ramp, sine,
  sine with dwell, chirp). Every engine fed the same profile gets exactly the
  same inputs.
- closed-loop controllers: a speed controller (PI on speed, for throttle and
  brake) and a path follower (pure pursuit, for steering). They hold a speed
  or a line, the way a test driver does.
- the phase driver: runs a scenario as settle, run-up and manoeuvre phases,
  using a profile or a controller for each input channel in each phase.

Whatever drives the car, the backend records the inputs actually applied at
every step, so an engine is later fitted by replaying those inputs open loop:
the quality of a closed-loop driver changes what data is collected, never
what an engine is compared against.

Input conventions: steering in [-1, 1], positive turns left; throttle and
braking in [0, 1].
"""

import math
from dataclasses import dataclass

from . import paths


@dataclass
class Inputs:
    steering: float = 0.0
    throttle: float = 0.0
    braking: float = 0.0


@dataclass
class State:
    """What a driver may read. ISO 8855 axes (x forward, y left, z up), SI."""

    t: float = 0.0
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    roll: float = 0.0
    vx: float = 0.0          # body frame, at the centre of mass
    vy: float = 0.0
    yaw_rate: float = 0.0
    speed: float = 0.0


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# ---------------------------------------------------------------------------
# Open-loop profiles. `tau` is the time since the manoeuvre started; `start`
# is the channel's value at that moment (used by `"from": "hold"`).


def _from(spec, start):
    base = spec.get("from", 0.0)
    return start if base == "hold" else float(base)


def profile_value(spec, tau, start=0.0):
    """Value of a profile spec (a number or a dict) at time `tau`."""
    if isinstance(spec, (int, float)):
        return float(spec)
    kind = spec["profile"]
    base = _from(spec, start)
    if kind == "constant":
        return float(spec["value"])
    if kind == "step":
        rise = spec.get("rise_time", 0.0)
        u = 1.0 if rise <= 0 else clamp(tau / rise, 0.0, 1.0)
        return base + (spec["amplitude"] - base) * u
    if kind == "ramp":
        v = base + spec["rate"] * tau
        limit = spec.get("limit", 1.0)
        return clamp(v, -abs(limit), abs(limit))
    if kind == "sine":
        f, periods = spec["frequency"], spec.get("periods", 1.0)
        if tau > periods / f:
            return base
        return base + spec["amplitude"] * math.sin(2 * math.pi * f * tau)
    if kind == "sine_dwell":
        # One sine period, held at its second (opposite) peak for `dwell`.
        a, f, dwell = spec["amplitude"], spec["frequency"], spec["dwell"]
        t_peak = 0.75 / f
        if tau < t_peak:
            return base + a * math.sin(2 * math.pi * f * tau)
        if tau < t_peak + dwell:
            return base - a
        if tau < 1.0 / f + dwell:
            return base + a * math.sin(2 * math.pi * f * (tau - dwell))
        return base
    if kind == "chirp":
        # Linear frequency sweep from f0 to f1 over `sweep_time`.
        a, f0, f1, T = spec["amplitude"], spec["f0"], spec["f1"], spec["sweep_time"]
        if tau > T:
            return base
        phase = 2 * math.pi * (f0 * tau + (f1 - f0) * tau * tau / (2 * T))
        return base + a * math.sin(phase)
    raise ValueError(f"unknown profile: {kind}")


# ---------------------------------------------------------------------------
# Closed-loop controllers.


class SpeedController:
    """PI speed controller giving throttle, and braking when too fast."""

    def __init__(self, kp=0.4, ki=0.15, kb=0.3, brake_margin=0.5):
        self.kp, self.ki, self.kb, self.brake_margin = kp, ki, kb, brake_margin
        self.integral = 0.0

    def reset(self, integral=0.0):
        self.integral = integral

    def update(self, dt, target, speed):
        err = target - speed
        raw = self.kp * err + self.ki * self.integral
        # Integrate only while unsaturated (anti-windup).
        if 0.0 < raw < 1.0 or (raw <= 0.0 and err > 0) or (raw >= 1.0 and err < 0):
            self.integral += err * dt
        throttle = clamp(self.kp * err + self.ki * self.integral, 0.0, 1.0)
        braking = 0.0
        if err < -self.brake_margin:
            braking = clamp(-self.kb * (err + self.brake_margin), 0.0, 1.0)
            throttle = 0.0
        return throttle, braking


class PurePursuit:
    """Pure-pursuit path follower giving a steering input.

    Aims the front wheels at the path point a lookahead distance ahead
    (growing with speed), using a bicycle model of the car. The road-wheel
    angle is turned into a steering input by the car's maximum angle.
    """

    def __init__(self, path, wheelbase, max_steer_angle,
                 lookahead_min=4.0, lookahead_time=0.5):
        self.path = path
        self.wheelbase = wheelbase
        self.max_steer_angle = max_steer_angle
        self.lookahead_min = lookahead_min
        self.lookahead_time = lookahead_time
        self.s = None

    def steering(self, st):
        self.s = self.path.project(st.x, st.y, self.s)
        ld = max(self.lookahead_min, self.lookahead_time * abs(st.speed))
        tx, ty = self.path.point(self.s + ld)
        dx, dy = tx - st.x, ty - st.y
        alpha = math.atan2(dy, dx) - st.yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        dist = max(1e-6, math.hypot(dx, dy))
        delta = math.atan2(2 * self.wheelbase * math.sin(alpha), dist)
        return clamp(delta / self.max_steer_angle, -1.0, 1.0)

    def lateral_error(self, st):
        return self.path.lateral_error(st.x, st.y, self.s)


# ---------------------------------------------------------------------------
# The phase driver.

SETTLE, RUNUP, MANOEUVRE, DONE = "settle", "runup", "manoeuvre", "done"


class PhaseDriver:
    """Runs one scenario variant: settle, run-up, then the manoeuvre.

    - settle: brakes on, steering straight, while the car settles on its
      suspension.
    - run-up: follow the run-up path (straight or circle) and reach the
      entry speed; ends once the speed has stayed within tolerance for
      `steady_time`. Skipped when the entry speed is 0.
    - manoeuvre: each channel follows its own spec (see `_channel`), for
      `duration` seconds or until a stop condition.
    """

    def __init__(self, run, wheelbase, max_steer_angle, dt):
        self.run = run
        self.dt = dt
        self.wheelbase = wheelbase
        self.max_steer_angle = max_steer_angle
        self.phase = SETTLE
        self.phase_start = 0.0
        self.times = {}
        self.termination = None
        self.speed_ctl = SpeedController(**run.get("speed_controller", {}))
        self.follower = PurePursuit(paths.build(run.get("path", {"type": "straight"})),
                                    wheelbase, max_steer_angle,
                                    **run.get("path_follower", {}))
        self.last = Inputs()
        self.start = Inputs()
        self.entry_speed = 0.0
        self._steady_since = None
        self._steady_throttle = [0.0, 0]   # sum, count over the steady window
        self._stopped_since = None

    # -- phase changes ------------------------------------------------------

    def _enter(self, phase, t):
        self.times[f"{self.phase}_end"] = t
        self.phase, self.phase_start = phase, t
        if phase == MANOEUVRE:
            total, n = self._steady_throttle
            cruise = total / n if n else self.last.throttle
            self.start = Inputs(self.last.steering, cruise, self.last.braking)
            self.entry_speed = self._speed
            m = self.run["manoeuvre"]
            if "path" in m:
                s = self.follower.s or 0.0
                h = self.follower.path.heading_at(s)
                x0, y0 = self.follower.path.point(s)
                self.follower = PurePursuit(paths.build(m["path"], x0, y0, h),
                                            self.wheelbase, self.max_steer_angle,
                                            **self.run.get("path_follower", {}))

    def _finish(self, t, reason):
        if self.phase != DONE:
            self._enter(DONE, t)
            self.termination = reason

    # -- main entry ----------------------------------------------------------

    def inputs(self, st):
        """Inputs for the step starting at state `st`."""
        t = st.t
        self._speed = st.speed
        run = self.run
        if self.phase == SETTLE and t >= run["settle"]:
            self._enter(RUNUP if run["speed"] > 0 else MANOEUVRE, t)
        if self.phase == RUNUP:
            self._runup_check(st)
        if self.phase == MANOEUVRE:
            self._manoeuvre_check(st)

        if self.phase == SETTLE:
            out = Inputs(0.0, 0.0, 1.0)
        elif self.phase == RUNUP:
            thr, brk = self.speed_ctl.update(self.dt, run["speed"], st.speed)
            out = Inputs(self.follower.steering(st), thr, brk)
            if self._steady_since is not None:
                self._steady_throttle[0] += thr
                self._steady_throttle[1] += 1
        elif self.phase == MANOEUVRE:
            out = self._manoeuvre_inputs(st)
        else:
            out = Inputs(self.last.steering, 0.0, 1.0)
        self.last = out
        return out

    @property
    def done(self):
        return self.phase == DONE

    # -- run-up ----------------------------------------------------------------

    def _runup_check(self, st):
        r = self.run["runup"]
        t = st.t
        if abs(st.speed - self.run["speed"]) <= r["tolerance"]:
            if self._steady_since is None:
                self._steady_since = t
            if t - self._steady_since >= r["steady_time"]:
                self._enter(MANOEUVRE, t)
        else:
            self._steady_since = None
            self._steady_throttle = [0.0, 0]
        if self.phase == RUNUP and t - self.phase_start > r["timeout"]:
            self._finish(t, "runup_timeout")

    # -- manoeuvre ------------------------------------------------------------

    def _manoeuvre_inputs(self, st):
        m = self.run["manoeuvre"]
        tau = st.t - self.phase_start
        steering = self._steering(m["steering"], st, tau)
        throttle, braking = self._longitudinal(m["longitudinal"], st, tau)
        return Inputs(clamp(steering, -1, 1), clamp(throttle, 0, 1), clamp(braking, 0, 1))

    def _steering(self, spec, st, tau):
        mode = spec["mode"]
        if mode == "path":
            return self.follower.steering(st)
        if mode == "hold":
            return self.start.steering
        if mode == "profile":
            return profile_value(spec, tau, self.start.steering)
        raise ValueError(f"unknown steering mode: {mode}")

    def _longitudinal(self, spec, st, tau):
        mode = spec["mode"]
        if mode == "speed":
            target = spec.get("speed", self.entry_speed) + spec.get("accel", 0.0) * tau
            return self.speed_ctl.update(self.dt, target, st.speed)
        if mode == "hold":
            return self.start.throttle, 0.0
        if mode == "pedals":
            thr = profile_value(spec.get("throttle", 0.0), tau, self.start.throttle)
            brk = profile_value(spec.get("braking", 0.0), tau, self.start.braking)
            return thr, brk
        raise ValueError(f"unknown longitudinal mode: {mode}")

    def _manoeuvre_check(self, st):
        m = self.run["manoeuvre"]
        stop = self.run["stop"]
        t = st.t
        tau = t - self.phase_start
        if tau >= m["duration"]:
            return self._finish(t, "duration")
        if abs(st.roll) > stop["max_roll"]:
            return self._finish(t, "rollover")
        if st.speed > stop["min_speed_for_slip"]:
            beta = math.atan2(st.vy, max(1e-6, abs(st.vx)))
            if abs(beta) > stop["max_sideslip"]:
                return self._finish(t, "spin")
        if m["steering"]["mode"] == "path":
            if abs(self.follower.lateral_error(st)) > stop["max_path_error"]:
                return self._finish(t, "off_path")
            path = self.follower.path
            if hasattr(path, "length") and self.follower.s is not None \
                    and self.follower.s >= path.length:
                return self._finish(t, "path_end")
        if tau > 0.5 and st.speed < stop["stopped_speed"]:
            if self._stopped_since is None:
                self._stopped_since = t
            if t - self._stopped_since >= stop["stopped_time"]:
                return self._finish(t, "stopped")
        else:
            self._stopped_since = None
