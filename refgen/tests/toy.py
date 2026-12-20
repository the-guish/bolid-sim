"""A toy backend for tests: kinematic bicycle with a first-order speed
response. Not a physics reference, only something drivers can steer."""

import math

from bolid_refgen.drivers import State

COLUMNS = ["t", "phase", "steering", "throttle", "braking", "x", "y", "yaw", "speed"]


class ToyBackend:
    name = "toy"
    columns = COLUMNS

    def __init__(self, vehicle_def, run):
        self.dt = run["step"]
        self.L = 2.5
        self.max_steer = 0.5
        self.t = 0.0
        self.x = self.y = self.yaw = 0.0
        self.v = 0.0
        self.accel_max = vehicle_def.get("accel_max", 4.0)
        self.brake_max = 9.0

    def wheelbase(self):
        return self.L

    def max_steer_angle(self):
        return self.max_steer

    def state(self):
        delta = getattr(self, "_delta", 0.0)
        r = self.v * math.tan(delta) / self.L
        return State(t=self.t, x=self.x, y=self.y, yaw=self.yaw, vx=self.v, vy=0.0,
                     yaw_rate=r, speed=self.v)

    def step(self, inp):
        self._delta = inp.steering * self.max_steer
        drag = 0.0005 * self.v * self.v
        a = inp.throttle * self.accel_max - inp.braking * self.brake_max - drag
        self.v = max(0.0, self.v + a * self.dt)
        self.yaw += self.v * math.tan(self._delta) / self.L * self.dt
        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt
        self.t += self.dt

    def tire_forces(self):
        return [(0.0, 0.0, 4000.0)] * 4

    def record(self, phase, inp):
        return [self.t, phase, inp.steering, inp.throttle, inp.braking,
                self.x, self.y, self.yaw, self.v]

    def info(self):
        return {"name": "toy", "version": "0", "step": self.dt}

    def params(self):
        return {"wheelbase": self.L}

    def source_files(self):
        return []
