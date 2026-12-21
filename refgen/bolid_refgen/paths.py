"""Reference paths for the closed-loop drivers.

A path is a curve on the ground plane, parametrised by arc length `s`. It can
project a point onto itself and give the point at a distance along it. Paths
are pure Python so drivers can be tested without any simulator.
"""

import bisect
import math


class Line:
    """Infinite straight line through (x0, y0) with heading `heading`."""

    def __init__(self, x0=0.0, y0=0.0, heading=0.0):
        self.x0, self.y0, self.heading = x0, y0, heading
        self._c, self._s = math.cos(heading), math.sin(heading)

    def project(self, x, y, hint=None):
        return (x - self.x0) * self._c + (y - self.y0) * self._s

    def point(self, s):
        return self.x0 + s * self._c, self.y0 + s * self._s

    def heading_at(self, s):
        return self.heading

    def lateral_error(self, x, y, hint=None):
        """Signed distance of (x, y) from the path, positive to the left."""
        return -(x - self.x0) * self._s + (y - self.y0) * self._c


class Circle:
    """Circle of `radius` entered at (x0, y0) with heading `heading`.

    `direction` is "left" (counter-clockwise) or "right" (clockwise).
    """

    def __init__(self, radius, direction="left", x0=0.0, y0=0.0, heading=0.0):
        if radius <= 0:
            raise ValueError("radius must be positive")
        if direction not in ("left", "right"):
            raise ValueError("direction must be 'left' or 'right'")
        self.radius = radius
        self.sign = 1.0 if direction == "left" else -1.0
        self.heading = heading
        # Centre lies on the inside, perpendicular to the entry heading.
        self.cx = x0 - self.sign * radius * math.sin(heading)
        self.cy = y0 + self.sign * radius * math.cos(heading)
        self._phi0 = math.atan2(y0 - self.cy, x0 - self.cx)

    def _angle(self, s):
        return self._phi0 + self.sign * s / self.radius

    def project(self, x, y, hint=None):
        phi = math.atan2(y - self.cy, x - self.cx)
        d = self.sign * (phi - self._phi0)
        s = d * self.radius
        # Unwrap so arc length grows continuously with the laps driven.
        if hint is not None:
            lap = 2 * math.pi * self.radius
            s += round((hint - s) / lap) * lap
        return s

    def point(self, s):
        a = self._angle(s)
        return self.cx + self.radius * math.cos(a), self.cy + self.radius * math.sin(a)

    def heading_at(self, s):
        return self._angle(s) + self.sign * math.pi / 2

    def lateral_error(self, x, y, hint=None):
        r = math.hypot(x - self.cx, y - self.cy)
        return self.sign * (self.radius - r)


class Polyline:
    """Open polyline, extended by a straight line past its last point."""

    def __init__(self, points):
        if len(points) < 2:
            raise ValueError("a polyline needs at least two points")
        self.points = [tuple(map(float, p)) for p in points]
        self.s = [0.0]
        for (x0, y0), (x1, y1) in zip(self.points, self.points[1:]):
            self.s.append(self.s[-1] + math.hypot(x1 - x0, y1 - y0))
        self.length = self.s[-1]

    def _segment(self, i):
        (x0, y0), (x1, y1) = self.points[i], self.points[i + 1]
        ds = self.s[i + 1] - self.s[i]
        return x0, y0, (x1 - x0) / ds, (y1 - y0) / ds

    def project(self, x, y, hint=None):
        n = len(self.points) - 1
        if hint is None:
            lo, hi = 0, n
        else:
            i = max(0, min(n - 1, bisect.bisect_right(self.s, hint) - 1))
            lo, hi = max(0, i - 20), min(n, i + 20)
        best, best_d = 0.0, math.inf
        for i in range(lo, hi):
            x0, y0, ux, uy = self._segment(i)
            seg = self.s[i + 1] - self.s[i]
            t = (x - x0) * ux + (y - y0) * uy
            lo_t = -math.inf if i == 0 else 0.0
            hi_t = math.inf if i == n - 1 else seg
            t_clamped = min(max(t, lo_t), hi_t)
            px, py = x0 + t_clamped * ux, y0 + t_clamped * uy
            d = math.hypot(x - px, y - py)
            if d < best_d:
                best, best_d = self.s[i] + t_clamped, d
        return best

    def point(self, s):
        n = len(self.points) - 1
        i = max(0, min(n - 1, bisect.bisect_right(self.s, s) - 1))
        x0, y0, ux, uy = self._segment(i)
        t = s - self.s[i]
        return x0 + t * ux, y0 + t * uy

    def heading_at(self, s):
        n = len(self.points) - 1
        i = max(0, min(n - 1, bisect.bisect_right(self.s, s) - 1))
        _, _, ux, uy = self._segment(i)
        return math.atan2(uy, ux)

    def lateral_error(self, x, y, hint=None):
        s = self.project(x, y, hint)
        px, py = self.point(s)
        h = self.heading_at(s)
        return -(x - px) * math.sin(h) + (y - py) * math.cos(h)


def lane_change_points(offset=3.5, entry=15.0, change_out=30.0, hold=25.0,
                       change_back=25.0, exit_=30.0, spacing=0.25):
    """Centreline of a double lane change in the local frame (start at 0, 0).

    The default lengths follow the section lengths of the usual severe lane
    change test track (entry, lane change, side lane, lane change back,
    exit). Lateral transitions are cosine blends so the path is smooth.
    """
    pts = []
    x = 0.0
    total = entry + change_out + hold + change_back + exit_
    while x <= total + 1e-9:
        if x < entry:
            y = 0.0
        elif x < entry + change_out:
            u = (x - entry) / change_out
            y = offset * (1 - math.cos(math.pi * u)) / 2
        elif x < entry + change_out + hold:
            y = offset
        elif x < entry + change_out + hold + change_back:
            u = (x - entry - change_out - hold) / change_back
            y = offset * (1 + math.cos(math.pi * u)) / 2
        else:
            y = 0.0
        pts.append((x, y))
        x += spacing
    return pts


def transform_points(points, x0, y0, heading):
    c, s = math.cos(heading), math.sin(heading)
    return [(x0 + c * px - s * py, y0 + s * px + c * py) for px, py in points]


def build(spec, x0=0.0, y0=0.0, heading=0.0):
    """Build a path from a catalogue spec, anchored at a pose."""
    kind = spec.get("type", "straight")
    if kind == "straight":
        return Line(x0, y0, heading)
    if kind == "circle":
        return Circle(spec["radius"], spec.get("direction", "left"), x0, y0, heading)
    if kind == "lane_change":
        args = {k: spec[k] for k in ("offset", "entry", "change_out", "hold",
                                     "change_back") if k in spec}
        if "exit" in spec:
            args["exit_"] = spec["exit"]
        return Polyline(transform_points(lane_change_points(**args), x0, y0, heading))
    raise ValueError(f"unknown path type: {kind}")
