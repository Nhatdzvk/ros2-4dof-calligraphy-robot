"""Cartesian pen commands in paper millimetres, converted to joint references at 500 Hz."""

from dataclasses import dataclass

import numpy as np

# Per-joint simulation limits from configs/robot_4dof_dh.yaml.
MAX_SPEED = 2.5
MAX_ACCEL = 8.0
CLEARANCE = 10.0
# Curve timing parameters for the simulated brush (mm, s). Joint limits
# are checked separately after solving IK at the actual physics timestep.
DRAW_SPEED = 55.0
TANGENTIAL_ACCEL = 70.0
NORMAL_ACCEL = 40.0
CORNER_ANGLE = np.deg2rad(25)
SAMPLE_MM = 0.15
SHAPES = (
    "line",
    "square",
    "rectangle",
    "circle",
    "ellipse",
    "figure-eight",
    "spiral",
    "bezier",
    "pressure",
    "polyline",
    "continuous",
)


@dataclass
class Plan:
    xyz: np.ndarray  # world metres
    phase: np.ndarray
    q: np.ndarray
    dq: np.ndarray
    # Optional per-sample information for the calligraphy log.
    brush_phase: np.ndarray | None = None


def quintic(u):
    return u**3 * (10 + u * (-15 + 6 * u))


def _stroke_runs(points):
    """Remove duplicates and redundant subdivisions. Split only at hard corners."""
    points = points[np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-9]]
    if len(points) < 2:
        return
    edges = np.diff(points, axis=0)
    unit = edges / np.linalg.norm(edges, axis=1)[:, None]
    turn = np.linalg.norm(np.diff(unit, axis=0), axis=1)
    corners = np.flatnonzero(turn >= 2 * np.sin(CORNER_ANGLE / 2)) + 1
    keep = np.r_[True, turn > 1e-10, True]
    start = 0
    for end in np.r_[corners, len(points) - 1]:
        yield points[start : end + 1][keep[start : end + 1]]
        start = end


def _hermite(points):
    """Cubic interpolation through knots with a common tangent at every join."""
    edge = np.diff(points, axis=0)
    ds = np.linalg.norm(edge, axis=1)
    direction = edge / ds[:, None]
    weight = ds[:-1, None] / (ds[:-1] + ds[1:])[:, None]
    middle = direction[:-1] + weight * np.diff(direction, axis=0)
    # Extrapolate endpoint tangents instead of using the first/last chord,
    # which cuts into circular arcs during acceleration and braking.
    tangent = np.vstack((2 * direction[0] - middle[0], middle, 2 * direction[-1] - middle[-1]))
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    # A change in indentation must not overshoot the two commanded depths.
    for slopes, limits in ((tangent[:-1, 2], direction[:, 2]), (tangent[1:, 2], direction[:, 2])):
        slopes[:] = np.sign(limits) * np.clip(np.sign(limits) * slopes, 0, 2 * np.abs(limits))

    def evaluate(i, f):
        f = f[:, None]
        return (
            points[i]
            + f * f * (3 - 2 * f) * edge[i]
            + ds[i, None] * f * (1 - f) * ((1 - f) * tangent[i] - f * tangent[i + 1])
        )

    return ds, direction, evaluate


def _timed_curve(points):
    """Return duration and an interpolator for a smooth run between stops."""
    # Keep smoothing local on long, nearly straight polyline segments.
    lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    if lengths.max() > 5:
        knots = np.r_[0, np.ceil(lengths / 5).astype(int).cumsum()]
        points = np.column_stack([np.interp(np.arange(knots[-1] + 1), knots, c) for c in points.T])
    ds, direction, evaluate = _hermite(points)
    # Sample the interpolating curve, not the polygon edges. Otherwise the
    # measured curvature would spike at every knot of a sparse circular arc.
    if ds.max() > SAMPLE_MM:
        counts = np.ceil(ds / SAMPLE_MM).astype(int)
        knots = np.r_[0, counts.cumsum()]
        i = np.repeat(np.arange(len(ds)), counts)
        f = (np.arange(len(i)) - knots[i]) / counts[i]
        dense = np.vstack((evaluate(i, f), points[-1]))
        ds, direction, evaluate = _hermite(dense)
    s = np.r_[0.0, ds.cumsum()]

    # v² * curvature <= normal acceleration. Limit acceleration both forward
    # and backward so the brush starts braking before each tight turn.
    curvature = 2 * np.linalg.norm(np.diff(direction, axis=0), axis=1) / (ds[1:] + ds[:-1])
    vmax2 = np.minimum(DRAW_SPEED**2, NORMAL_ACCEL / np.maximum(curvature, 1e-12))
    v2 = np.r_[0.0, vmax2, 0.0]
    ramp = 2 * TANGENTIAL_ACCEL * s
    v2 = np.minimum.accumulate(v2 - ramp) + ramp
    v2 = np.minimum.accumulate((v2 + ramp)[::-1])[::-1] - ramp
    speed = np.sqrt(np.maximum(v2, 0))
    intervals = 2 * ds / (speed[:-1] + speed[1:])
    time = np.r_[0.0, intervals.cumsum()]

    def sample(u):
        t = u * time[-1]
        i = np.searchsorted(time, t, side="right").clip(1, len(time) - 1) - 1
        elapsed = t - time[i]
        accel = (speed[i + 1] - speed[i]) / intervals[i]
        # Integrate constant tangential acceleration, then interpolate at
        # that arc distance with shared first derivatives on both sides.
        f = ((speed[i] + 0.5 * accel * elapsed) * elapsed / ds[i]).clip(0, 1)
        return evaluate(i, f)

    return time[-1], sample


class Drawing:
    """Build a sequence of complete strokes. Positive depth presses into the sheet."""

    def __init__(self, arm, home, dt):
        self.arm = arm
        self.home = arm.base_to_paper(home)
        self.cursor = self.home.copy()
        self.dt = dt
        self.parts = []
        self.down = False
        self._stroke = []

    def _check_sheet(self, points):
        xy = points[..., :2]
        if (
            not np.isfinite(points).all()
            or np.any(xy < -1e-8)
            or np.any(xy > self.arm.paper_size + 1e-8)
        ):
            raise ValueError("Path outside the A4 sheet or non-finite")

    def _append(self, phase, curve, duration):
        if not np.isfinite(duration) or duration <= 0:
            raise ValueError("Invalid segment duration")
        for _ in range(5):
            steps = max(3, int(np.ceil(duration / self.dt)))
            points = curve(np.linspace(0, 1, steps + 1))
            self._check_sheet(points)
            if not np.allclose(points[0], self.cursor):
                raise ValueError("Discontinuous curve")
            xyz = self.arm.paper_to_base(points)
            q = self.arm.inverse_kinematics(xyz)
            dq = np.diff(q, axis=0) / self.dt
            ddq = np.diff(dq, axis=0) / self.dt
            scale = max(np.abs(dq).max() / MAX_SPEED, np.sqrt(np.abs(ddq).max() / MAX_ACCEL))
            if scale <= 0.95:
                self.parts.append((phase, xyz[:-1], q[:-1]))
                self.cursor = points[-1]
                return
            duration *= max(1.2, 1.1 * scale)
        raise ValueError("Unable to satisfy joint speed and acceleration limits")

    def _linear(self, phase, end, speed, minimum):
        start = self.cursor
        end = np.asarray(end)
        self._check_sheet(end)
        delta = end - start
        # The maximum derivative of the normalized quintic is 1.875.
        duration = max(minimum, 1.875 * np.linalg.norm(delta) / speed)
        self._append(phase, lambda u: start + quintic(u)[:, None] * delta, duration)

    def move_to(self, x, y):
        if self.down:
            raise ValueError("Lift the brush before travelling")
        self._linear("travel", [x, y, CLEARANCE], 180, 1.5)

    @staticmethod
    def _depth(value):
        if not 0 < value <= 0.55:
            raise ValueError("Expected brush depth in (0, 0.55] mm")
        return -value

    def pen_down(self, depth_mm=0.3):
        if self.down or not np.isclose(self.cursor[2], CLEARANCE):
            raise ValueError("Call move_to before pen_down")
        self._linear("lower", [*self.cursor[:2], self._depth(depth_mm)], 25, 0.8)
        self.down = True
        self._stroke = [self.cursor[None, :]]

    def pen_up(self):
        if self.down:
            # Plan the complete stroke with look-ahead before lifting.
            for run in _stroke_runs(np.vstack(self._stroke)):
                if len(run) == 2:
                    self._linear("draw", run[-1], DRAW_SPEED, 0.6)
                else:
                    duration, sample = _timed_curve(run)
                    self._append("draw", sample, duration)
            self._stroke.clear()
            self._linear("lift", [*self.cursor[:2], CLEARANCE], 25, 0.8)
            self.down = False

    def _queue(self, points):
        self._check_sheet(points)
        self._stroke.append(points)

    def line_to(self, x, y, depth_mm=None):
        if not self.down:
            raise ValueError("Lower the brush before drawing")
        z = self._stroke[-1][-1, 2] if depth_mm is None else self._depth(depth_mm)
        self._queue(np.array([[x, y, z]], dtype=float))

    def polyline(self, points, depth_mm=0.3):
        if len(points) < 2:
            raise ValueError("Polyline requires at least two points")
        self.move_to(*points[0])
        self.pen_down(depth_mm)
        for p in points[1:]:
            self.line_to(*p)
        self.pen_up()

    def pressure_stroke(self, xy_mm, depths_mm):
        """One pen-down path with a commanded indentation at every sample."""
        xy = np.asarray(xy_mm, dtype=float)
        depths = np.asarray(depths_mm, dtype=float)
        if xy.ndim != 2 or xy.shape[1] != 2 or len(xy) < 2 or depths.shape != (len(xy),):
            raise ValueError("Expected at least two XY samples and one depth per sample")
        if not np.all((depths > 0) & (depths <= 0.55)):
            raise ValueError("Expected brush depths in (0, 0.55] mm")
        self._check_sheet(xy)
        if not np.any(np.linalg.norm(np.diff(xy, axis=0), axis=1) > 1e-9):
            raise ValueError("Empty brush stroke")
        self.move_to(*xy[0])
        self.pen_down(depths[0])
        self._queue(np.column_stack((xy[1:], -depths[1:])))
        self.pen_up()

    def rectangle(self, x, y, width, height):
        self.polyline([(x, y), (x + width, y), (x + width, y + height), (x, y + height), (x, y)])

    def _curve(self, xy):
        probe = xy(np.linspace(0, 1, 257))
        self._check_sheet(probe)
        peak = np.linalg.norm(np.diff(probe, axis=0), axis=1).max() * 256
        steps = max(256, int(np.ceil(peak / SAMPLE_MM)))
        points = xy(np.linspace(0, 1, steps + 1))
        self.move_to(*points[0])
        self.pen_down()
        self._queue(np.column_stack((points[1:], np.full(steps, self.cursor[2]))))
        self.pen_up()

    def ellipse(self, cx, cy, rx, ry):
        self._curve(
            lambda u: np.column_stack(
                [cx + rx * np.cos(2 * np.pi * u), cy + ry * np.sin(2 * np.pi * u)]
            )
        )

    def circle(self, cx, cy, radius):
        self.ellipse(cx, cy, radius, radius)

    def figure_eight(self, cx, cy, rx, ry):
        self._curve(
            lambda u: np.column_stack(
                [cx + rx * np.sin(2 * np.pi * u), cy + ry * np.sin(4 * np.pi * u)]
            )
        )

    def spiral(self, cx, cy, radius, turns):
        self._curve(
            lambda u: np.column_stack(
                [
                    cx + radius * u * np.cos(turns * 2 * np.pi * u),
                    cy + radius * u * np.sin(turns * 2 * np.pi * u),
                ]
            )
        )

    def bezier_to(self, p1, p2, p3):
        """Append a cubic from the current point, keeping the brush down."""
        if not self.down:
            raise ValueError("Lower the brush before drawing")
        start = self._stroke[-1][-1]
        control = np.array([start[:2], p1, p2, p3], dtype=float)
        # Reject impossible curves before allocating a dense grid. Controls
        # may lie outside the sheet if the curve itself stays inside.
        if control.shape != (4, 2) or not np.isfinite(control).all():
            raise ValueError("Expected finite 2D control points")
        probe = np.array([[8, 12, 6, 1], [1, 6, 12, 8]]) @ control / 27
        self._check_sheet(probe)
        peak = 3 * np.linalg.norm(np.diff(control, axis=0), axis=1).max()
        steps = max(3, int(np.ceil(peak / SAMPLE_MM)))
        u = np.linspace(0, 1, steps + 1)[1:]
        v = 1 - u
        weights = np.column_stack([v**3, 3 * v * v * u, 3 * v * u * u, u**3])
        self._queue(np.column_stack((weights @ control, np.full(steps, start[2]))))

    def bezier(self, p0, p1, p2, p3):
        self.move_to(*p0)
        self.pen_down()
        self.bezier_to(p1, p2, p3)
        self.pen_up()

    def finish(self):
        self.pen_up()
        if not any(name == "draw" for name, _, _ in self.parts):
            raise ValueError("Drawing contains no strokes")
        self._linear("travel", self.home, 180, 1.5)
        phases = np.concatenate([np.full(len(x), name) for name, x, _ in self.parts])
        xyz = np.vstack([x for _, x, _ in self.parts])
        q = np.vstack([angles for _, _, angles in self.parts])
        dq = np.gradient(q, self.dt, axis=0)
        if (
            np.any(self.arm.check_singularity(q))
            or np.abs(dq).max() > MAX_SPEED
            or np.abs(np.diff(dq, axis=0)).max() / self.dt > MAX_ACCEL
        ):
            raise ValueError("Invalid joint trajectory at segment transition")
        return Plan(xyz, phases, q, dq)


def make_plan(brush, shape):
    """One sheet per preset. The rectangle leaves a 10 mm margin."""
    pen = Drawing(brush.arm, brush.home, brush.model.opt.timestep)
    if shape == "line":
        pen.polyline([(55, 148.5), (155, 148.5)])
    elif shape == "square":
        pen.rectangle(55, 98.5, 100, 100)
    elif shape == "rectangle":
        pen.rectangle(10, 10, 190, 277)
    elif shape == "circle":
        pen.circle(105, 148.5, 40)
    elif shape == "ellipse":
        pen.ellipse(105, 148.5, 70, 40)
    elif shape == "figure-eight":
        pen.figure_eight(105, 148.5, 70, 50)
    elif shape == "spiral":
        pen.spiral(105, 148.5, 70, 3)
    elif shape == "bezier":
        pen.bezier((25, 75), (35, 295), (175, 2), (185, 222))
    elif shape == "pressure":
        for y, start, end in [(208.5, 0.16, 0.16), (148.5, 0.50, 0.50), (88.5, 0.55, 0.12)]:
            pen.move_to(35, y)
            pen.pen_down(start)
            pen.line_to(175, y, end)
            pen.pen_up()
    elif shape == "polyline":
        pen.polyline([(35, 90), (35, 205), (105, 90), (175, 205), (175, 90)])
    elif shape == "continuous":
        pen.move_to(30, 95)
        pen.pen_down()
        pen.bezier_to((70, 95), (155, 245), (105, 245))
        pen.bezier_to((55, 245), (65, 70), (115, 70))
        pen.bezier_to((145, 70), (155, 120), (180, 120))
        pen.pen_up()
    else:
        raise ValueError(f"Unknown shape {shape}")
    return pen.finish()
