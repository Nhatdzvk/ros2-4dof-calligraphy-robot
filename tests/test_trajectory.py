"""Integration tests with the actual soft-contact model, no display required."""

import csv
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from brush_demo import Brush
from geometry_demo import execute
from trajectory import Drawing, MAX_ACCEL, MAX_SPEED, SHAPES, make_plan


class TrajectoryTest(unittest.TestCase):
    def test_collinear_subdivisions_and_duplicates(self):
        brush = Brush()
        dt = brush.model.opt.timestep
        reference = make_plan(brush, "line")
        for count in (10, 100, 1000):
            pen = Drawing(brush.arm, brush.home, dt)
            points = [(x, 148.5) for x in np.linspace(55, 155, count + 1)]
            points.insert(1, points[0])
            pen.polyline(points)
            plan = pen.finish()
            np.testing.assert_array_equal(plan.phase, reference.phase)
            np.testing.assert_allclose(plan.xyz, reference.xyz, atol=1e-12)

    def test_one_stroke_across_bezier_joins(self):
        brush = Brush()
        dt = brush.model.opt.timestep
        plan = make_plan(brush, "continuous")
        phases = plan.phase[np.r_[True, plan.phase[1:] != plan.phase[:-1]]]
        self.assertEqual(list(phases), ["travel", "lower", "draw", "lift", "travel"])
        xy = brush.arm.base_to_paper(plan.xyz[plan.phase == "draw"])[:, :2]
        velocity = np.gradient(xy, dt, axis=0)
        with TemporaryDirectory() as folder:
            output = Path(folder) / "continuous"
            report = execute(brush, plan, output=output)
            self.assertEqual(report["strokes"], 1)
            with output.with_suffix(".csv").open() as stream:
                samples = [row for row in csv.DictReader(stream) if row["phase"] == "draw"]
        for join in ([105, 245], [115, 70]):
            dist = np.linalg.norm(xy - join, axis=1)
            i = dist.argmin()
            self.assertLess(dist[i], 0.06)
            self.assertGreater(np.linalg.norm(velocity[i]), 15)
            self.assertLess(np.linalg.norm(velocity[i + 1] - velocity[i - 1]), 1)
            for row in samples[i - 5 : i + 6]:
                self.assertGreater(float(row["speed_xy_actual_mm_s"]), 15)
                self.assertGreater(float(row["contact_force_N"]), 0)

    def test_speed_depends_on_curvature(self):
        brush = Brush()
        plan = make_plan(brush, "ellipse")
        xy = brush.arm.base_to_paper(plan.xyz[plan.phase == "draw"])[:, :2]
        speed = np.linalg.norm(np.gradient(xy, brush.model.opt.timestep, axis=0), axis=1)
        tight = xy[:, 0].argmin()
        gentle = xy[:, 1].argmin()
        self.assertGreater(speed[tight], 0)
        self.assertLess(speed[tight], 0.75 * speed[gentle])

    def test_sampled_arc_has_no_stops(self):
        brush = Brush()
        dt = brush.model.opt.timestep
        times = []
        for count in (50, 100, 1000):
            u = np.linspace(0, np.pi, count + 1)
            pen = Drawing(brush.arm, brush.home, dt)
            pen.polyline(np.column_stack([105 + 50 * np.cos(u), 148.5 + 50 * np.sin(u)]))
            plan = pen.finish()
            xy = brush.arm.base_to_paper(plan.xyz[plan.phase == "draw"])[:, :2]
            times.append(len(xy) * dt)
            speed = np.linalg.norm(np.gradient(xy, dt, axis=0), axis=1)
            self.assertGreater(speed[len(xy) // 4 : 3 * len(xy) // 4].min(), 40)
            radius = np.linalg.norm(xy - [105, 148.5], axis=1)
            self.assertLess(np.abs(radius - 50).max(), 0.01)
        self.assertLess(max(times) - min(times), 0.05)

    def test_corner_and_reversal_keep_contact_phase(self):
        brush = Brush()
        dt = brush.model.opt.timestep
        pen = Drawing(brush.arm, brush.home, dt)
        pen.polyline([(60, 80), (110, 80), (110, 120), (110, 80)])
        plan = pen.finish()
        draw = np.flatnonzero(plan.phase == "draw")
        self.assertTrue(np.all(np.diff(draw) == 1))
        xy = brush.arm.base_to_paper(plan.xyz[draw])[:, :2]
        for corner in ([110, 80], [110, 120]):
            dist = np.linalg.norm(xy - corner, axis=1)
            i = dist.argmin()
            self.assertLess(dist[i], 1e-8)
            self.assertLess(np.linalg.norm(xy[i + 1] - xy[i - 1]) / (2 * dt), 0.01)

    def test_mixed_segments_inherit_depth_until_finish(self):
        brush = Brush()
        pen = Drawing(brush.arm, brush.home, brush.model.opt.timestep)
        with self.assertRaises(ValueError):
            pen.bezier_to((80, 90), (100, 110), (120, 110))
        pen.move_to(40, 90)
        pen.pen_down(0.15)
        pen.line_to(70, 90, 0.45)
        pen.bezier_to((80, 90), (100, 110), (120, 110))
        pen.line_to(160, 110)
        plan = pen.finish()
        xyz = brush.arm.base_to_paper(plan.xyz[plan.phase == "draw"])
        self.assertTrue(np.all((-0.45001 <= xyz[:, 2]) & (xyz[:, 2] <= -0.14999)))
        np.testing.assert_allclose(xyz[xyz[:, 0] >= 70, 2], -0.45, atol=1e-7)

    def test_invalid_commands(self):
        brush = Brush()
        pen = Drawing(brush.arm, brush.home, brush.model.opt.timestep)
        with self.assertRaises(ValueError):
            pen.line_to(55, 90)
        with self.assertRaises(ValueError):
            pen.move_to(-1, 90)
        pen.move_to(60, 90)
        with self.assertRaises(ValueError):
            pen.pen_down(1.2)
        pen.pen_down()
        with self.assertRaises(ValueError):
            pen.move_to(80, 110)
        with self.assertRaises(ValueError):
            pen.line_to(60, 300)
        with self.assertRaises(ValueError):
            pen.bezier_to((80, 90), (110, 120), (250, 150))
        with self.assertRaises(ValueError):
            pen.bezier_to((np.nan, 90), (110, 120), (150, 150))

    def test_circle_and_rectangle_dimensions(self):
        brush = Brush()
        circle = make_plan(brush, "circle")
        points = brush.arm.base_to_paper(circle.xyz[circle.phase == "draw"])
        radius = np.linalg.norm(points[:, :2] - [105, 148.5], axis=1)
        np.testing.assert_allclose(radius, 40, atol=1e-8)
        np.testing.assert_allclose(points[:, 2], -0.3, atol=1e-8)
        frame = make_plan(brush, "rectangle")
        border = brush.arm.base_to_paper(frame.xyz[frame.phase == "draw"])[:, :2]
        np.testing.assert_allclose(border.min(axis=0), [10, 10])
        np.testing.assert_allclose(border.max(axis=0), [200, 287])

    def test_all_shapes_in_mujoco(self):
        for name in SHAPES:
            with self.subTest(shape=name):
                brush = Brush()
                dt = brush.model.opt.timestep
                plan = make_plan(brush, name)
                pose = brush.arm.forward_kinematics(plan.q)
                np.testing.assert_allclose(pose[:, :3], plan.xyz, atol=1e-9)
                np.testing.assert_allclose(pose[:, 3], -np.pi / 2)
                self.assertLessEqual(abs(plan.dq).max(), MAX_SPEED)
                self.assertLessEqual(abs(np.diff(plan.dq, axis=0)).max() / dt, MAX_ACCEL)
                report = execute(brush, plan)
                self.assertTrue(report["passed"], report)
                self.assertEqual(report["contact_fraction"], 1.0)
                ink = brush.image[:, :, 0] < 255
                self.assertFalse(ink[:10].any() or ink[-10:].any())
                if name == "pressure":
                    bands = np.split(ink, 3)
                    self.assertFalse(ink[300:400].any() or ink[490:590].any())
                    self.assertGreater(bands[1].sum(), bands[0].sum())
                    self.assertGreater(bands[2][:, 140].sum(), bands[2][:, 480].sum())
                if name == "circle":
                    y, x = np.where(ink)
                    radii = np.hypot(x - 314.5, y - 445) / 3
                    self.assertLess(abs(radii - 40).max(), 4)

    def test_csv_at_same_physics_sample(self):
        brush = Brush()
        plan = make_plan(brush, "line")
        with TemporaryDirectory() as folder:
            output = Path(folder) / "line"
            report = execute(brush, plan, output=output)
            self.assertTrue(output.with_suffix(".png").read_bytes().startswith(b"\x89PNG"))
            with output.with_suffix(".csv").open() as stream:
                rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), len(plan.q))
        self.assertEqual(float(rows[0]["time_s"]), 0)
        self.assertEqual(report["strokes"], 1)
        self.assertAlmostEqual(report["draw_duration_s"], 3.41)
        for field in ("speed_xy_ref_mm_s", "speed_xy_actual_mm_s"):
            self.assertGreater(max(float(row[field]) for row in rows), 50)
        q = np.array([[float(row[f"q{i}_rad"]) for i in range(1, 5)] for row in rows])
        xyz = np.array([[float(row[f"{axis}_actual_m"]) for axis in "xyz"] for row in rows])
        np.testing.assert_allclose(brush.arm.forward_kinematics(q)[:, :3], xyz, atol=1e-9)
        draw = plan.phase == "draw"
        error = (xyz[draw, :2] - plan.xyz[draw, :2]) * 1000
        self.assertAlmostEqual(
            np.sqrt(np.mean((error**2).sum(axis=1))), report["xy_rmse_mm"], places=6
        )
        self.assertTrue(
            all(float(row["contact_force_N"]) == 0 for row in rows if row["phase"] == "travel")
        )


if __name__ == "__main__":
    unittest.main()
