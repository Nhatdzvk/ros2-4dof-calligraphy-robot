"""Regression checks for the A4 demo using the real model and physics engine."""
from pathlib import Path
import sys
import unittest

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from brush_demo import Brush, MODEL, PAPER, STROKES, vertical_ik


class BrushDemoTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.brush = Brush()
        cls.report = cls.brush.run()

    def test_original_dynamics(self):
        original = mj.MjModel.from_xml_path(str(MODEL))
        for field in ("body_mass", "body_inertia", "jnt_range", "actuator_forcerange",
                      "actuator_gainprm", "actuator_biasprm", "key_qpos"):
            np.testing.assert_allclose(getattr(self.brush.model, field), getattr(original, field))

    def test_hold_against_uncompensated_servo(self):
        m = self.brush.model
        d = mj.MjData(m)
        mj.mj_resetDataKeyframe(m, d, m.key("home").id)
        mj.mj_step(m, d, nstep=round(3 / m.opt.timestep))
        mj.mj_forward(m, d)
        self.assertGreater(self.brush.home[2] - d.site("brush_tip").xpos[2], 0.001)
        self.assertLess(self.report["home_drift_mm"], 0.1)

    def test_pressure_and_tracking(self):
        for i in range(1, 4):
            stroke = self.report[f"stroke{i}"]
            self.assertGreaterEqual(stroke["contact_fraction"], 0.99)
            self.assertGreater(stroke["mean_force_N"], 0)
            self.assertLess(stroke["xy_rmse_mm"], 0.5)
        self.assertGreater(self.report["stroke2"]["mean_force_N"],
                           self.report["stroke1"]["mean_force_N"])
        self.assertEqual(self.brush.data.ncon, 0)
        np.testing.assert_allclose(self.brush.data.site("brush_tip").xpos,
                                   self.brush.home, atol=1e-4)

    def test_ink_placement_width_and_lifts(self):
        # The texture is 3 pixels/mm. Check each centreline independently of paint().
        mask = self.brush.image[:, :, 0] < 255
        self.assertEqual(mask.shape, (891, 630))
        allowed = np.zeros_like(mask)
        widths = []
        for y, half, _, _ in STROKES:
            row, left, right = 445 - 3*y, 315 - 3*half, 315 + 3*half
            allowed[row-12:row+13, left-12:right+13] = True
            band = mask[row-12:row+13, left+4:right-4]
            self.assertTrue(band.any(axis=0).all(), "Broken stroke")
            widths.append(band.sum(axis=0))
        self.assertFalse(mask[~allowed].any(), "Ink outside the three strokes")
        self.assertGreater(np.median(widths[1]), np.median(widths[0]))
        self.assertGreater(widths[2][:50].mean(), widths[2][-50:].mean())

    def test_no_ink_while_hovering(self):
        brush = Brush()
        paper = brush.model.geom(PAPER)
        point = paper.pos + [0, 0, paper.size[2] + 0.002]
        q = vertical_ik(brush.model, point)
        brush.data.qpos[:] = q
        for _ in range(200):
            self.assertEqual(brush.step(q, np.zeros(4)), 0)
        self.assertTrue(np.all(brush.image == 255))
        self.assertFalse(brush.dirty)

    def test_unreachable_point(self):
        with self.assertRaises(ValueError):
            vertical_ik(self.brush.model, [1.0, 0, 0])


if __name__ == "__main__":
    unittest.main()
