"""Compare the analytical 4R model with the compiled MuJoCo model."""

from pathlib import Path
import sys
import unittest

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from brush_demo import load_model
from kinematics import Kinematics, VERTICAL


class KinematicsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = load_model()
        cls.arm = Kinematics(cls.model)
        cls.q = np.random.default_rng(2026).uniform(*cls.arm.limits.T, size=(1000, 4))

    def test_fk_and_jacobian_against_mujoco(self):
        m = self.model
        d = mj.MjData(m)
        site = m.site("brush_tip").id
        linear = np.empty((3, 4))
        angular = np.empty_like(linear)
        for q in self.q:
            d.qpos[:] = q
            mj.mj_forward(m, d)
            xyzphi = self.arm.forward_kinematics(q)
            self.assertLess(np.linalg.norm(d.site_xpos[site] - xyzphi[:3]), 1e-6)
            yaw, phi = q[0], xyzphi[3]
            axis = [np.cos(yaw) * np.cos(phi), np.sin(yaw) * np.cos(phi), np.sin(phi)]
            np.testing.assert_allclose(d.site_xmat[site].reshape(3, 3)[:, 0], axis, atol=1e-10)
            mj.mj_jacSite(m, d, linear, angular, site)
            pitch_rate = [np.sin(yaw), -np.cos(yaw), 0] @ angular
            np.testing.assert_allclose(
                self.arm.jacobian(q), np.vstack([linear, pitch_rate]), atol=1e-10
            )

    def test_central_differences(self):
        fk = self.arm.forward_kinematics
        delta = 1e-6 * np.eye(4)
        for q in self.q:
            numeric = (fk(q + delta) - fk(q - delta)).T / 2e-6
            np.testing.assert_allclose(self.arm.jacobian(q), numeric, atol=1e-5, rtol=0)

    def test_variable_pitch_ik(self):
        pose = self.arm.forward_kinematics(self.q)
        recovered = self.arm.inverse_kinematics(pose[:, :3], pose[:, 3])
        self.assertTrue(self.arm.check_joint_limits(recovered).all())
        np.testing.assert_allclose(self.arm.forward_kinematics(recovered), pose, atol=1e-9)

    def test_paper_workspace(self):
        arm = self.arm
        np.testing.assert_allclose(arm.paper_to_base([105, 148.5, 0]), [0.28, 0, 0.0008])
        for height in (0, 10, -0.55):
            paper = np.array(
                [[x, y, height] for x in np.linspace(0, 210, 43) for y in np.linspace(0, 297, 61)]
            )
            target = arm.paper_to_base(paper)
            np.testing.assert_allclose(arm.base_to_paper(target), paper, atol=1e-10)
            q = arm.inverse_kinematics(target)
            self.assertTrue(arm.check_joint_limits(q).all())
            self.assertFalse(arm.check_singularity(q).any())
            pose = arm.forward_kinematics(q)
            self.assertLess(np.linalg.norm(pose[:, :3] - target, axis=1).max(), 1e-6)
            np.testing.assert_allclose(pose[:, 3], VERTICAL)

    def test_rejections(self):
        self.assertTrue(self.arm.check_singularity([0, 0, 0, 0]))
        self.assertTrue(self.arm.check_singularity([0, np.pi / 2, np.pi, 0]))
        self.assertFalse(self.arm.check_joint_limits([0, 0, 0, 0]))
        self.assertTrue(self.arm.is_reachable([0.28, 0, 0.0008]))
        for xyz in ([0, 0, 0.1], [1, 0, 0], [0.469, 0, 0.01], [np.nan, 0, 0]):
            self.assertFalse(self.arm.is_reachable(xyz))
            with self.assertRaises(ValueError):
                self.arm.inverse_kinematics(xyz)


if __name__ == "__main__":
    unittest.main()
