"""Full-rate data recording in the bridge, independent of ROS topic decimation."""

import json
from pathlib import Path

import numpy as np

from .motion import DT, save_ink
from geometry_demo import write_csv
from trajectory import Plan


class Recording:
    def __init__(self, root, run_id, brush, q, dq, tick):
        self.path = Path(root).expanduser() / run_id
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.tick = tick
        self.ref = brush.arm.forward_kinematics(q)[:, :3]
        # Standard FollowJointTrajectory has no pen flags. Detect strokes
        # from the commanded tip height and horizontal motion.
        z = self.ref[:, 2]
        writing = (z <= brush.arm.origin[2]) & (
            np.linalg.norm(np.gradient(self.ref[:, :2], DT, axis=0), axis=1) > 1e-7
        )
        phase = np.where(
            writing,
            "draw",
            np.where(
                z > brush.arm.origin[2] + 0.009,
                "travel",
                np.where(np.gradient(z) < 0, "lower", "lift"),
            ),
        )
        self.plan = Plan(self.ref, phase, q, dq)
        self.actual = np.empty_like(self.ref)
        self.q, self.dq, self.ddq, self.tau = (np.empty_like(q) for _ in range(4))
        self.force = np.empty(len(q))
        self.count = 0

    def append(self, q, dq, data, force):
        i = self.count
        self.q[i], self.dq[i] = q, dq
        self.ddq[i], self.tau[i] = data.qacc, data.qfrc_actuator
        self.actual[i] = data.site("brush_tip").xpos
        self.force[i] = force
        self.count += 1

    def save(self, image, status):
        n = self.count
        result = dict(
            run_id=self.path.name,
            status=status,
            samples=n,
            start_sim_s=self.tick * DT,
            duration_s=n * DT,
        )
        if n:
            plan = Plan(self.ref[:n], self.plan.phase[:n], self.plan.q[:n], self.plan.dq[:n])
            delta = (self.actual[:n] - plan.xyz) * 1000
            error = np.column_stack((np.linalg.norm(delta[:, :2], axis=1), delta[:, 2]))
            speed = (
                np.column_stack(
                    [
                        1000 * np.linalg.norm(np.gradient(p[:, :2], DT, axis=0), axis=1)
                        for p in (plan.xyz, self.actual[:n])
                    ]
                )
                if n > 1
                else np.zeros((n, 2))
            )
            write_csv(
                self.path.with_suffix(".csv"),
                plan,
                DT,
                self.actual[:n],
                self.q[:n],
                self.dq[:n],
                self.ddq[:n],
                self.tau[:n],
                self.force[:n],
                error,
                speed,
            )
            draw = plan.phase == "draw"
            if draw.any():
                xy = error[draw, 0]
                result.update(
                    xy_rmse_mm=float(np.sqrt(np.mean(xy**2))),
                    xy_max_mm=float(xy.max()),
                    contact_fraction=float(np.mean(self.force[:n][draw] > 0)),
                )
            result.update(
                peak_speed_rad_s=float(np.max(abs(self.dq[:n]))),
                peak_accel_rad_s2=float(np.max(abs(self.ddq[:n]))),
                ink_during_travel=int(
                    np.count_nonzero((plan.phase == "travel") & (self.force[:n] > 0))
                ),
            )
        save_ink(self.path.with_suffix(".png"), image)
        self.path.with_suffix(".json").write_text(json.dumps(result, indent=2) + "\n")
        return result
