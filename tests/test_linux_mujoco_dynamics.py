"""Runs unchanged on Windows or Linux with the linux-sim extra installed."""

import hashlib
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pytest

pytest.importorskip("mujoco")
from robo_artist.bundle_io import load_trajectory_bundle
from robo_artist.config_loader import load_robot_config, load_brush_and_pen_config
from robo_artist.simulation.mujoco_runner import (
    MujocoClosedLoopRunner,
    verify_mjcf_kinematics_and_statics,
)

ROOT = Path(__file__).resolve().parents[1]
MJCF = ROOT / "assets/mjcf/arm_4dof_calligraphy.xml"
URDF = ROOT / "assets/urdf/arm_4dof_calligraphy.urdf"
CFG = load_robot_config(ROOT / "configs/robot_4dof_dh.yaml")


def test_compiled_model_statics_and_negative_control(tmp_path):
    rng = np.random.default_rng(17)
    qs = rng.uniform(
        [link.q_min_rad for link in CFG.links],
        [link.q_max_rad for link in CFG.links],
        (50, 4),
    )
    errors = verify_mjcf_kinematics_and_statics(
        MJCF, URDF, CFG, np.vstack(([0, 0, 0, 0], qs))
    )
    assert errors["tcp_m"] < 1e-5 and errors["gravity_nm"] < 1e-6
    tree = ET.parse(URDF)
    tree.find("link/inertial/mass").set("value", "8.0")
    bad = tmp_path / "bad.urdf"
    tree.write(bad)
    with pytest.raises(ValueError, match="mass_kg"):
        verify_mjcf_kinematics_and_statics(MJCF, bad, CFG, qs[:1])


@pytest.mark.parametrize(
    "bundle,tool_index", [("calligraphy_tam", 0), ("portrait_demo", 1)]
)
def test_verified_bundle_identical_at_both_speeds(bundle, tool_index):
    plan, cal, traj = load_trajectory_bundle(ROOT / "assets/bundles_verified" / bundle)
    tool = load_brush_and_pen_config(ROOT / "configs/brush_and_pen.yaml")[tool_index]
    results = []
    for speed in (1, 10):
        runner = MujocoClosedLoopRunner(MJCF, CFG, cal, traj, tool, plan.canvas_size_m)
        trace = hashlib.sha256()
        while runner.next_step <= runner.steps:
            for _ in range(min(10 * speed, runner.steps + 1 - runner.next_step)):
                sample = runner.step_pd_2ms(runner.next_step)
                row = [
                    sample.step_idx,
                    sample.t_s,
                    *sample.q_act_rad,
                    *sample.dq_act_radps,
                    *sample.p_act_base_m,
                    sample.is_contact_act,
                    sample.stroke_width_act_m,
                    runner.error_mm,
                ]
                trace.update(np.asarray(row, dtype="<f8").tobytes())
        assert runner.rmse_mm < 0.5
        assert runner.canvas.master.min() == 0 and runner.canvas.ink_version > 0
        results.append(
            (
                trace.hexdigest(),
                hashlib.sha256(runner.canvas.master).hexdigest(),
                runner.rmse_mm,
            )
        )
    assert results[0] == results[1]
    print(
        bundle,
        runner.next_step,
        "samples;",
        runner.rmse_mm,
        "mm RMSE; log/ink SHA256",
        *results[0][:2],
    )
