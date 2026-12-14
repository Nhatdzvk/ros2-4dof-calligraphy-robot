#!/usr/bin/env python3
"""Open `assets/mjcf/arm_4dof_calligraphy.xml` in MuJoCo 3D Interactive Viewer.

Initializes the 4-DOF Cobot upright at keyframe `home` (`[0, +45, -90, -45] deg`) above the A4 sheet.
- Default mode: Interactive MuJoCo GUI (drag `Control` sliders on the right panel to move joints).
- `--demo`: Smooth continuous 4-DOF figure-8 sweep over the A4 paper sheet.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import time

import mujoco as mj
import mujoco.viewer

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MJCF = REPO_ROOT / "assets" / "mjcf" / "arm_4dof_calligraphy.xml"


def main() -> None:
    parser = argparse.ArgumentParser(description="Open 4-DOF Cobot MJCF in MuJoCo 3D Viewer.")
    parser.add_argument("--mjcf", type=Path, default=DEFAULT_MJCF, help="Path to MJCF XML file")
    parser.add_argument("--demo", action="store_true", help="Run continuous smooth 4-DOF sweep over A4 paper")
    args = parser.parse_args()

    model = mj.MjModel.from_xml_path(str(args.mjcf.resolve()))
    data = mj.MjData(model)
    if model.nkey > 0:
        mj.mj_resetDataKeyframe(model, data, 0)
    mj.mj_forward(model, data)

    if not args.demo:
        mujoco.viewer.launch(model, data)
        return

    q_home = [0.0, math.pi / 4.0, -math.pi / 2.0, -math.pi / 4.0]
    amps = (0.40, 0.18, 0.22, 0.18)
    freqs = (0.55, 1.10, 1.10, 1.65)
    dt = float(model.opt.timestep)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = [0.20, 0.0, 0.16]
        viewer.cam.distance = 0.85
        viewer.cam.azimuth = 135.0
        viewer.cam.elevation = -24.0
        t0 = time.monotonic()
        while viewer.is_running():
            step_start = time.monotonic()
            t = step_start - t0
            for i in range(4):
                lo, hi = model.actuator_ctrlrange[i]
                target = q_home[i] + amps[i] * math.sin(freqs[i] * t)
                data.ctrl[i] = min(float(hi) - 0.02, max(float(lo) + 0.02, target))
            mj.mj_step(model, data)
            viewer.sync()
            rem = dt - (time.monotonic() - step_start)
            if rem > 0:
                time.sleep(rem)


if __name__ == "__main__":
    main()
