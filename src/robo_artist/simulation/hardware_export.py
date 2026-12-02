"""Offline CSV telemetry and Cartesian LinuxCNC G-code in the calibrated paper frame."""

import csv
from pathlib import Path

import numpy as np


def export_csv(traj, path):
    path = Path(path)
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        headers = ["time_s"]
        for unit in ("rad", "radps", "radps2"):
            headers.extend(f"{joint}_{unit}" for joint in traj.joint_names)
        writer.writerow(
            headers
            + ["base_x_m", "base_y_m", "base_z_m", "pitch_rad", "width_m", "contact"]
        )
        writer.writerows(
            zip(
                traj.t_s,
                *traj.q_rad.T,
                *traj.dq_radps.T,
                *traj.ddq_radps2.T,
                *traj.p_ref_base_m.T,
                traj.pitch_ref_rad,
                traj.width_ref_m,
                traj.is_contact_ref.astype(int),
            )
        )
    return path


def export_gcode(traj, paper_cal, path):
    """Fixed-axis XYZ plotter, paper zero in work coordinates; feed in mm/min."""
    path = Path(path)
    if np.ptp(traj.pitch_ref_rad) > 1e-6:
        raise ValueError("Three-axis G-code cannot represent varying tool pitch")
    paper_mm = (
        (traj.p_ref_base_m - paper_cal.p0_base_m)
        @ paper_cal.T_base_paper[:3, :3]
        * 1000
    )
    with path.open("w", encoding="ascii") as fh:
        fh.write(
            "(Paper work coordinates; mm, absolute, feed per minute)\nG21 G90 G94\n"
        )
        x, y, z = paper_mm[0]
        fh.write(f"G0 Z{z:.5f}\nG0 X{x:.5f} Y{y:.5f}\n")
        for i, dt in enumerate(np.diff(traj.t_s), start=1):
            x, y, z = paper_mm[i]
            distance = np.linalg.norm(paper_mm[i] - paper_mm[i - 1])
            if distance < 1e-9:
                fh.write(f"G4 P{dt:.8f}\n")
            else:
                fh.write(f"G1 X{x:.5f} Y{y:.5f} Z{z:.5f} F{60 * distance / dt:.6f}\n")
        fh.write("M2\n")
    return path
