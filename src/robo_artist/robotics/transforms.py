"""Calibrated paper coordinates and the realizable pitch of a planar wrist."""

import numpy as np

from robo_artist.contracts import PaperFrameCalibration, WaypointPaper3D


def calibrate_paper_frame(p0_base_m, px_base_m, py_base_m):
    p0, px, py = np.asarray([p0_base_m, px_base_m, py_base_m], dtype=float)
    if p0.shape != (3,) or not np.isfinite([p0, px, py]).all():
        raise ValueError("Expected three finite 3D calibration points")
    x, y = px - p0, py - p0
    normal = np.cross(x, y)
    if min(np.linalg.norm(x), np.linalg.norm(y)) < 1e-8 or (
        np.linalg.norm(normal) <= 1e-6 * np.linalg.norm(x) * np.linalg.norm(y)
    ):
        raise ValueError("Coincident or collinear calibration points")
    x /= np.linalg.norm(x)
    normal /= np.linalg.norm(normal)
    transform = np.eye(4)
    transform[:3, :3] = np.column_stack((x, np.cross(normal, x), normal))
    transform[:3, 3] = p0
    return PaperFrameCalibration(p0, px, py, transform)


def waypoint_paper_to_task4d(paper_cal: PaperFrameCalibration, wp: WaypointPaper3D):
    frame = paper_cal.T_base_paper
    xyz = frame[:3, :3] @ [wp.x_m, wp.y_m, wp.z_m] + frame[:3, 3]
    yaw = np.arctan2(xyz[1], xyz[0])
    direction = -frame[:3, 2]
    radial = direction[0] * np.cos(yaw) + direction[1] * np.sin(yaw)
    if np.hypot(radial, direction[2]) < 1e-10:
        raise ValueError("Paper normal has no projection into the wrist pitch plane")
    return xyz, float(np.arctan2(direction[2], radial) + wp.pitch_offset_rad)
