"""Standard DH end frames and CAD body frames (metres, radians)."""

import numpy as np

from robo_artist.contracts import RobotConfig4R


def forward_kinematics(q_rad, robot_cfg: RobotConfig4R):
    q = np.asarray(q_rad, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError("q must contain four finite angles")
    frame = np.eye(4)
    frames = []
    angles = q + [link.theta_offset_rad for link in robot_cfg.links]
    for angle, link in zip(angles, robot_cfg.links):
        c, s = np.cos(angle), np.sin(angle)
        ca, sa = np.cos(link.alpha_rad), np.sin(link.alpha_rad)
        frame = frame @ np.array(
            [
                [c, -s * ca, s * sa, link.a_m * c],
                [s, c * ca, -c * sa, link.a_m * s],
                [0, sa, ca, link.d_m],
                [0, 0, 0, 1],
            ]
        )
        frames.append(frame)
    tcp = frame.copy()
    tcp[:3, 3] += robot_cfg.flange_to_tcp_x_m * frame[:3, 0]
    return frame, tcp, float(sum(angles[1:])), frames


def mesh_frames(q_rad, robot_cfg):
    """STLs are proximal, X along the tube and +Y along the CAD shaft."""
    frames = forward_kinematics(q_rad, robot_cfg)[3]
    undo_twist = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
    result = [np.eye(4)]
    for frame, link in zip(frames, robot_cfg.links):
        body = frame.copy()
        body[:3, 3] -= link.a_m * frame[:3, 0]
        body[:3, :3] = frame[:3, :3] @ undo_twist
        result.append(body)
    return result
