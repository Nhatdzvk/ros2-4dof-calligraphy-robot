import numpy as np

from .dh_model import forward_kinematics


def task4d_jacobian(q_rad, robot_cfg):
    _, tip, _, frames = forward_kinematics(q_rad, robot_cfg)
    previous = np.array([np.eye(4), *frames[:3]])
    linear = np.cross(previous[:, :3, 2], tip[:3, 3] - previous[:, :3, 3])
    return np.vstack((linear.T, [0, 1, 1, 1]))


def compute_manipulability(q_rad, robot_cfg):
    values = np.linalg.svd(task4d_jacobian(q_rad, robot_cfg), compute_uv=False)
    return float(values.prod()), float(values[-1])
