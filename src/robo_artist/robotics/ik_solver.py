import math
from itertools import product

import numpy as np

from robo_artist.contracts import CanvasFeasibilityReport, WaypointPaper3D
from .dh_model import forward_kinematics
from .jacobian import compute_manipulability, task4d_jacobian
from .transforms import waypoint_paper_to_task4d


def _within_turns(angle, link):
    tau = 2 * math.pi
    start = math.ceil((link.q_min_rad - angle - 1e-12) / tau)
    end = math.floor((link.q_max_rad - angle + 1e-12) / tau)
    return [
        min(link.q_max_rad, max(link.q_min_rad, angle + k * tau))
        for k in range(start, end + 1)
    ]


def solve_ik_analytical_4r(p_base_m, phi_rad, robot_cfg, elbow_up=True):
    x, y, z = p_base_m
    if not np.isfinite([x, y, z, phi_rad]).all():
        raise ValueError("IK target must be finite")
    base, upper, fore, wrist = robot_cfg.links
    rho = math.hypot(x, y)
    yaw = (
        math.atan2(y, x)
        if rho > 1e-12
        else robot_cfg.q_home_rad[0] + base.theta_offset_rad
    )
    tool = robot_cfg.wrist_to_tcp_total_m
    height = z - base.d_m - tool * math.sin(phi_rad)
    solutions = []
    for swivel, radius in ((yaw, rho), (yaw + math.pi, -rho)):
        run = radius - tool * math.cos(phi_rad)
        cosine = (run * run + height * height - upper.a_m**2 - fore.a_m**2) / (
            2 * upper.a_m * fore.a_m
        )
        if abs(cosine) > 1 + 1e-12:
            continue
        elbow = math.acos(min(1.0, max(-1.0, cosine))) * (-1 if elbow_up else 1)
        shoulder = math.atan2(height, run) - math.atan2(
            fore.a_m * math.sin(elbow), upper.a_m + fore.a_m * math.cos(elbow)
        )
        angles = (swivel, shoulder, elbow, phi_rad - shoulder - elbow)
        turns = [
            _within_turns(a - link.theta_offset_rad, link)
            for a, link in zip(angles, robot_cfg.links)
        ]
        solutions.extend(np.array(q) for q in product(*turns))
    return solutions


def solve_ik_dls_4r(
    p_base_m, phi_rad, q_init_rad, robot_cfg, damping=1e-2, max_iter=100
):
    target = np.asarray(p_base_m, dtype=float)
    if (
        target.shape != (3,)
        or not np.isfinite([*target, phi_rad, damping]).all()
        or damping <= 0
        or max_iter < 0
    ):
        raise ValueError("Invalid DLS target or iteration parameters")
    lower = [link.q_min_rad for link in robot_cfg.links]
    upper = [link.q_max_rad for link in robot_cfg.links]
    q = np.clip(q_init_rad, lower, upper)
    for i in range(max_iter + 1):
        _, tip, pitch, _ = forward_kinematics(q, robot_cfg)
        angle = math.remainder(phi_rad - pitch, 2 * math.pi)
        error = np.r_[target - tip[:3, 3], angle]
        pos_err = float(np.linalg.norm(error[:3]))
        ok = pos_err <= robot_cfg.pos_tol_m and abs(angle) <= robot_cfg.pitch_tol_rad
        if ok or i == max_iter:
            return q, ok, pos_err, abs(angle)
        jac = task4d_jacobian(q, robot_cfg)
        delta = jac.T @ np.linalg.solve(jac @ jac.T + damping**2 * np.eye(4), error)
        q = np.clip(q + delta / max(1.0, np.linalg.norm(delta) / 0.35), lower, upper)


def validate_canvas_feasibility(
    paper_cal, canvas_size_m, z_levels_m, robot_cfg, grid_step_m=0.015
):
    levels = tuple(z_levels_m)
    if min(*canvas_size_m, grid_step_m) <= 0 or not levels:
        raise ValueError(
            "Positive dimensions, grid step and at least one height required"
        )
    axes = [
        np.linspace(0, length, math.ceil(length / grid_step_m) + 1)
        for length in canvas_size_m
    ]
    uv = np.stack(np.meshgrid(*axes), axis=-1)
    shape = uv.shape[:2]
    mask = np.ones(shape, bool)
    sigma = np.full(shape, np.inf)
    mu = sigma.copy()
    reasons = []
    for idx in np.ndindex(shape):
        u, v = uv[idx]
        for z in levels:
            p, phi = waypoint_paper_to_task4d(paper_cal, WaypointPaper3D(u, v, z))
            qs = solve_ik_analytical_4r(p, phi, robot_cfg)
            if not qs:
                mask[idx] = False
                sigma[idx] = mu[idx] = 0
                reasons.append(
                    f"u={u:g}, v={v:g}, z={z:g}: no elbow-up solution within limits"
                )
                break
            m, s = compute_manipulability(qs[0], robot_cfg)
            mu[idx], sigma[idx] = min(mu[idx], m), min(sigma[idx], s)
    return CanvasFeasibilityReport(
        bool(mask.all()), uv, mask, sigma, mu, tuple(reasons)
    )
