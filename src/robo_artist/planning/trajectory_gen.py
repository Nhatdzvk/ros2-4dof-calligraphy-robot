"""Plan rest-to-rest quintic segments in task or joint space on a uniform clock."""

import math
from dataclasses import replace

import numpy as np

from robo_artist.contracts import (
    ArtMode,
    BrushConfig,
    IKPlanningError,
    InterpolationMode,
    JointTrajectory,
    PenConfig,
    TrajectorySegmentMeta,
)
from robo_artist.robotics.clearance import hermite_controls
from robo_artist.robotics.dh_model import forward_kinematics
from robo_artist.robotics.ik_solver import solve_ik_analytical_4r, solve_ik_dls_4r
from robo_artist.robotics.jacobian import task4d_jacobian
from robo_artist.robotics.transforms import waypoint_paper_to_task4d


def _solve(target, seed, cfg, method, stroke_id, waypoint_idx):
    xyz, phi = target[:3], target[3]
    if method == "analytical":
        choices = solve_ik_analytical_4r(xyz, phi, cfg)
        if choices:
            return min(choices, key=lambda q: np.linalg.norm(q - seed))
        _, tip, pitch, _ = forward_kinematics(seed, cfg)
        err = np.linalg.norm(xyz - tip[:3, 3])
        angle = abs(math.remainder(phi - pitch, 2 * math.pi))
    else:
        q, ok, err, angle = solve_ik_dls_4r(xyz, phi, seed, cfg, damping=0.0001)
        if ok:
            return q
    raise IKPlanningError(
        stroke_id,
        waypoint_idx,
        target,
        err,
        angle,
        "IK outside limits or residual tolerance",
    )


def _safe(wp, plan, air_speed):
    return replace(
        wp,
        z_m=max(wp.z_m, plan.safe_z_m),
        is_contact=False,
        width_target_m=0.0,
        v_cap_mps=air_speed,
    )


def _path(plan, defaults):
    if not np.isfinite(plan.safe_z_m) or plan.safe_z_m <= 0:
        raise ValueError("Safe travel height must be positive")
    nodes = []
    for stroke in plan.strokes:
        pts = stroke.waypoints
        if not pts:
            continue
        air_speed = plan.metadata.get("air_speed_mps", defaults.air_speed_mps)
        if not np.isfinite(air_speed) or air_speed <= 0:
            raise ValueError("Air speed must be positive")
        nodes.append((_safe(pts[0], plan, air_speed), stroke.stroke_id, 0))
        for i, wp in enumerate(pts):
            if (
                wp.v_cap_mps <= 0
                or not np.isfinite(
                    [
                        wp.x_m,
                        wp.y_m,
                        wp.z_m,
                        wp.pitch_offset_rad,
                        wp.v_cap_mps,
                        wp.width_target_m,
                    ]
                ).all()
            ):
                raise ValueError(f"Invalid waypoint {i} of stroke {stroke.stroke_id}")
            nodes.append((wp, stroke.stroke_id, i))
        nodes.append((_safe(pts[-1], plan, air_speed), stroke.stroke_id, len(pts) - 1))
    if not nodes:
        raise ValueError("Empty stroke plan")
    return nodes


def _speed_caps(points, nodes, lateral_acceleration):
    if not np.isfinite(lateral_acceleration) or lateral_acceleration <= 0:
        raise ValueError("Lateral acceleration must be positive")
    caps = np.array([wp.v_cap_mps for wp, _, _ in nodes], dtype=float)
    for i in range(1, len(points) - 1):
        if not all(node[0].is_contact for node in nodes[i - 1 : i + 2]):
            continue
        a, b = points[i, :3] - points[i - 1, :3], points[i + 1, :3] - points[i, :3]
        denom = np.linalg.norm(a) * np.linalg.norm(b) * np.linalg.norm(a + b)
        if denom > 1e-15:
            kappa = 2 * np.linalg.norm(np.cross(a, b)) / denom
            if kappa > 0:
                caps[i] = min(caps[i], math.sqrt(lateral_acceleration / kappa))
    return caps


def _cartesian_samples(target, delta, s1, s2, seed, cfg, method, sid, idx):
    qs = []
    for task in target:
        seed = _solve(task, seed, cfg, method, sid, idx)
        qs.append(seed)
    q = np.array(qs)
    jac = np.array([task4d_jacobian(row, cfg) for row in q])
    # J*q' = x', J*q'' = x'' - Jdot*q'. The second derivative below
    # holds joint accelerations at zero and differentiates the planar FK.
    try:
        v = np.linalg.solve(jac, (s1 * delta)[..., None])[..., 0]
        theta = np.cumsum(
            q[:, 1:] + [link.theta_offset_rad for link in cfg.links[1:]], axis=1
        )
        omega = np.cumsum(v[:, 1:], axis=1)
        lengths = [cfg.links[1].a_m, cfg.links[2].a_m, cfg.wrist_to_tcp_total_m]
        along, up = lengths * np.cos(theta), lengths * np.sin(theta)
        yaw = q[:, 0] + cfg.links[0].theta_offset_rad
        radial = np.column_stack((np.cos(yaw), np.sin(yaw)))
        tangent = np.column_stack((-np.sin(yaw), np.cos(yaw)))
        radial_bias = -(along * omega**2).sum(1) - along.sum(1) * v[:, 0] ** 2
        tangent_bias = -2 * (up * omega).sum(1) * v[:, 0]
        xy_bias = radial * radial_bias[:, None] + tangent * tangent_bias[:, None]
        bias = np.column_stack((xy_bias, -(up * omega**2).sum(1), np.zeros(len(q))))
        a = np.linalg.solve(jac, (s2 * delta - bias)[..., None])[..., 0]
    except np.linalg.LinAlgError as exc:
        raise IKPlanningError(
            sid, idx, target[-1], 0.0, 0.0, "Singular task Jacobian"
        ) from exc
    return q, v, a


def plan_joint_trajectory(
    plan,
    paper_cal,
    robot_cfg,
    dt_s=0.004,
    interp_mode=InterpolationMode.CARTESIAN,
    ik_method="analytical",
):
    if not np.isfinite(dt_s) or dt_s <= 0 or ik_method not in ("analytical", "dls"):
        raise ValueError("Invalid sample period or IK method")
    mode = InterpolationMode(interp_mode)
    defaults = BrushConfig() if plan.mode == ArtMode.CALLIGRAPHY else PenConfig()
    nodes = _path(plan, defaults)
    targets = []
    for wp, _, _ in nodes:
        xyz, phi = waypoint_paper_to_task4d(paper_cal, wp)
        targets.append(np.r_[xyz, phi])
    targets = np.array(targets)
    caps = _speed_caps(
        targets,
        nodes,
        plan.metadata.get("max_lat_accel_mps2", defaults.max_lat_accel_mps2),
    )
    cfg = (
        replace(
            robot_cfg,
            pos_tol_m=min(robot_cfg.pos_tol_m, 1e-11),
            pitch_tol_rad=min(robot_cfg.pitch_tol_rad, 1e-10),
        )
        if ik_method == "dls"
        else robot_cfg
    )
    q0 = _solve(targets[0], cfg.q_home_rad, cfg, ik_method, *nodes[0][1:])
    rate = np.array([link.dq_max_radps for link in cfg.links])
    accel = np.array([link.ddq_max_radps2 for link in cfg.links])
    lower = np.array([link.q_min_rad for link in cfg.links])
    upper = np.array([link.q_max_rad for link in cfg.links])
    parts = [
        [q0[None]],
        [np.zeros((1, 4))],
        [np.zeros((1, 4))],
        [targets[:1]],
        [np.zeros(1)],
        [np.zeros(1, bool)],
    ]
    segments = []
    start = 0
    for i in range(1, len(nodes)):
        prev, prev_id, _ = nodes[i - 1]
        wp, sid, idx = nodes[i]
        begin, end = targets[i - 1 : i + 1]
        delta = end - begin
        if (
            np.array_equal(begin, end)
            and prev.is_contact == wp.is_contact
            and prev.width_target_m == wp.width_target_m
        ):
            continue
        q1 = _solve(end, q0, cfg, ik_method, sid, idx)
        air = prev_id != sid or not (prev.is_contact and wp.is_contact)
        speed = min(caps[i - 1 : i + 1])
        nominal = max(dt_s, 1.875 * np.linalg.norm(delta[:3]) / speed)
        n = max(2, math.ceil(nominal / dt_s))
        for attempt in range(12):
            duration = n * dt_s
            u = np.linspace(0, 1, n + 1)[:, None]
            s = u**3 * (10 - 15 * u + 6 * u * u)
            s1 = 30 * u * u * (1 - u) ** 2 / duration
            s2 = 60 * u * (1 - u) * (1 - 2 * u) / duration**2
            target = begin + s * delta
            if mode == InterpolationMode.JOINT:
                q, v, a = q0 + s * (q1 - q0), s1 * (q1 - q0), s2 * (q1 - q0)
                for j, row in enumerate(q):
                    _, tcp, phi, _ = forward_kinematics(row, cfg)
                    target[j] = np.r_[tcp[:3, 3], phi]
            else:
                q, v, a = _cartesian_samples(
                    target, delta, s1, s2, q0, cfg, ik_method, sid, idx
                )
            # The Bezier convex hull bounds all intersample positions and
            # rates, including those requested by the 500 Hz controller.
            controls = hermite_controls(
                q[:-1], v[:-1], a[:-1], q[1:], v[1:], a[1:], dt_s
            )
            vc = 5 * np.diff(controls, axis=0) / dt_s
            ac = 4 * np.diff(vc, axis=0) / dt_s
            factor = max(
                np.max(np.abs(vc) / rate),
                math.sqrt(np.max(np.abs(ac) / accel)),
                np.linalg.norm(np.diff(target[:, :3], axis=0), axis=1).max()
                / (dt_s * speed),
            )
            if np.any(controls < lower - 1e-9) or np.any(controls > upper + 1e-9):
                raise IKPlanningError(
                    sid, idx, end, 0.0, 0.0, "Intersample joint position exceeds limit"
                )
            if factor <= 1 + 1e-7:
                break
            n = math.ceil(n * max(1.05, 1.02 * factor))
        else:
            raise IKPlanningError(
                sid, idx, end, 0.0, 0.0, "Retiming failed to meet joint limits"
            )
        paper_z = (target[:, :3] - paper_cal.p0_base_m) @ paper_cal.T_base_paper[:3, 2]
        if prev.z_m > 0 and wp.z_m > 0 and paper_z.min() < -cfg.pos_tol_m:
            raise IKPlanningError(
                sid, idx, end, -paper_z.min(), 0.0, "Air transfer crosses paper"
            )
        contact = (
            (paper_z <= 1e-12) & (prev.is_contact or wp.is_contact) & (prev_id == sid)
        )
        widths = prev.width_target_m + s[:, 0] * (
            wp.width_target_m - prev.width_target_m
        )
        for buf, values in zip(
            parts, (q, v, a, target, np.where(contact, widths, 0.0), contact)
        ):
            buf.append(values[1:])
        segments.append(
            TrajectorySegmentMeta(
                sid if prev_id == sid else None,
                air,
                start,
                start + n,
                duration / nominal,
            )
        )
        start += n
        q0 = q[-1]
    q, v, a, target, width, contact = [np.concatenate(buf) for buf in parts]
    return JointTrajectory(
        cfg.joint_names,
        dt_s,
        np.arange(len(q)) * dt_s,
        q,
        v,
        a,
        target[:, :3],
        target[:, 3],
        width,
        contact,
        tuple(segments),
    )
