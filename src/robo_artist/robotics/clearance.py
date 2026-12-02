"""Conservative swept clearance of convex STL envelopes (SI internally).

Distances are certified lower bounds. The reported time identifies the start
of the interval giving the worst bound. A nonpositive result means contact or
an uncertified gap. Only non-mating link pairs are audited. The board plane is
extended past the paper edges conservatively. Intended bristle contact is
excluded from the plane check, while the rigid ferrule is included.
"""

from itertools import combinations
from pathlib import Path

import numpy as np

from robo_artist.contracts import ClearanceAuditReport
from robo_artist.portability import read_stl_triangles
from .dh_model import mesh_frames


def _closest_simplex(points):
    """Closest point to zero on a simplex, retaining its active face (GJK)."""
    best = np.inf
    for n in range(1, min(4, len(points)) + 1):
        for ids in combinations(range(len(points)), n):
            face = points[list(ids)]
            if n == 1:
                weights = np.ones(1)
            else:
                edges = (face[1:] - face[0]).T
                uv = np.linalg.lstsq(edges, -face[0], rcond=None)[0]
                weights = np.r_[1 - uv.sum(), uv]
                if min(weights) < -1e-12:
                    continue
            nearest = weights @ face
            squared = nearest @ nearest
            if squared < best:
                best, result, active = squared, nearest, face
    return result, active


def _gap(left, right):
    direction = left[0] - right[0]
    simplex = direction[None]
    bound = 0.0
    for _ in range(48):
        length = np.linalg.norm(direction)
        if length < 1e-10:
            return 0.0
        unit = direction / length
        support = left[np.argmin(left @ unit)] - right[np.argmax(right @ unit)]
        bound = max(bound, support @ unit)
        if length - bound < 1e-7:
            break
        direction, simplex = _closest_simplex(np.vstack((simplex, support)))
    return bound


def _hull(points):
    # Support queries over vertices implicitly describe the convex hull.
    return np.unique(points.reshape(-1, 3), axis=0)


def hermite_controls(q0, v0, a0, q1, v1, a1, duration):
    """Bernstein control points for the segment matching both endpoint jets."""
    h = duration
    return np.stack(
        (
            q0,
            q0 + h * v0 / 5,
            q0 + 2 * h * v0 / 5 + h * h * a0 / 20,
            q1 - 2 * h * v1 / 5 + h * h * a1 / 20,
            q1 - h * v1 / 5,
            q1,
        )
    )


def _bisect(controls):
    left, right = [controls[0]], [controls[-1]]
    while len(controls) > 1:
        controls = (controls[:-1] + controls[1:]) / 2
        left.append(controls[0])
        right.append(controls[-1])
    return np.array(left), np.array(right[::-1])


def audit_trajectory_clearance(
    traj, robot_cfg, mesh_dir: Path, table_z_m=0.0, paper_cal=None
):
    specs = [robot_cfg.base_mesh, *(link.mesh for link in robot_cfg.links)]
    names = [Path(s.rel_path).stem for s in specs]
    meshes = []
    for spec in specs:
        tris = (
            read_stl_triangles(Path(mesh_dir) / Path(spec.rel_path).name)
            * spec.scale_xyz
        )
        meshes.append(_hull(tris))
    # The T00 wrist mesh has a ferrule/bristle seam at 90.2 mm from J4.
    wrist = tris.reshape(-1, 3)
    housing = _hull(wrist[wrist[:, 0] <= 0.090201])
    pairs = list(combinations(range(len(names)), 2))
    pairs = [(a, b) for a, b in pairs if b - a > 1]
    planes = [("table", np.array([0.0, 0.0, 1.0]), np.array([0.0, 0.0, table_z_m]))]
    if paper_cal is not None:
        planes.append(
            ("paper", paper_cal.T_base_paper[:3, 2], paper_cal.T_base_paper[:3, 3])
        )
    labels = [(names[a], names[b]) for a, b in pairs]
    labels += [(names[i], name) for name, _, _ in planes for i in range(1, 5)]

    # Express a pair's separation in the proximal body's frame. Its ancestors
    # rotate both bodies rigidly. Only the remaining joints can change the gap.
    def lever_arms(a, b, mesh):
        arms = np.zeros(4)
        radius = np.linalg.norm(mesh, axis=1).max()
        for joint in range(b - 1, a - 1, -1):
            arms[joint] = radius
            if joint:
                radius += abs(robot_cfg.links[joint - 1].a_m)
        return arms

    arms = [lever_arms(a, b, meshes[b]) for a, b in pairs]
    for _, normal, _ in planes:
        for i in range(1, 5):
            lever = lever_arms(0, i, housing if i == 4 else meshes[i])
            # The height above a horizontal plane is invariant under base yaw.
            lever[0] *= np.linalg.norm(normal[:2])
            arms.append(lever)
    arms = np.array(arms)
    minima = np.full(len(labels), np.inf)
    worst_time = np.zeros(len(labels))

    def measure(q):
        frames = mesh_frames(q, robot_cfg)
        vertices = [v @ f[:3, :3].T + f[:3, 3] for v, f in zip(meshes, frames)]
        lo = [v.min(axis=0) for v in vertices]
        hi = [v.max(axis=0) for v in vertices]
        distances = []
        for a, b in pairs:
            box_gap = np.linalg.norm(
                np.maximum(0, np.maximum(lo[a] - hi[b], lo[b] - hi[a]))
            )
            # Well separated boxes already supply a conservative certificate.
            distances.append(
                box_gap if box_gap > 0.010 else _gap(vertices[a], vertices[b])
            )
        f = frames[-1]
        vertices[-1] = housing @ f[:3, :3].T + f[:3, 3]
        for _, normal, origin in planes:
            distances.extend(((v - origin) @ normal).min() for v in vertices[1:])
        return np.array(distances)

    def record(distances, time):
        changed = distances < minima
        minima[changed] = distances[changed]
        worst_time[changed] = time

    def sweep(ctrl, t, h, start, end, depth=0):
        # Each joint angle is inside the convex hull of its six controls.
        motion = arms @ np.abs(ctrl - ctrl[0]).max(axis=0)
        lower = np.maximum(
            start - motion, end - arms @ np.abs(ctrl - ctrl[-1]).max(axis=0)
        )
        if (
            lower.min() > max(0, 0.5 * min(start.min(), end.min()))
            or depth >= 24
            or motion.max() < 1e-7
        ):
            record(lower, t)
            return
        left, right = _bisect(ctrl)
        mid = measure(left[-1])
        if mid.min() <= 0 or min(start.min(), end.min()) <= 0:
            record(mid, t + h / 2)
            record(lower, t)
            return
        sweep(left, t, h / 2, start, mid, depth + 1)
        sweep(right, t + h / 2, h / 2, mid, end, depth + 1)

    if tuple(traj.joint_names) != robot_cfg.joint_names:
        raise ValueError("Clearance audit requires robot joint order")
    if not all(
        np.isfinite(arr).all()
        for arr in (traj.q_rad, traj.dq_radps, traj.ddq_radps2, traj.t_s)
    ):
        raise ValueError("Nonfinite trajectory")
    last = measure(traj.q_rad[0])
    record(last, traj.t_s[0])
    times = traj.t_s
    durations = np.diff(times)
    controls = hermite_controls(
        traj.q_rad[:-1],
        traj.dq_radps[:-1],
        traj.ddq_radps2[:-1],
        traj.q_rad[1:],
        traj.dq_radps[1:],
        traj.ddq_radps2[1:],
        durations[:, None],
    )

    def visit(i, j, start, end):
        if j - i == 1:
            sweep(controls[:, i], times[i], durations[i], start, end)
            return
        block = controls[:, i:j]
        low, high = block.min(axis=(0, 1)), block.max(axis=(0, 1))

        def travel_bound(q):
            return arms @ np.maximum(high - q, q - low)

        bound = np.maximum(
            start - travel_bound(traj.q_rad[i]), end - travel_bound(traj.q_rad[j])
        )
        if bound.min() > max(0, 0.5 * min(start.min(), end.min())):
            record(bound, times[i])
            return
        mid = (i + j) // 2
        center = measure(traj.q_rad[mid])
        visit(i, mid, start, center)
        visit(mid, j, center, end)

    if len(times) > 1:
        visit(0, len(times) - 1, last, measure(traj.q_rad[-1]))
    worst = int(np.argmin(minima))
    mm = minima * 1000
    return ClearanceAuditReport(
        bool(mm[worst] > 0),
        float(mm[worst]),
        labels[worst],
        float(worst_time[worst]),
        dict(zip((" / ".join(p) for p in labels), map(float, mm))),
    )
