"""Quintic Hermite playback matching position, velocity and acceleration."""

import numpy as np


def sample_quintic_hermite(traj, query_t_s):
    times = np.asarray(query_t_s, dtype=float)
    if not np.isfinite(times).all():
        raise ValueError("Query time must be finite")
    t = times.reshape(-1)
    knots = traj.t_s
    if len(knots) == 1:
        q = np.broadcast_to(traj.q_rad[0], times.shape + (4,)).copy()
        return q, np.zeros_like(q), np.zeros_like(q)
    idx = np.clip(np.searchsorted(knots, t, side="right") - 1, 0, len(knots) - 2)
    h = np.diff(knots)[idx, None]
    u = np.clip((t - knots[idx])[:, None] / h, 0, 1)
    q0, q1 = traj.q_rad[idx], traj.q_rad[idx + 1]
    v0, v1 = h * traj.dq_radps[idx], h * traj.dq_radps[idx + 1]
    a0, a1 = h * h * traj.ddq_radps2[idx], h * h * traj.ddq_radps2[idx + 1]
    # Coefficients in normalized time avoid powers of 1/dt in the solve.
    delta = q1 - q0
    b3 = 10 * delta - 6 * v0 - 4 * v1 - 1.5 * a0 + 0.5 * a1
    b4 = -15 * delta + 8 * v0 + 7 * v1 + 1.5 * a0 - a1
    b5 = 6 * delta - 3 * (v0 + v1) - 0.5 * (a0 - a1)
    q = q0 + u * (v0 + u * (a0 / 2 + u * (b3 + u * (b4 + u * b5))))
    v = (v0 + u * (a0 + u * (3 * b3 + u * (4 * b4 + 5 * u * b5)))) / h
    a = (a0 + u * (6 * b3 + u * (12 * b4 + 20 * u * b5))) / (h * h)
    before, after = t < knots[0], t >= knots[-1]
    q[before], q[after] = traj.q_rad[0], traj.q_rad[-1]
    v[before | after], a[before | after] = 0, 0
    return tuple(array.reshape(times.shape + (4,)) for array in (q, v, a))
