"""Translation between the installed 4R model and ROS joint trajectories."""

from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
import numpy as np
from builtin_interfaces.msg import Duration, Time
from control_msgs.action import FollowJointTrajectory as Follow
from trajectory_msgs.msg import JointTrajectoryPoint

SHARE = Path(get_package_share_directory("robo_artist_ros2"))
sys.path.insert(0, str(SHARE / "scripts"))
from calligraphy import CalligraphyBrush, make_text, normalize_word
from trajectory import MAX_SPEED, MAX_ACCEL, quintic
from geometry_demo import save_ink

NAMES = [f"joint_{i}" for i in range(1, 5)]
STEP_NS = 2_000_000
DT = STEP_NS / 1e9


def stamp(step, kind=Time):
    sec, nano = divmod(int(step) * STEP_NS, 1_000_000_000)
    return kind(sec=sec, nanosec=nano)


def point(q, dq, step):
    return JointTrajectoryPoint(
        positions=q.tolist(), velocities=dq.tolist(), time_from_start=stamp(step, Duration)
    )


def to_goal(plan):
    # Buffer the trajectory in one action. Hermite knots every 10 ms.
    if (len(plan.q) - 1) * STEP_NS > 300_000_000_000:
        raise ValueError("Writing exceeds 300 s. Split the text into shorter words.")
    goal = Follow.Goal()
    goal.trajectory.joint_names = NAMES
    last = len(plan.q) - 1
    goal.trajectory.points = [point(plan.q[i], plan.dq[i], i) for i in [*range(0, last, 5), last]]
    return goal


def decode(goal, brush):
    """Return 2 ms references in model joint order. Reject unsupported requests."""
    tr = goal.trajectory
    if len(tr.joint_names) != 4 or set(tr.joint_names) != set(NAMES):
        raise ValueError("Expected joint_1 through joint_4 once each")
    if (
        tr.header.stamp.sec
        or tr.header.stamp.nanosec
        or goal.multi_dof_trajectory.points
        or goal.component_goal_tolerance
        or goal.component_path_tolerance
        or goal.goal_time_tolerance.sec
        or goal.goal_time_tolerance.nanosec
    ):
        raise ValueError("Only immediate, single-DOF goals with zero time tolerance are supported")
    if not tr.points or any(
        len(p.positions) != 4 or len(p.velocities) not in (0, 4) or p.accelerations or p.effort
        for p in tr.points
    ):
        raise ValueError("Supply four positions and optionally four velocities per point")
    order = [tr.joint_names.index(name) for name in NAMES]
    ns = np.array(
        [p.time_from_start.sec * 1_000_000_000 + p.time_from_start.nanosec for p in tr.points],
        dtype=np.int64,
    )
    if ns[0] < 0 or ns[-1] > 300_000_000_000 or np.any(np.diff(ns) <= 0) or np.any(ns % STEP_NS):
        raise ValueError("Times must increase in multiples of 2 ms within 300 s")
    steps = ns // STEP_NS
    pos = np.array([p.positions for p in tr.points])[:, order]
    vel = np.array([list(p.velocities) or [0.0] * 4 for p in tr.points])[:, order]
    if steps[0] > 0:
        steps = np.r_[0, steps]
        pos = np.vstack([brush.data.qpos, pos])
        vel = np.vstack([brush.data.qvel, vel])
    if len(steps) < 2 or np.max(abs(pos[0] - brush.data.qpos)) > 0.01:
        raise ValueError("Start must match the current pose. Call /go_home first")
    if not np.isfinite(pos).all() or not np.isfinite(vel).all():
        raise ValueError("Non-finite reference")
    ticks = np.arange(steps[-1] + 1)
    i = np.searchsorted(steps, ticks, side="right").clip(1, len(steps) - 1) - 1
    h = np.diff(steps)[i, None] * DT
    u = ((ticks - steps[i]) * DT)[:, None] / h
    change = pos[i + 1] - pos[i]
    q = (
        pos[i]
        + u * u * (3 - 2 * u) * change
        + h * u * (1 - u) * ((1 - u) * vel[i] - u * vel[i + 1])
    )
    dq = (
        6 * u * (1 - u) * change / h + (1 - u) * (1 - 3 * u) * vel[i] + u * (3 * u - 2) * vel[i + 1]
    )
    if (
        not brush.arm.check_joint_limits(q).all()
        or np.max(abs(dq)) > MAX_SPEED
        or np.max(abs(np.diff(dq, axis=0))) / DT > MAX_ACCEL
        or np.max(abs(dq[-1])) > 0.01
    ):
        raise ValueError("Joint position, speed, acceleration or end velocity outside limits")
    return q, dq


def tolerance(items, default):
    limits = np.full(4, default)
    for item in items:
        if (
            item.name not in NAMES
            or item.velocity
            or item.acceleration
            or not np.isfinite(item.position)
            or item.position < 0
        ):
            raise ValueError("Only nonnegative position tolerances on known joints are supported")
        limits[NAMES.index(item.name)] = item.position or default
    return limits


def return_home(brush):
    """Smoothly lift along world Z before moving to Home, including on cancel."""
    current = brush.data.qpos.copy()
    xyz = brush.arm.forward_kinematics(current)[:3].copy()
    segments = []
    if xyz[2] < brush.arm.origin[2] + 0.01:
        # Preserve pitch on lift for non-writing joint goals.
        xyz[2] = brush.arm.origin[2] + 0.012
        lifted = brush.arm.inverse_kinematics(xyz, current[1:].sum())
        segments.append((current, lifted))
        current = lifted
    segments.append((current, brush.model.key("home").qpos))
    path = []
    for a, b in segments:
        seconds = max(
            0.8, 2 * np.max(abs(b - a)) / MAX_SPEED, np.sqrt(6 * np.max(abs(b - a)) / MAX_ACCEL)
        )
        path.append(
            a + quintic(np.linspace(0, 1, int(np.ceil(seconds / DT)) + 1))[:, None] * (b - a)
        )
    q = np.vstack(path)
    return q, np.gradient(q, DT, axis=0)
