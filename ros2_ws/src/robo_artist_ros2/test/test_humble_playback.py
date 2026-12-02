"""Integration tests for the installed Humble package, DDS and launched executables."""

import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as TargetPath
from sensor_msgs.msg import Image, JointState
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker
from builtin_interfaces.msg import Duration

from robo_artist.config_loader import load_robot_config
from robo_artist_ros2.common import from_message, LATCHED


def test_command_maps_names_and_rejects_bad_clock():
    path = (
        Path(get_package_share_directory("robo_artist_ros2"))
        / "configs/robot_4dof_dh.yaml"
    )
    cfg = load_robot_config(path)
    scene = SimpleNamespace(cfg=cfg, stored=None)
    row = cfg.q_home_rad[::-1].tolist()
    msg = JointTrajectory(
        joint_names=list(reversed(cfg.joint_names)),
        points=[
            JointTrajectoryPoint(
                positions=row,
                velocities=[0.0] * 4,
                accelerations=[0.0] * 4,
                time_from_start=Duration(nanosec=i * 4000000),
            )
            for i in range(2)
        ],
    )
    assert np.allclose(from_message(msg, scene).q_rad, cfg.q_home_rad)
    msg.points[1].time_from_start.nanosec = 0
    with pytest.raises(ValueError, match="time_from_start"):
        from_message(msg, scene)


def test_launched_graph_identical_at_both_speeds(tmp_path, monkeypatch):
    results = []
    for i, speed in enumerate((1, 10)):
        monkeypatch.setenv("ROS_DOMAIN_ID", str(10 + (os.getpid() + i) % 85))
        monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
        root = tmp_path / str(speed)
        root.mkdir()
        context = Context()
        rclpy.init(context=context)
        node = rclpy.create_node("t07_probe", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        seen = set()
        subscriptions = []
        for topic, typ, qos in [
            ("joint_states", JointState, 10),
            ("tcp_pose_actual", PoseStamped, 10),
            ("ink_markers", Marker, 10),
            ("virtual_paper/image", Image, LATCHED),
            ("target_path", TargetPath, LATCHED),
            ("tf", TFMessage, 10),
            ("tf_static", TFMessage, LATCHED),
        ]:
            subscriptions.append(
                node.create_subscription(
                    typ, topic, lambda msg, name=topic: seen.add(name), qos
                )
            )
        log = root / "launch.log"
        with log.open("w") as fh:
            proc = subprocess.Popen(
                [
                    "ros2",
                    "launch",
                    "robo_artist_ros2",
                    "demo_mujoco_humble.launch.py",
                    "rviz:=false",
                    f"speed:={speed}",
                    f"output_dir:={root}",
                ],
                stdout=fh,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            try:
                deadline = time.monotonic() + 150
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=0.1)
                    summaries = list(root.glob("run-*/summary.json"))
                    if summaries and len(seen) == len(subscriptions):
                        break
                    assert proc.poll() is None, log.read_text()
                assert summaries and len(seen) == len(subscriptions), (
                    seen,
                    log.read_text(),
                )
                summary = json.loads(summaries[0].read_text())
                assert summary["rmse_mm"] < 0.5 and summary["samples"] == 19759
                csv_path = summaries[0].with_name("steps.csv")
                results.append(
                    (summary, hashlib.sha256(csv_path.read_bytes()).digest())
                )
            finally:
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGINT)
                    try:
                        proc.wait(timeout=15)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGKILL)
                        proc.wait()
                executor.shutdown()
                node.destroy_node()
                rclpy.shutdown(context=context)
    assert results[0] == results[1]
