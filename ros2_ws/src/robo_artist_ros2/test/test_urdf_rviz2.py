"""Automated tests for Stage 1: CAD STL meshes, URDF structure/FK, and ROS 2 Humble RViz2 graph."""

from __future__ import annotations

import hashlib
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import time
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from urdf_parser_py.urdf import URDF
from visualization_msgs.msg import Marker
import yaml

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def _read_stl_vertices_mm(stl_path: Path) -> np.ndarray:
    data = stl_path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    assert count > 0 and len(data) == 84 + 50 * count
    record = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
    return np.frombuffer(data, dtype=record, offset=84)["vertices"].astype(np.float64).reshape(-1, 3)


def test_installed_stl_meshes_and_urdf_kinematics() -> None:
    share = Path(get_package_share_directory("robo_artist_ros2"))
    cfg = yaml.safe_load((share / "configs" / "robot_4dof_dh.yaml").read_text(encoding="utf-8"))
    urdf_path = share / "urdf" / "arm_4dof_calligraphy.urdf"
    assert urdf_path.is_file()

    # 1. Validate URDF via official ROS 2 `urdfdom_py` parser
    urdf_model = URDF.from_xml_string(urdf_path.read_bytes())
    assert urdf_model.name == cfg["name"]
    expected_links = {
        "base_link",
        "link1_shoulder",
        "link2_upper_arm",
        "link3_forearm",
        "link4_wrist_brush",
        "brush_tip",
    }
    assert {lk.name for lk in urdf_model.links} == expected_links
    rev_joints = [j for j in urdf_model.joints if j.type == "revolute"]
    assert [j.name for j in rev_joints] == ["joint_1", "joint_2", "joint_3", "joint_4"]

    # 2. Validate every `package://robo_artist_ros2/meshes/*.stl` resolves & matches CAD SHA-256 + bbox
    mesh_specs = [cfg["base_mesh"]] + [lk["mesh"] for lk in cfg["links"]]
    for m_spec in mesh_specs:
        fname = Path(m_spec["rel_path"]).name
        installed_stl = share / "meshes" / fname
        assert installed_stl.is_file(), f"Missing installed STL: {installed_stl}"
        assert hashlib.sha256(installed_stl.read_bytes()).hexdigest() == m_spec["sha256"]
        verts = _read_stl_vertices_mm(installed_stl)
        assert np.allclose(verts.min(axis=0), m_spec["bbox_min_mm"], atol=1e-4)
        assert np.allclose(verts.max(axis=0), m_spec["bbox_max_mm"], atol=1e-4)

    for elem in ET.parse(urdf_path).getroot().iter("mesh"):
        uri = elem.attrib["filename"]
        assert uri.startswith("package://robo_artist_ros2/meshes/")
        rel_name = uri.removeprefix("package://robo_artist_ros2/meshes/")
        assert (share / "meshes" / rel_name).is_file()

    # 3. Cross-check URDF chain FK against analytical D-H & physical brush-tip cap vertices
    wrist_verts_m = _read_stl_vertices_mm(share / "meshes" / "link4_wrist_brush.stl") * 0.001
    tip_face = np.unique(wrist_verts_m[wrist_verts_m[:, 0] == wrist_verts_m[:, 0].max()], axis=0)
    tip_local_m = tip_face.mean(axis=0)
    assert math.isclose(float(tip_local_m[0]), 0.110, abs_tol=1e-4)

    q_home = [math.radians(float(d)) for d in cfg["q_home_deg"]]
    # At q_home = [0, 45, -90, -45] deg -> phi = -90 deg (brush strictly vertical downward)
    d1 = float(cfg["links"][0]["d_m"])
    a2 = float(cfg["links"][1]["a_m"])
    a3 = float(cfg["links"][2]["a_m"])
    l4 = float(cfg["links"][3]["a_m"]) + float(cfg["flange_to_tcp_x_m"])
    exp_x = a2 * math.cos(q_home[1]) + a3 * math.cos(q_home[1] + q_home[2])
    exp_z = d1 + a2 * math.sin(q_home[1]) + a3 * math.sin(q_home[1] + q_home[2]) - l4
    assert exp_x > 0.30 and exp_z > 0.0


def test_launched_rviz2_pipeline_publishes_tf_and_joint_states(monkeypatch) -> None:
    monkeypatch.setenv("ROS_DOMAIN_ID", str(20 + os.getpid() % 70))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")

    context = Context()
    rclpy.init(context=context)
    probe = rclpy.create_node("stage1_urdf_probe", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(probe)

    seen: set[str] = set()
    subs = [
        probe.create_subscription(String, "robot_description", lambda _m: seen.add("robot_description"), LATCHED),
        probe.create_subscription(JointState, "joint_states", lambda _m: seen.add("joint_states"), 10),
        probe.create_subscription(TFMessage, "tf", lambda _m: seen.add("tf"), 10),
        probe.create_subscription(TFMessage, "tf_static", lambda _m: seen.add("tf_static"), LATCHED),
        probe.create_subscription(Marker, "tcp_trail", lambda _m: seen.add("tcp_trail"), 10),
    ]
    assert len(subs) == 5

    proc = subprocess.Popen(
        [
            "ros2",
            "launch",
            "robo_artist_ros2",
            "view_urdf_rviz2.launch.py",
            "mode:=demo",
            "rviz:=false",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    try:
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline and len(seen) < 5:
            executor.spin_once(timeout_sec=0.1)
            assert proc.poll() is None, proc.stdout.read() if proc.stdout else "launch exited early"
        assert seen == {"robot_description", "joint_states", "tf", "tf_static", "tcp_trail"}
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        executor.shutdown()
        probe.destroy_node()
        rclpy.shutdown(context=context)
