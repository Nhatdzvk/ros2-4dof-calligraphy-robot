from pathlib import Path

import numpy as np
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation

from robo_artist.bundle_io import load_trajectory_bundle
from robo_artist.config_loader import (
    load_brush_and_pen_config,
    load_paper_workspace_spec,
    load_robot_config,
)
from robo_artist.contracts import ArtMode, JointTrajectory
from robo_artist.robotics.dh_model import forward_kinematics
from robo_artist.robotics.transforms import calibrate_paper_frame

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def stamp(seconds, cls=Time):
    sec, nsec = divmod(round(seconds * 1e9), 10**9)
    return cls(sec=sec, nanosec=nsec)


def orientation(matrix):
    x, y, z, w = Rotation.from_matrix(matrix).as_quat()
    return Quaternion(x=x, y=y, z=z, w=w)


class Scene:
    def __init__(self, node):
        self.share = Path(get_package_share_directory("robo_artist_ros2"))
        configs = self.share / "configs"
        self.cfg = load_robot_config(configs / "robot_4dof_dh.yaml")
        brush, pen = load_brush_and_pen_config(configs / "brush_and_pen.yaml")
        self.source = node.declare_parameter("source", "bundle").value
        self.bundle = node.declare_parameter("bundle", "calligraphy_tam").value
        self.text = node.declare_parameter("text", "Tâm").value
        self.image = node.declare_parameter("image", "").value
        preset = node.declare_parameter("paper", "flat_0deg").value
        self.stored = None
        if self.source == "bundle":
            path = Path(self.bundle)
            if not path.is_absolute():
                path = self.share / "bundles_verified" / path
            plan, self.paper, self.stored = load_trajectory_bundle(path)
            self.size, self.mode = plan.canvas_size_m, plan.mode
        elif self.source in ("text", "image"):
            a, b, c, self.size, _ = load_paper_workspace_spec(
                configs / "paper_workspace.yaml", preset
            )
            self.paper = calibrate_paper_frame(a, b, c)
            self.mode = (
                ArtMode.CALLIGRAPHY if self.source == "text" else ArtMode.PORTRAIT
            )
        else:
            raise ValueError("source must be bundle, text or image")
        self.tool = brush if self.mode == ArtMode.CALLIGRAPHY else pen

    def plan(self):
        if self.stored is not None:
            return self.stored
        from robo_artist.planning.trajectory_gen import plan_joint_trajectory

        mm = tuple(1000 * s for s in self.size)
        if self.source == "text":
            from robo_artist.calligraphy import (
                extract_from_curated_svg,
                build_calligraphy_stroke_plan,
            )

            artwork = extract_from_curated_svg(
                self.text, self.share / "calligraphy_svg", mm
            )
            plan = build_calligraphy_stroke_plan(artwork, self.tool)
        else:
            import cv2
            from robo_artist.config_loader import load_portrait_config
            from robo_artist.portrait.pipeline import build_portrait_artwork
            from robo_artist.planning.stroke_optimizer import build_portrait_stroke_plan

            bgr = cv2.imread(self.image)
            if bgr is None:
                raise ValueError(f"Cannot read portrait {self.image}")
            cfg = load_portrait_config(
                self.share / "configs/portrait_pipeline.yaml", "fast"
            )
            plan = build_portrait_stroke_plan(
                build_portrait_artwork(bgr, mm, cfg), self.tool
            )
        return plan_joint_trajectory(plan, self.paper, self.cfg)


def from_message(msg, scene):
    names = list(msg.joint_names)
    cfg = scene.cfg
    if len(names) != 4 or set(names) != set(cfg.joint_names) or not msg.points:
        raise ValueError(
            "Expected nonempty trajectory with each configured joint exactly once"
        )
    order = [names.index(n) for n in cfg.joint_names]
    t = np.array(
        [p.time_from_start.sec + 1e-9 * p.time_from_start.nanosec for p in msg.points]
    )
    if t[0] != 0 or not np.allclose(np.diff(t), 0.004, atol=1e-9, rtol=0):
        raise ValueError("Expected time_from_start 0, 4 ms, 8 ms, ...")

    def read(field):
        a = np.array([getattr(p, field) for p in msg.points], dtype=float)
        if a.shape != (len(t), 4) or not np.isfinite(a).all():
            raise ValueError(f"Expected four finite {field} at every knot")
        return a[:, order]

    q, v, a = (read(field) for field in ("positions", "velocities", "accelerations"))
    if (
        scene.stored is not None
        and np.array_equal(q, scene.stored.q_rad)
        and np.allclose(t, scene.stored.t_s, atol=1e-9, rtol=0)
    ):
        xyz = scene.stored.p_ref_base_m
    else:
        xyz = np.array([forward_kinematics(row, cfg)[1][:3, 3] for row in q])
    pitch = q[:, 1:].sum(1) + sum(link.theta_offset_rad for link in cfg.links[1:])
    return JointTrajectory(
        cfg.joint_names,
        0.004,
        t,
        q,
        v,
        a,
        xyz,
        pitch,
        np.zeros(len(t)),
        np.zeros(len(t), bool),
    )
