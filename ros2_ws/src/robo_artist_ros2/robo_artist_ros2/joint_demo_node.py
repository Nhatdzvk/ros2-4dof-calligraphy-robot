"""Smooth 4-DOF kinematic joint sweep node for testing URDF + STL stability in RViz2."""

from __future__ import annotations

import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker
import yaml


class JointDemoNode(Node):
    """Publish smooth sinusoidal `/joint_states` around `q_home` and a 3D `/tcp_trail` Marker."""

    def __init__(self) -> None:
        super().__init__("joint_demo_node")
        share = Path(get_package_share_directory("robo_artist_ros2"))
        cfg = yaml.safe_load((share / "configs" / "robot_4dof_dh.yaml").read_text(encoding="utf-8"))

        self.links = cfg["links"]
        self.flange_to_tcp_m = float(cfg["flange_to_tcp_x_m"])
        self.joint_names = [str(lk["joint_name"]) for lk in self.links]
        self.q_home = [math.radians(float(deg)) for deg in cfg.get("q_home_deg", [0.0, 45.0, -90.0, -45.0])]
        self.q_min = [math.radians(float(lk["q_min_deg"])) for lk in self.links]
        self.q_max = [math.radians(float(lk["q_max_deg"])) for lk in self.links]

        self.joint_pub = self.create_publisher(JointState, "joint_states", 10)
        self.trail_pub = self.create_publisher(Marker, "tcp_trail", 10)

        self.t0 = time.monotonic()
        self.trail_points: list[Point] = []
        self.max_trail_points = 300
        self.timer = self.create_timer(0.02, self._on_tick)  # 50 Hz smooth update
        self.get_logger().info("Started 4-DOF URDF kinematic sweep demo for RViz2")

    def _compute_tcp_xyz(self, q: list[float]) -> tuple[float, float, float]:
        d1 = float(self.links[0]["d_m"])
        a2 = float(self.links[1]["a_m"])
        a3 = float(self.links[2]["a_m"])
        l4 = float(self.links[3]["a_m"]) + self.flange_to_tcp_m
        q1, q2, q3, q4 = q
        q23 = q2 + q3
        phi = q23 + q4
        rho = a2 * math.cos(q2) + a3 * math.cos(q23) + l4 * math.cos(phi)
        x = math.cos(q1) * rho
        y = math.sin(q1) * rho
        z = d1 + a2 * math.sin(q2) + a3 * math.sin(q23) + l4 * math.sin(phi)
        return x, y, z

    def _on_tick(self) -> None:
        t = time.monotonic() - self.t0
        # Smooth figure-8 workspace sweep while keeping brush tip safely above table (Z > 0.04 m)
        amps = (0.45, 0.22, 0.25, 0.20)
        freqs = (0.55, 1.10, 1.10, 1.65)
        q = []
        dq = []
        for i in range(4):
            raw_q = self.q_home[i] + amps[i] * math.sin(freqs[i] * t)
            clamped_q = min(self.q_max[i] - 0.02, max(self.q_min[i] + 0.02, raw_q))
            q.append(clamped_q)
            dq.append(amps[i] * freqs[i] * math.cos(freqs[i] * t))

        now = self.get_clock().now().to_msg()
        js = JointState()
        js.header.stamp = now
        js.name = self.joint_names
        js.position = q
        js.velocity = dq
        self.joint_pub.publish(js)

        tx, ty, tz = self._compute_tcp_xyz(q)
        pt = Point(x=tx, y=ty, z=tz)
        if not self.trail_points or math.dist(
            (pt.x, pt.y, pt.z),
            (self.trail_points[-1].x, self.trail_points[-1].y, self.trail_points[-1].z),
        ) >= 0.002:
            self.trail_points.append(pt)
            if len(self.trail_points) > self.max_trail_points:
                self.trail_points = self.trail_points[-self.max_trail_points :]

        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.header.stamp = now
        marker.ns = "tcp_trail"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.003
        marker.color.r = 0.15
        marker.color.g = 0.72
        marker.color.b = 0.95
        marker.color.a = 0.9
        marker.points = self.trail_points
        self.trail_pub.publish(marker)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JointDemoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
