"""Publish time-aligned robot state and RViz markers from one MuJoCo sample."""

import numpy as np
import mujoco as mj
from geometry_msgs.msg import Point, PoseStamped, WrenchStamped
from nav_msgs.msg import Path
from rclpy.qos import QoSProfile, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

from .motion import NAMES, stamp


def point(x, y, z):
    return Point(x=float(x), y=float(y), z=float(z))


def marker(kind, color, width):
    item = Marker(type=kind, action=Marker.ADD)
    item.header.frame_id = "base_link"
    item.pose.orientation.w = 1.0
    item.scale.x = width
    item.color.r, item.color.g, item.color.b, item.color.a = color
    return item


class Telemetry:
    def __init__(self, node, brush):
        sticky = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.clock = node.create_publisher(Clock, "clock", 10)
        self.states = node.create_publisher(JointState, "joint_states", 10)
        self.pose = node.create_publisher(PoseStamped, "brush_pose", 10)
        self.force = node.create_publisher(WrenchStamped, "brush_force", 10)
        self.path = node.create_publisher(Path, "desired_path", sticky)
        self.paper = node.create_publisher(Marker, "paper_marker", sticky)
        self.arrow = node.create_publisher(Marker, "force_marker", 1)
        self.trail = node.create_publisher(Marker, "tcp_trail", sticky)
        self.ink = node.create_publisher(Marker, "ink", sticky)
        self.travel = node.create_publisher(Marker, "pen_up_path", sticky)
        self.target = node.create_publisher(Marker, "planned_strokes", sticky)
        sheet = brush.model.geom("a4_paper_sheet")
        self.z = float(brush.arm.origin[2])
        box = marker(Marker.CUBE, (0.97, 0.95, 0.90, 1.0), float(2 * sheet.size[0]))
        box.pose.position = point(*sheet.pos)
        box.scale.y, box.scale.z = map(float, 2 * sheet.size[1:])
        self.paper.publish(box)
        self.clear()

    def clear(self):
        self.previous = None
        self.measured = marker(Marker.LINE_LIST, (0.08, 0.31, 0.95, 1.0), 0.0014)
        # Lift the two overlays above the opaque paper and wider ink marker.
        # Preserve the original coordinates in the points and /brush_pose.
        self.measured.pose.position.z = 0.002
        self.black = marker(Marker.LINE_LIST, (0.04, 0.04, 0.04, 1.0), 0.003)
        self.flush()
        self.plan(np.empty((0, 3)))

    def plan(self, xyz):
        header = Header(frame_id="base_link")
        path = Path(header=header)
        ref = marker(Marker.LINE_LIST, (0.04, 0.76, 0.35, 1.0), 0.0006)
        ref.pose.position.z = 0.003
        air = marker(Marker.LINE_LIST, (0.94, 0.65, 0.05, 0.75), 0.0006)
        # Path includes the approach and return. Separate LINE_LIST markers
        # keep lifted moves from being mistaken for written strokes.
        prev = None
        for x, y, z in xyz[::20]:
            p = PoseStamped(header=header)
            p.pose.position = point(x, y, z)
            p.pose.orientation.w = 1.0
            path.poses.append(p)
            if prev is not None:
                item = ref if z <= self.z and prev.z <= self.z else air
                item.points.extend([prev, p.pose.position])
            prev = p.pose.position
        for publisher, item in ((self.target, ref), (self.travel, air)):
            if not item.points:
                item.action = Marker.DELETE
            publisher.publish(item)
        self.path.publish(path)

    def flush(self):
        for pub, item in [(self.trail, self.measured), (self.ink, self.black)]:
            item.action = Marker.ADD if item.points else Marker.DELETE
            pub.publish(item)

    def sample(self, tick, q, dq, data, force):
        # q, dq and the derived quantities below all precede integration.
        header = Header(stamp=stamp(tick), frame_id="base_link")
        self.clock.publish(Clock(clock=header.stamp))
        self.states.publish(
            JointState(
                header=header,
                name=NAMES,
                position=q.tolist(),
                velocity=dq.tolist(),
                effort=data.qfrc_actuator.tolist(),
            )
        )
        tip = data.site("brush_tip")
        pose = PoseStamped(header=header)
        pose.pose.position = point(*tip.xpos)
        quat = np.empty(4)
        mj.mju_mat2Quat(quat, tip.xmat)
        rot = pose.pose.orientation
        rot.w, rot.x, rot.y, rot.z = map(float, quat)
        self.pose.publish(pose)
        wrench = WrenchStamped(header=header)
        wrench.wrench.force.z = float(force)
        self.force.publish(wrench)
        x, y, z = tip.xpos
        if force <= 0:
            self.previous = None
        elif self.previous is None:
            self.previous = tip.xpos.copy()
        elif np.linalg.norm(tip.xpos - self.previous) >= 0.0006:
            self.measured.points.extend([point(*self.previous), point(x, y, z)])
            self.black.points.extend(
                [point(*self.previous[:2], self.z + 0.0002), point(x, y, self.z + 0.0002)]
            )
            self.previous = tip.xpos.copy()
        if tick % 20 == 0:
            arrow = marker(Marker.ARROW, (0.95, 0.14, 0.09, 1.0), 0.003)
            arrow.header = header
            arrow.scale.y, arrow.scale.z = 0.008, 0.008
            arrow.points = [point(x, y, z), point(x, y, z + 0.06 * force)]
            if force <= 0:
                arrow.action = Marker.DELETE
            self.arrow.publish(arrow)
        if tick % 50 == 0 and force > 0:
            self.flush()
