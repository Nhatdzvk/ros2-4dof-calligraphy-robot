import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from tf2_ros import StaticTransformBroadcaster
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from robo_artist.robotics.dh_model import mesh_frames
from .common import Scene, LATCHED, stamp, orientation


class PlannerNode(Node):
    def __init__(self):
        super().__init__("planner_node")
        scene = Scene(self)
        traj = scene.plan()
        self.commands = self.create_publisher(
            JointTrajectory, "joint_trajectory", LATCHED
        )
        self.paths = self.create_publisher(Path, "target_path", LATCHED)
        self.frames = StaticTransformBroadcaster(self)
        transform = TransformStamped()
        transform.header.frame_id = "base_link"
        transform.child_frame_id = "paper_frame"
        frame = scene.paper.T_base_paper
        tr = transform.transform.translation
        tr.x, tr.y, tr.z = map(float, frame[:3, 3])
        transform.transform.rotation = orientation(frame[:3, :3])
        self.frames.sendTransform(transform)
        path = Path()
        path.header.frame_id = "base_link"
        for i in np.unique(
            np.linspace(0, len(traj.t_s) - 1, min(2500, len(traj.t_s)), dtype=int)
        ):
            pose = PoseStamped()
            pose.header.frame_id = "base_link"
            pose.header.stamp = stamp(traj.t_s[i])
            p = pose.pose.position
            p.x, p.y, p.z = map(float, traj.p_ref_base_m[i])
            pose.pose.orientation = orientation(
                mesh_frames(traj.q_rad[i], scene.cfg)[-1][:3, :3]
            )
            path.poses.append(pose)
        self.paths.publish(path)
        msg = JointTrajectory()
        msg.header.frame_id = "base_link"
        msg.joint_names = list(traj.joint_names)
        msg.points = [
            JointTrajectoryPoint(
                time_from_start=stamp(t, Duration),
                positions=q.tolist(),
                velocities=v.tolist(),
                accelerations=a.tolist(),
            )
            for t, q, v, a in zip(traj.t_s, traj.q_rad, traj.dq_radps, traj.ddq_radps2)
        ]
        self.commands.publish(msg)
        self.get_logger().info(f"Published {len(msg.points)} trajectory knots")


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
