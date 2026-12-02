import csv
import hashlib
import json
from pathlib import Path
import tempfile

import numpy as np
from PIL import Image as PillowImage
import rclpy
from rclpy.clock import Clock as NodeClock, ClockType
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float32
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import Marker

from robo_artist.simulation.mujoco_runner import (
    MujocoClosedLoopRunner,
    verify_mjcf_kinematics_and_statics,
)
from .common import Scene, LATCHED, from_message, orientation, stamp


class Simulator(Node):
    def __init__(self):
        super().__init__("mujoco_sim_node")
        self.scene = Scene(self)
        verify_mjcf_kinematics_and_statics(
            self.scene.share / "mjcf/arm_4dof_calligraphy.xml",
            self.scene.share / "urdf/arm_4dof_calligraphy.urdf",
            self.scene.cfg,
            [self.scene.cfg.q_home_rad, [0.4, 0.2, -0.5, -0.8], [0, 0, 0, 0]],
        )
        speed = self.declare_parameter("speed", 1).value
        if speed not in (1, 10):
            raise ValueError("speed must be 1 or 10")
        self.batch = 10 * speed
        self.viewer_requested = self.declare_parameter("viewer", False).value
        self.output = self.declare_parameter("output_dir", "").value
        self.joints = self.create_publisher(JointState, "joint_states", 10)
        self.clock_pub = self.create_publisher(Clock, "clock", 10)
        self.pose = self.create_publisher(PoseStamped, "tcp_pose_actual", 10)
        self.error = self.create_publisher(Float32, "tracking_error_mm", 10)
        self.image = self.create_publisher(Image, "virtual_paper/image", LATCHED)
        self.markers = self.create_publisher(Marker, "ink_markers", LATCHED)
        self.sub = self.create_subscription(
            JointTrajectory, "joint_trajectory", self.accept, LATCHED
        )
        self.runner = self.viewer = self.log_file = None
        self.timer = self.create_timer(
            0.02, self.tick, clock=NodeClock(clock_type=ClockType.STEADY_TIME)
        )
        self.timer.cancel()

    def accept(self, msg):
        if self.runner is not None:
            self.get_logger().warning("This demo already received a trajectory")
            return
        try:
            traj = from_message(msg, self.scene)
            runner = MujocoClosedLoopRunner(
                self.scene.share / "mjcf/arm_4dof_calligraphy.xml",
                self.scene.cfg,
                self.scene.paper,
                traj,
                self.scene.tool,
                self.scene.size,
            )
        except (ValueError, RuntimeError) as exc:
            self.get_logger().error(str(exc))
            return
        base = Path(self.output or "~/.ros/robo_artist").expanduser()
        base.mkdir(parents=True, exist_ok=True)
        self.run_dir = Path(tempfile.mkdtemp(prefix="run-", dir=base))
        self.log_file = (self.run_dir / "steps.csv").open(
            "w", newline="", encoding="utf-8"
        )
        self.writer = csv.writer(self.log_file)
        self.writer.writerow(
            [
                "step",
                "time_s",
                *traj.joint_names,
                *["dq_" + n for n in traj.joint_names],
                "tcp_x_m",
                "tcp_y_m",
                "tcp_z_m",
                "contact",
                "width_m",
                "error_mm",
            ]
        )
        self.runner = runner
        self.last_version = -1
        self.last_render = -20
        self.stroke_id = 0
        self.stroke = None
        self.ink_lines = []
        if self.viewer_requested:
            from mujoco.viewer import launch_passive

            self.viewer = launch_passive(runner.model, runner.data)
        self.get_logger().info(f"Recording to {self.run_dir}")
        self.timer.reset()

    def update_stroke(self, sample):
        if not sample.is_contact_act:
            if self.stroke is not None:
                self.markers.publish(self.stroke)
                self.stroke = None
            return
        if self.stroke is None:
            mark = Marker()
            mark.header.frame_id = "paper_frame"
            mark.ns, mark.id = "ink", self.stroke_id
            self.stroke_id += 1
            mark.type = Marker.LINE_STRIP
            mark.pose.orientation.w = 1.0
            mark.scale.x = max(0.0004, sample.stroke_width_act_m)
            mark.color.r = mark.color.g = mark.color.b = 0.08
            mark.color.a = 1.0
            self.stroke = mark
        x, y, _ = sample.p_act_paper_m
        pt = Point(x=float(x), y=float(y), z=0.0002)
        pts = self.stroke.points
        if not pts or np.hypot(pt.x - pts[-1].x, pt.y - pts[-1].y) >= 0.0002:
            if pts:
                self.ink_lines.extend((pts[-1], pt))
            pts.append(pt)

    def tick(self):
        r = self.runner
        for _ in range(min(self.batch, r.steps + 1 - r.next_step)):
            sample = r.step_pd_2ms(r.next_step)
            self.writer.writerow(
                [
                    sample.step_idx,
                    sample.t_s,
                    *sample.q_act_rad,
                    *sample.dq_act_radps,
                    *sample.p_act_base_m,
                    int(sample.is_contact_act),
                    sample.stroke_width_act_m,
                    r.error_mm,
                ]
            )
            self.update_stroke(sample)
        time = stamp(sample.t_s)
        self.clock_pub.publish(Clock(clock=time))
        state = JointState()
        state.header.stamp = time
        state.name = list(self.scene.cfg.joint_names)
        state.position, state.velocity = (
            sample.q_act_rad.tolist(),
            sample.dq_act_radps.tolist(),
        )
        self.joints.publish(state)
        msg = PoseStamped()
        msg.header.frame_id, msg.header.stamp = "base_link", time
        p = msg.pose.position
        p.x, p.y, p.z = map(float, sample.p_act_base_m)
        msg.pose.orientation = orientation(r.site.xmat.reshape(3, 3))
        self.pose.publish(msg)
        self.error.publish(Float32(data=r.error_mm))
        ended = r.next_step > r.steps
        if ended or sample.step_idx - self.last_render >= 20:
            if self.stroke is not None:
                self.stroke.header.stamp = time
                self.markers.publish(self.stroke)
            if r.canvas.ink_version != self.last_version:
                rgb = (
                    np.asarray(
                        PillowImage.fromarray(r.canvas.master)
                        .resize((512, 724), PillowImage.Resampling.BOX)
                        .convert("RGB")
                    )
                    if ended
                    else r.canvas.preview_rgb()
                )
                image = Image()
                image.header.stamp, image.header.frame_id = time, "paper_frame"
                image.height, image.width = rgb.shape[:2]
                image.encoding, image.step, image.data = (
                    "rgb8",
                    rgb.shape[1] * 3,
                    rgb.tobytes(),
                )
                self.image.publish(image)
                if self.viewer is not None and self.viewer.is_running():
                    tex = r.model.texture("ink")
                    with self.viewer.lock():
                        addr = int(tex.adr[0])
                        r.model.tex_data[addr : addr + rgb.size] = rgb[::-1].ravel()
                    self.viewer.update_texture(tex.id)
                self.last_version = r.canvas.ink_version
            if self.viewer is not None and self.viewer.is_running():
                self.viewer.sync()
            self.last_render = sample.step_idx
        if ended:
            self.timer.cancel()
            self.log_file.close()
            final = Marker()
            final.header.frame_id, final.header.stamp = "paper_frame", time
            final.ns, final.type = "completed_ink", Marker.LINE_LIST
            final.pose.orientation.w = final.color.a = 1.0
            final.scale.x = 0.0006
            final.points = self.ink_lines
            self.markers.publish(Marker(header=final.header, action=Marker.DELETEALL))
            self.markers.publish(final)
            PillowImage.fromarray(r.canvas.master).save(self.run_dir / "ink.png")
            summary = dict(
                samples=r.next_step,
                rmse_mm=r.rmse_mm,
                ink_sha256=hashlib.sha256(r.canvas.master).hexdigest(),
            )
            temporary = self.run_dir / "summary.tmp"
            temporary.write_text(json.dumps(summary, indent=2), encoding="utf-8")
            temporary.replace(self.run_dir / "summary.json")
            self.get_logger().info(f"Playback complete: {r.rmse_mm:.5f} mm TCP RMSE")

    def destroy_node(self):
        if self.viewer is not None:
            self.viewer.close()
        if self.log_file is not None:
            self.log_file.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Simulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
