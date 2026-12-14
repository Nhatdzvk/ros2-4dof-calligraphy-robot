"""Exercise real DDS, the two action servers, topic timing and motion cancellation."""

import json
import os
import signal
import subprocess
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped, WrenchStamped
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from robo_artist_interfaces.action import WriteWord


def test_write_word_and_cancel(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(95 + os.getpid() % 5))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs"))
    ctx = Context()
    rclpy.init(context=ctx)
    node = rclpy.create_node("check_calligraphy", context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    action = ActionClient(node, WriteWord, "write_word")
    controller = ActionClient(node, FollowJointTrajectory, "follow_joint_trajectory")
    states = {}
    poses = {}
    forces = {}
    transforms = {}
    clock = []
    feedback = []

    def tick(ts):
        return ts.sec * 10**9 + ts.nanosec

    def observe(msg):
        store = {JointState: states, PoseStamped: poses, WrenchStamped: forces}[type(msg)]
        store[tick(msg.header.stamp)] = msg

    for msg, topic in [
        (JointState, "joint_states"),
        (PoseStamped, "brush_pose"),
        (WrenchStamped, "brush_force"),
    ]:
        node.create_subscription(msg, topic, observe, 100)
    node.create_subscription(Clock, "clock", lambda msg: clock.append(tick(msg.clock)), 100)

    def tf(msg):
        for t in msg.transforms:
            transforms.setdefault(tick(t.header.stamp), {})[t.child_frame_id] = t.transform

    node.create_subscription(TFMessage, "tf", tf, 100)
    fixed = {}

    def static_tf(msg):
        for t in msg.transforms:
            fixed[t.child_frame_id] = t

    node.create_subscription(
        TFMessage,
        "tf_static",
        static_tf,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    log = tmp_path / "launch.log"
    with log.open("w") as out:
        proc = subprocess.Popen(
            [
                "ros2",
                "launch",
                "robo_artist_ros2",
                "calligraphy_sim.launch.py",
                "viewer:=false",
                "rviz:=false",
                "speed:=3.0",
                "output_dir:=" + str(tmp_path),
            ],
            stdout=out,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    def until(predicate, timeout=15):
        deadline = time.monotonic() + timeout
        while not predicate():
            ex.spin_once(timeout_sec=0.05)
            assert proc.poll() is None and time.monotonic() < deadline, log.read_text()[-3000:]

    def wait(future, timeout=15):
        until(future.done, timeout)
        return future.result()

    def trigger(name):
        client = node.create_client(Trigger, name)
        assert client.wait_for_service(timeout_sec=3)
        return wait(client.call_async(Trigger.Request())).success

    def write(word):
        return wait(
            action.send_goal_async(
                WriteWord.Goal(word=word),
                feedback_callback=lambda msg: feedback.append(msg.feedback),
            )
        )

    try:
        until(
            lambda: action.server_is_ready()
            and controller.server_is_ready()
            and len(poses) > 40
            and transforms
        )
        assert node.count_publishers("joint_states") == 1
        invalid = wait(controller.send_goal_async(FollowJointTrajectory.Goal()))
        assert wait(invalid.get_result_async()).status == GoalStatus.STATUS_ABORTED
        assert not write("../An").accepted
        assert not write(" ").accepted
        goal = write("An")
        assert goal.accepted, log.read_text()
        until(lambda: feedback and feedback[-1].progress > 0.1)
        assert not write("Tâm").accepted
        assert trigger("pause_simulation")
        assert not trigger("clear_ink")
        for _ in range(12):
            ex.spin_once(timeout_sec=0.01)
        paused = clock[-1]
        for _ in range(10):
            ex.spin_once(timeout_sec=0.01)
        assert clock[-1] == paused
        assert trigger("resume_simulation")
        result = wait(goal.get_result_async(), 65)
        assert (
            result.result.success and result.status == GoalStatus.STATUS_SUCCEEDED
        ), log.read_text()
        prefix = tmp_path / result.result.run_id
        report = json.loads(prefix.with_suffix(".json").read_text())
        assert report["xy_rmse_mm"] < 0.5 and report["xy_max_mm"] < 1
        assert report["contact_fraction"] >= 0.99 and report["ink_during_travel"] == 0
        assert prefix.with_suffix(".png").is_file() and prefix.with_suffix(".csv").is_file()
        assert max(v.wrench.force.z for v in forces.values()) > 0
        assert all(a < b and (b - a) % 10000000 == 0 for a, b in zip(clock, clock[1:]))
        assert len(clock) > 0.98 * (clock[-1] - clock[0]) / 10000000
        shared = sorted(states.keys() & poses.keys() & transforms.keys())
        assert len(shared) > 100
        assert fixed["brush_tip"].header.frame_id == "link4_wrist_brush"
        check_tf(shared, states, poses, transforms, fixed["brush_tip"].transform.translation)
        assert trigger("clear_ink")
        feedback.clear()
        goal = write("Tâm")
        assert goal.accepted
        until(
            lambda: feedback
            and feedback[-1].progress > 0.06
            and forces[max(forces)].wrench.force.z > 0
        )
        assert trigger("pause_simulation")
        assert wait(goal.cancel_goal_async()).goals_canceling
        result = wait(goal.get_result_async())
        assert result.status == GoalStatus.STATUS_CANCELED
        until(lambda: poses[max(poses)].pose.position.z > 0.025)
        assert trigger("go_home")
        home_start = clock[-1]
        until(lambda: clock[-1] >= home_start + 1_000_000_000)
        assert trigger("reset_simulation")
        goal = write("Phúc")
        assert goal.accepted, log.read_text()
        result = wait(goal.get_result_async(), 65)
        assert result.status == GoalStatus.STATUS_SUCCEEDED, result.result.message
        assert result.result.success and result.result.strokes == 6
        prefix = tmp_path / result.result.run_id
        report = json.loads(prefix.with_suffix(".json").read_text())
        assert report["contact_fraction"] >= 0.99 and report["ink_during_travel"] == 0
        assert report["xy_rmse_mm"] < 0.5 and report["xy_max_mm"] < 1
    finally:
        if proc.poll() is None:
            os.kill(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=5)
        action.destroy()
        controller.destroy()
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=ctx)


def check_tf(shared, states, poses, transforms, offset):
    import numpy as np
    from math import atan2

    for t in shared[::10]:
        position = np.zeros(3)
        rotation = np.eye(3)
        for i, name in enumerate(
            ["link1_shoulder", "link2_upper_arm", "link3_forearm", "link4_wrist_brush"]
        ):
            tf = transforms[t][name]
            p = tf.translation
            position += rotation @ [p.x, p.y, p.z]
            q = tf.rotation
            axis = q.z if i == 0 else -q.y
            assert abs(2 * atan2(axis, q.w) - states[t].position[i]) < 0.001
            x, y, z, w = q.x, q.y, q.z, q.w
            rotation = rotation @ np.array(
                [
                    [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * z * w, 2 * x * z + 2 * y * w],
                    [2 * x * y + 2 * z * w, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * x * w],
                    [2 * x * z - 2 * y * w, 2 * y * z + 2 * x * w, 1 - 2 * x * x - 2 * y * y],
                ]
            )
        tip = position + rotation @ [offset.x, offset.y, offset.z]
        p = poses[t].pose.position
        assert np.linalg.norm(tip - [p.x, p.y, p.z]) < 0.0001
