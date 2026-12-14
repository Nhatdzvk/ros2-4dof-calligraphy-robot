"""Single owner of MuJoCo, simulation time and the four measured joints."""

import json
from concurrent.futures import ThreadPoolExecutor

import mujoco as mj
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .motion import (
    CalligraphyBrush,
    Follow,
    NAMES,
    DT,
    decode,
    point,
    return_home,
    stamp,
    tolerance,
)
from .recording import Recording
from .telemetry import Telemetry


class Bridge(Node):
    def __init__(self):
        super().__init__("mujoco_bridge")
        self.brush = CalligraphyBrush()
        self.model, self.data = self.brush.model, self.brush.data
        if not np.isclose(self.model.opt.timestep, DT):
            raise ValueError("Bridge requires the 2 ms physics step")
        self.output = self.declare_parameter("output_dir", "outputs/ros2").value
        speed = self.declare_parameter("speed", 1.0).value
        if not 0.05 <= speed <= 10:
            raise ValueError("speed must be in [0.05,10]")
        self.display = Telemetry(self, self.brush)
        self.summary = self.create_publisher(String, "run_summary", 10)
        self.writer = ThreadPoolExecutor(max_workers=1)
        self.tick = 0
        self.paused = self.busy = False
        self.goal = self.motion = self.record = self.done = None
        self.homing = False
        self.hold = self.data.qpos.copy()
        self.zero = np.zeros(4)
        self.viewer = None
        if self.declare_parameter("viewer", False).value:
            import mujoco.viewer as viewer

            self.viewer = viewer.launch_passive(
                self.model, self.data, show_left_ui=False, show_right_ui=False
            )
            with self.viewer.lock():
                self.viewer.opt.geomgroup[3] = self.viewer.opt.sitegroup[4] = 0
                self.viewer.cam.lookat[:] = [0.21, 0, 0.06]
                self.viewer.cam.distance = 0.79
                self.viewer.cam.azimuth, self.viewer.cam.elevation = 115, -54
        self.action = ActionServer(
            self,
            Follow,
            "follow_joint_trajectory",
            self.execute,
            goal_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        for name in (
            "pause_simulation",
            "resume_simulation",
            "reset_simulation",
            "clear_ink",
            "go_home",
        ):
            self.create_service(Trigger, name, self.service(name))
        # Wall-clock scheduling is independent of /clock, including while paused.
        self.timer = self.create_timer(0.01 / speed, self.advance)
        self.get_logger().info("MuJoCo ready. Physics 500 Hz, state 100 Hz in simulation time.")

    def service(self, name):
        def callback(request, response):
            if name in ("pause_simulation", "resume_simulation"):
                self.paused = name == "pause_simulation"
            elif self.busy or self.homing:
                response.message = "Busy. Cancel the active goal first."
                return response
            elif name == "go_home":
                try:
                    self.start_home()
                except ValueError as exc:
                    response.message = str(exc)
                    return response
            else:
                if name == "reset_simulation":
                    mj.mj_resetDataKeyframe(self.model, self.data, self.model.key("home").id)
                    self.data.time = self.tick * DT
                    mj.mj_forward(self.model, self.data)
                    self.hold = self.data.qpos.copy()
                    self.paused = False
                self.erase()
            response.success = True
            response.message = name
            return response

        return callback

    def erase(self):
        self.brush.image.fill(255)
        self.brush.dirty = True
        self.display.clear()

    def accept(self, request):
        if self.busy or self.homing:
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    async def execute(self, goal):
        try:
            request = goal.request
            try:
                q, dq = decode(request, self.brush)
                self.path_tol = tolerance(request.path_tolerance, 0.1)
                self.goal_tol = tolerance(request.goal_tolerance, 0.01)
                run_id = bytes(goal.goal_id.uuid).hex()
                self.record = Recording(self.output, run_id, self.brush, q, dq, self.tick)
            except (ValueError, OSError) as exc:
                goal.abort()
                return Follow.Result(error_code=Follow.Result.INVALID_GOAL, error_string=str(exc))
            self.erase()
            self.display.plan(self.record.ref)
            self.goal = goal
            self.done = Future()
            self.index = 0
            self.motion = q, dq
            code, message = await self.done
            canceled = goal.is_cancel_requested
            status = "canceled" if canceled else ("aborted" if code else "completed")
            saved = self.writer.submit(self.record.save, self.brush.image.copy(), status)
            # Keep physics, /clock and service callbacks running during export.
            ready = Future()
            saved.add_done_callback(lambda _: ready.set_result(True))
            await ready
            try:
                result = saved.result()
                self.summary.publish(String(data=json.dumps(result)))
                self.get_logger().info(json.dumps(result))
            except OSError as exc:
                code, message = Follow.Result.INVALID_GOAL, str(exc)
            if goal.is_cancel_requested:
                goal.canceled()
            elif code:
                goal.abort()
            else:
                goal.succeed()
            return Follow.Result(error_code=code, error_string=message)
        finally:
            self.busy = False
            self.record = self.goal = self.done = None
            self.motion = None

    def start_home(self):
        self.motion = return_home(self.brush)
        self.homing = True
        self.paused = False
        self.index = 0

    def finish(self, code=0, message=""):
        self.motion = None
        self.homing = False
        self.display.flush()
        if self.done is not None and not self.done.done():
            self.done.set_result((code, message))

    def advance(self):
        try:
            if (
                self.goal
                and self.goal.is_cancel_requested
                and self.motion is not None
                and not self.homing
            ):
                self.start_home()
            if not self.paused:
                for _ in range(5):
                    self.step()
        except (ValueError, RuntimeError) as exc:
            self.get_logger().error(str(exc))
            self.paused = True
            self.finish(Follow.Result.PATH_TOLERANCE_VIOLATED, str(exc))
        if self.viewer is not None and self.tick % 10 == 0:
            if self.viewer.is_running():
                self.brush.refresh(self.viewer)
            else:
                self.viewer = None

    def step(self):
        active = self.motion is not None
        q, dq = (
            (self.motion[0][self.index], self.motion[1][self.index])
            if active
            else (self.hold, self.zero)
        )
        measured, velocity = self.data.qpos.copy(), self.data.qvel.copy()
        force = self.brush.step(q, dq)
        tick = self.tick
        self.tick += 1
        if tick % 5 == 0:
            self.display.sample(tick, measured, velocity, self.data, force)
        if not active:
            return
        self.hold = q
        last = self.index == len(self.motion[0]) - 1
        if not self.homing:
            self.record.append(measured, velocity, self.data, force)
            error = q - measured
            if self.index % 25 == 0 or last:
                fb = Follow.Feedback(joint_names=NAMES)
                fb.header.stamp = stamp(tick)
                fb.desired = point(q, dq, self.index)
                fb.actual = point(measured, velocity, self.index)
                fb.error = point(error, dq - velocity, self.index)
                self.goal.publish_feedback(fb)
            if np.any(abs(error) > (self.goal_tol if last else self.path_tol)):
                code = (
                    Follow.Result.GOAL_TOLERANCE_VIOLATED
                    if last
                    else Follow.Result.PATH_TOLERANCE_VIOLATED
                )
                self.finish(code, "Joint tracking tolerance exceeded")
                return
        self.index += 1
        if last:
            self.finish()

    def close(self):
        self.timer.cancel()
        if self.viewer is not None:
            self.viewer.close()
        self.writer.shutdown()
        self.action.destroy()
        self.destroy_node()


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        rclpy.try_shutdown()
