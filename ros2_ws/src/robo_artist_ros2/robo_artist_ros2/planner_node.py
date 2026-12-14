"""Generate SVG strokes once and delegate the complete motion to the bridge."""

import unicodedata

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from robo_artist_interfaces.action import WriteWord

from .motion import CalligraphyBrush, Follow, SAMPLES, STEP_NS, WORDS, make_word, to_goal


def word_key(name):
    return WORDS.get(unicodedata.normalize("NFC", name.strip()).casefold())


class Planner(Node):
    def __init__(self):
        super().__init__("calligraphy_planner")
        self.brush = CalligraphyBrush()
        self.controller = ActionClient(self, Follow, "follow_joint_trajectory")
        self.busy = False
        self.child = None
        self.action = ActionServer(
            self,
            WriteWord,
            "write_word",
            self.execute,
            goal_callback=self.accept,
            cancel_callback=self.cancel,
        )

    def accept(self, req):
        if self.busy or not word_key(req.word) or not self.controller.server_is_ready():
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def cancel(self, goal):
        if self.child:
            self.child.cancel_goal_async()
        return CancelResponse.ACCEPT

    async def execute(self, goal):
        result = WriteWord.Result()
        try:
            key = word_key(goal.request.word)
            plan = make_word(self.brush, SAMPLES / (key + ".svg"))
            strokes = np.cumsum((plan.phase == "lower") & np.r_[True, plan.phase[:-1] != "lower"])
            result.strokes = int(strokes[-1])

            def feedback(msg):
                if not goal.is_active or goal.is_cancel_requested:
                    return
                time = msg.feedback.desired.time_from_start
                i = min(len(strokes) - 1, (time.sec * 10**9 + time.nanosec) // STEP_NS)
                goal.publish_feedback(
                    WriteWord.Feedback(
                        progress=i / (len(strokes) - 1),
                        stroke=int(strokes[i]),
                        phase=str(plan.brush_phase[i] or plan.phase[i]),
                    )
                )

            self.child = await self.controller.send_goal_async(
                to_goal(plan), feedback_callback=feedback
            )
            if not self.child.accepted:
                result.message = "Bridge busy or trajectory rejected"
                goal.abort()
                return result
            result.run_id = bytes(self.child.goal_id.uuid).hex()
            if goal.is_cancel_requested:
                self.child.cancel_goal_async()
            outcome = await self.child.get_result_async()
            result.message = outcome.result.error_string
            if goal.is_cancel_requested:
                result.message = "Canceled"
                goal.canceled()
            elif outcome.status == GoalStatus.STATUS_SUCCEEDED:
                result.success = True
                result.message = "Completed " + key
                goal.succeed()
            else:
                goal.abort()
            return result
        except (ValueError, RuntimeError, OSError) as exc:
            result.message = str(exc)
            goal.abort()
            return result
        finally:
            self.child = None
            self.busy = False


def main():
    rclpy.init()
    node = Planner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.action.destroy()
        node.controller.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
