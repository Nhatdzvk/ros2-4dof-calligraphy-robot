"""CLI action client. Ctrl+C requests controlled pen lift and return to Home."""

import argparse

import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from robo_artist_interfaces.action import WriteWord


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--word", default="Tâm", help="Vietnamese text, e.g. Phúc or 'Việt Nam'")
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("write_word_client")
    client = ActionClient(node, WriteWord, "write_word")
    progress = -1

    def feedback(message):
        nonlocal progress
        fb = message.feedback
        percent = int(fb.progress * 100)
        if percent > progress:
            print(f"{percent:3d}%  {fb.stroke}  {fb.phase}", flush=True)
            progress = percent

    try:
        if not client.wait_for_server(timeout_sec=12):
            raise SystemExit("No /write_word server. Launch calligraphy_sim.launch.py first.")
        request = client.send_goal_async(WriteWord.Goal(word=args.word), feedback_callback=feedback)
        rclpy.spin_until_future_complete(node, request)
        handle = request.result()
        if not handle.accepted:
            raise SystemExit(
                "Rejected. Wait for the bridge to be ready and idle. Use 1–24 characters "
                "(Vietnamese, Latin A-Z, digits, spaces, hyphens or apostrophes)."
            )
        future = handle.get_result_async()
        try:
            rclpy.spin_until_future_complete(node, future)
        except KeyboardInterrupt:
            handle.cancel_goal_async()
            print("Cancel requested. Waiting for the brush to lift...", flush=True)
            rclpy.spin_until_future_complete(node, future, timeout_sec=15)
        if not future.done():
            raise SystemExit("No cancellation confirmation.")
        result = future.result().result
        print(f"{result.message} | strokes={result.strokes} | run_id={result.run_id}")
        if not result.success:
            raise SystemExit(1)
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
