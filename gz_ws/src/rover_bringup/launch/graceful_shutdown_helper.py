#!/usr/bin/env python3
import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.node import Node


class GracefulShutdownHelper(Node):
    def __init__(self) -> None:
        super().__init__("graceful_shutdown_helper")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.cancel_client = self.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")

    def stop_motion(self) -> None:
        stop = Twist()
        for _ in range(6):
            self.cmd_pub.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.05)

    def cancel_all_nav_goals(self) -> None:
        if not self.cancel_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("cancel_goal service unavailable during shutdown.")
            return

        req = CancelGoal.Request()
        req.goal_info.goal_id.uuid = [0] * 16
        future = self.cancel_client.call_async(req)

        deadline = time.time() + 1.5
        while rclpy.ok() and not future.done() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

        if future.done() and future.result() is not None:
            self.get_logger().info("cancel_goal request sent successfully.")
        else:
            self.get_logger().warn("cancel_goal request did not complete before shutdown.")


def main() -> None:
    rclpy.init()
    node = GracefulShutdownHelper()
    try:
        node.cancel_all_nav_goals()
        node.stop_motion()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
