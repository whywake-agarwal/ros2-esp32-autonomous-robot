#!/usr/bin/env python3
"""
waypoint_navigator.py — Navigate through a sequence of waypoints.

Sends each waypoint to /navigate_to_pose action server, waits for the goal
to succeed (or fail), then waits 30 seconds before moving to the next point.

USAGE:
  python3 waypoint_navigator.py

  Optional flags:
    --wait <seconds>   Pause time at each waypoint (default 30)
    --loop             Repeat the waypoint list forever
"""

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration

from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus


# ─────────────────────────────────────────────────────────────────────────────
# Waypoints: (x, y, yaw) in metres, radians, in the "map" frame
# ─────────────────────────────────────────────────────────────────────────────
# WAYPOINTS = [
#     ("waypoint_1", 1.069, -0.156, 0.5061),
#     ("waypoint_2", 1.826,  0.263, 0.5061),
#     ("waypoint_3", 2.425,  0.743, 0.5061),
# ]
WAYPOINTS = [
    (0.385, 0.998, 3.121),
    (0.510, 0.915, 3.142),
]


def yaw_to_quaternion(yaw):
    """Convert a yaw angle (radians) to a (z, w) quaternion for 2D nav."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class WaypointNavigator(Node):
    def __init__(self):
        super().__init__("waypoint_navigator")
        self._action_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._result_status = None
        self._goal_done = False

    def wait_for_server(self, timeout_sec=10.0):
        self.get_logger().info("Waiting for /navigate_to_pose action server...")
        if not self._action_client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().error("Action server not available — is Nav2 running?")
            return False
        self.get_logger().info("Connected to /navigate_to_pose.")
        return True

    def send_goal(self, x, y, yaw):
        """Send a single waypoint goal. Blocks until the goal completes."""
        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        qz, qw = yaw_to_quaternion(yaw)
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        goal_msg.pose = pose

        self._goal_done = False
        self._result_status = None

        send_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self._feedback_cb
        )
        send_future.add_done_callback(self._goal_response_cb)

        # Spin until the result callback fires
        while rclpy.ok() and not self._goal_done:
            rclpy.spin_once(self, timeout_sec=0.1)

        return self._result_status == GoalStatus.STATUS_SUCCEEDED

    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal was REJECTED by the server.")
            self._result_status = GoalStatus.STATUS_ABORTED
            self._goal_done = True
            return
        self.get_logger().info("Goal accepted, waiting for result...")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_cb)

    def _result_cb(self, future):
        self._result_status = future.result().status
        if self._result_status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Goal SUCCEEDED.")
        else:
            self.get_logger().warn(f"Goal ended with status code {self._result_status}.")
        self._goal_done = True

    def _feedback_cb(self, feedback_msg):
        # Print remaining distance occasionally
        fb = feedback_msg.feedback
        d = fb.distance_remaining
        if d is not None:
            self.get_logger().debug(f"  distance_remaining = {d:.2f} m")


def main():
    parser = argparse.ArgumentParser(description="Navigate through fixed waypoints.")
    parser.add_argument("--wait", type=float, default=30.0,
                        help="Seconds to wait at each waypoint (default 30)")
    parser.add_argument("--loop", action="store_true",
                        help="Loop through the waypoints forever")
    args = parser.parse_args()

    rclpy.init()
    node = WaypointNavigator()

    if not node.wait_for_server():
        node.destroy_node()
        rclpy.shutdown()
        return

    try:
        while rclpy.ok():
            for name, x, y, yaw in WAYPOINTS:
                node.get_logger().info("─" * 60)
                node.get_logger().info(
                    f"Going to {name}: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f} rad"
                )
                node.get_logger().info("─" * 60)

                ok = node.send_goal(x, y, yaw)
                # ok = node.send_goal(x, y, yaw)
                if not ok:
                    node.get_logger().warn(
                        f"Failed to reach {name}. Continuing to next waypoint..."
                        ok = node.send_goal(x, y, yaw)
                    )

                node.get_logger().info(f"Reached {name}. Waiting {args.wait} seconds...")
                t_end = time.time() + args.wait
                while rclpy.ok() and time.time() < t_end:
                    rclpy.spin_once(node, timeout_sec=0.1)

            if not args.loop:
                node.get_logger().info("All waypoints done. Exiting.")
                break
            node.get_logger().info("Looping back to first waypoint...")

    except KeyboardInterrupt:
        node.get_logger().info("Interrupted by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
