#!/usr/bin/env python3
"""
waypoint_navigator.py — Navigate through a sequence of waypoints.

Publishes an initial pose to AMCL, then sends each waypoint to the
/navigate_to_pose action server, waits for the goal to succeed (or fail),
then waits 30 seconds before moving to the next point.

USAGE:
  python3 waypoint_navigator.py

  Optional flags:
    --wait <seconds>      Pause time at each waypoint (default 30)
    --loop                Repeat the waypoint list forever
    --skip-initial-pose   Don't publish an initial pose (use if AMCL is
                          already localized)
"""

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from action_msgs.msg import GoalStatus


# ─────────────────────────────────────────────────────────────────────────────
# Initial pose: (x, y, yaw) in metres, radians, in the "map" frame
# ─────────────────────────────────────────────────────────────────────────────
INITIAL_POSE = (2.2, 0.2, math.pi / 2)

# ─────────────────────────────────────────────────────────────────────────────
# Waypoints: (name, x, y, yaw) in metres, radians, in the "map" frame
# ─────────────────────────────────────────────────────────────────────────────
WAYPOINTS = [
    ("waypoint_1", 1.3716, 0.8128, math.pi),
    ("waypoint_2", 0.4572, 0.8128, math.pi),
]

# Default covariance for the initial pose (matches RViz "2D Pose Estimate")
# 6x6 row-major matrix: [x, y, z, roll, pitch, yaw]
DEFAULT_COVARIANCE = [0.0] * 36
DEFAULT_COVARIANCE[0]  = 0.25     # x variance  (0.5 m std-dev)
DEFAULT_COVARIANCE[7]  = 0.25     # y variance  (0.5 m std-dev)
DEFAULT_COVARIANCE[35] = 0.06853  # yaw variance (~PI/12 std-dev)


def yaw_to_quaternion(yaw):
    """Convert a yaw angle (radians) to a (z, w) quaternion for 2D nav."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class WaypointNavigator(Node):
    def __init__(self):
        super().__init__("waypoint_navigator")
        self._action_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        # AMCL's /initialpose subscriber uses transient_local durability so
        # latching the message ensures it's received even if AMCL starts late.
        initialpose_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", initialpose_qos
        )

        self._result_status = None
        self._goal_done = False

    def wait_for_server(self, timeout_sec=10.0):
        self.get_logger().info("Waiting for /navigate_to_pose action server...")
        if not self._action_client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().error("Action server not available — is Nav2 running?")
            return False
        self.get_logger().info("Connected to /navigate_to_pose.")
        return True

    def publish_initial_pose(self, x, y, yaw, settle_time=2.0):
        """Publish an initial pose to AMCL and give it time to converge."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        qz, qw = yaw_to_quaternion(yaw)
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance = DEFAULT_COVARIANCE

        self.get_logger().info(
            f"Publishing initial pose: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f} rad"
        )

        # Wait until at least one subscriber (AMCL) shows up, then publish.
        # Publish a few times to be safe — AMCL occasionally drops the first.
        t_end = time.time() + 5.0
        while rclpy.ok() and self._initialpose_pub.get_subscription_count() == 0:
            if time.time() > t_end:
                self.get_logger().warn(
                    "No subscribers on /initialpose after 5s. "
                    "Publishing anyway (transient_local should latch it)."
                )
                break
            rclpy.spin_once(self, timeout_sec=0.1)

        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self._initialpose_pub.publish(msg)
            t_pub_end = time.time() + 0.2
            while rclpy.ok() and time.time() < t_pub_end:
                rclpy.spin_once(self, timeout_sec=0.05)

        self.get_logger().info(f"Letting AMCL settle for {settle_time:.1f}s...")
        t_settle_end = time.time() + settle_time
        while rclpy.ok() and time.time() < t_settle_end:
            rclpy.spin_once(self, timeout_sec=0.1)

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
        fb = feedback_msg.feedback
        d = fb.distance_remaining
        if d is not None:
            self.get_logger().debug(f"  distance_remaining = {d:.2f} m")


def main():
    parser = argparse.ArgumentParser(description="Navigate through fixed waypoints.")
    parser.add_argument("--wait", type=float, default=15.0,
                        help="Seconds to wait at each waypoint (default 30)")
    parser.add_argument("--loop", action="store_true",
                        help="Loop through the waypoints forever")
    parser.add_argument("--skip-initial-pose", action="store_true",
                        help="Skip publishing the initial pose to AMCL")
    args = parser.parse_args()

    rclpy.init()
    node = WaypointNavigator()

    if not args.skip_initial_pose:
        ix, iy, iyaw = INITIAL_POSE
        node.publish_initial_pose(ix, iy, iyaw)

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
                if not ok:
                    node.get_logger().warn(
                        f"Failed to reach {name}. Retrying once..."
                    )
                    ok = node.send_goal(x, y, yaw)
                    if not ok:
                        node.get_logger().warn(
                            f"Retry failed for {name}. Continuing to next waypoint..."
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