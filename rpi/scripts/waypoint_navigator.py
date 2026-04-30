#!/usr/bin/env python3
"""
waypoint_navigator_final.py — ESP32-triggered waypoint navigation via serial.

ESP32 -> RPi
  start:red
  start:blue
  next
  home
  stop

RPi -> ESP32
  ready
  moving:N
  reached:N
  failed:N
  moving:home
  reached:home
  failed:home
  timeout
  stopped
  busy
"""

import argparse
import math
import sys
import threading
import time

import serial

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus

# ─────────────────────────────────────────────────────────────────────────────
# Edit these for your map
# ─────────────────────────────────────────────────────────────────────────────
WAYPOINTS = [
    (0.5334, 0.6858, 3.1416),
    (0.9906, 0.6858, 3.1416),
    (1.4478, 0.6858, 3.1416),
    (1.9050, 0.6858, 3.1416),
]
# WAYPOINTS = [
#     (2.481, 1.181, -2.846),
#     (1.784, 0.883, -2.877),
# ]
WAYPOINTS = [
    (0.385, 0.998, 3.121),
    (0.510, 0.915, 3.142),
]
# ]
# 0.510 0.915 3.142
# 0.510 0.915 3.142


HOME_POSE = (0.000, 0.000, 0.000)
TOTAL_RUNTIME_S = 150.0
REFILL_WAIT_S = 5.0


def yaw_to_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class WaypointNavigator(Node):
    def __init__(self):
        super().__init__("waypoint_navigator")
        self._client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._goal_handle = None
        self._goal_done = False
        self._goal_succeeded = False

    def wait_for_server(self, timeout=10.0):
        self.get_logger().info("Waiting for /navigate_to_pose action server...")
        return self._client.wait_for_server(timeout_sec=timeout)

    def send_pose(self, x, y, yaw):
        msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        qz, qw = yaw_to_quat(yaw)
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        msg.pose = pose

        self._goal_done = False
        self._goal_succeeded = False
        self._goal_handle = None

        future = self._client.send_goal_async(msg)
        future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        gh = future.result()
        if not gh.accepted:
            self.get_logger().error("Goal rejected by server")
            self._goal_done = True
            self._goal_succeeded = False
            return
        self._goal_handle = gh
        gh.get_result_async().add_done_callback(self._result_cb)

    def _result_cb(self, future):
        status = future.result().status
        self._goal_succeeded = (status == GoalStatus.STATUS_SUCCEEDED)
        self._goal_done = True

    def cancel_current_goal(self):
        if self._goal_handle is not None and not self._goal_done:
            self.get_logger().info("Cancelling active goal")
            self._goal_handle.cancel_goal_async()

    @property
    def is_moving(self):
        return self._goal_handle is not None and not self._goal_done


class TriggerSerial:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self._lock = threading.Lock()

    def read_line(self):
        try:
            line = self.ser.readline().decode("utf-8", errors="ignore").strip()
        except (serial.SerialException, OSError):
            return None
        return line if line else None

    def write_status(self, msg):
        with self._lock:
            try:
                self.ser.write((msg + "\n").encode("utf-8"))
                self.ser.flush()
            except (serial.SerialException, OSError):
                pass

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser(
        description="ESP32-triggered waypoint navigation via serial."
    )
    parser.add_argument("--port", default="/dev/ttyACM0",
                        help="Serial port of trigger ESP32")
    parser.add_argument("--baud", type=int, default=96500,
                        help="Baud rate (default 96500)")
    parser.add_argument("--duration", type=float, default=TOTAL_RUNTIME_S,
                        help=f"Total runtime seconds (default {TOTAL_RUNTIME_S})")
    args = parser.parse_args()

    try:
        trigger = TriggerSerial(args.port, args.baud)
    except serial.SerialException as e:
        print(f"ERROR: cannot open {args.port}: {e}", file=sys.stderr)
        return 1

    print(f"[serial] opened {args.port} @ {args.baud} baud")

    rclpy.init()
    nav = WaypointNavigator()

    if not nav.wait_for_server(timeout=10.0):
        print("ERROR: nav2 action server not available", file=sys.stderr)
        nav.destroy_node()
        rclpy.shutdown()
        trigger.close()
        return 1

    spin_thread = threading.Thread(target=rclpy.spin, args=(nav,), daemon=True)
    spin_thread.start()

    started = False
    timed_out = False
    start_time = None

    current_idx = -1
    waiting_for_reached = False
    active_target = None          # ("wp", idx) or ("home", None)
    team_color = "unknown"
    refill_until = None

    def dispatch_waypoint(idx):
        nonlocal waiting_for_reached, active_target
        x, y, yaw = WAYPOINTS[idx]
        print(f"[nav] driving to WP{idx + 1}: ({x:.3f}, {y:.3f}, yaw={yaw:.3f})")
        nav.send_pose(x, y, yaw)
        waiting_for_reached = True
        active_target = ("wp", idx)
        trigger.write_status(f"moving:{idx + 1}")

    def dispatch_home():
        nonlocal waiting_for_reached, active_target
        x, y, yaw = HOME_POSE
        print(f"[nav] driving HOME: ({x:.3f}, {y:.3f}, yaw={yaw:.3f})")
        nav.send_pose(x, y, yaw)
        waiting_for_reached = True
        active_target = ("home", None)
        trigger.write_status("moving:home")

    trigger.write_status("ready")
    print("[state] waiting for 'start:red' or 'start:blue' from ESP32...")

    try:
        while rclpy.ok():
            if started and not timed_out and start_time is not None:
                elapsed = time.time() - start_time
                if elapsed >= args.duration:
                    print(f"[timeout] {args.duration:.0f}s elapsed — stopping")
                    nav.cancel_current_goal()
                    trigger.write_status("timeout")
                    timed_out = True
                    waiting_for_reached = False
                    active_target = None
                    refill_until = None

            if refill_until is not None and time.time() >= refill_until:
                refill_until = None
                current_idx = 0
                print("[state] refill done — returning to waypoint 1")
                dispatch_waypoint(current_idx)

            if waiting_for_reached and nav._goal_done:
                if active_target is None:
                    waiting_for_reached = False
                else:
                    kind, idx = active_target

                    if kind == "home":
                        if nav._goal_succeeded:
                            msg = "reached:home"
                            print(f"[nav] {msg}")
                            trigger.write_status(msg)
                            refill_until = time.time() + REFILL_WAIT_S
                        else:
                            msg = "failed:home"
                            print(f"[nav] {msg}")
                            trigger.write_status(msg)
                    else:
                        wp_num = idx + 1
                        msg = f"reached:{wp_num}" if nav._goal_succeeded else f"failed:{wp_num}"
                        print(f"[nav] {msg}")
                        trigger.write_status(msg)

                    waiting_for_reached = False
                    active_target = None

            cmd = trigger.read_line()
            if cmd is None:
                time.sleep(0.05)
                continue

            cmd = cmd.strip().lower()
            print(f"[serial] got: {cmd!r}")

            if timed_out:
                trigger.write_status("timeout")
                continue

            if cmd.startswith("start"):
                if started:
                    print("[state] 'start' ignored (already started)")
                    continue

                parts = cmd.split(":", 1)
                if len(parts) == 2 and parts[1] in ("red", "blue"):
                    team_color = parts[1]
                else:
                    team_color = "unknown"

                started = True
                start_time = time.time()
                current_idx = 0
                refill_until = None

                print(f"[state] game started, team={team_color}")
                dispatch_waypoint(current_idx)

            elif cmd == "next":
                if not started:
                    print("[state] 'next' ignored — send start first")
                    continue

                if refill_until is not None:
                    print("[state] 'next' ignored — refilling at home")
                    trigger.write_status("busy")
                    continue

                if waiting_for_reached or nav.is_moving:
                    print("[state] 'next' ignored — bot still moving")
                    trigger.write_status("busy")
                    continue

                current_idx = (current_idx + 1) % len(WAYPOINTS)
                dispatch_waypoint(current_idx)

            elif cmd == "home":
                if not started:
                    print("[state] 'home' ignored — send start first")
                    continue

                refill_until = None

                if waiting_for_reached or nav.is_moving:
                    nav.cancel_current_goal()
                    time.sleep(0.2)

                dispatch_home()

            elif cmd == "stop":
                print("[state] received 'stop' — cancelling")
                nav.cancel_current_goal()
                trigger.write_status("stopped")

                started = False
                start_time = None
                current_idx = -1
                waiting_for_reached = False
                active_target = None
                team_color = "unknown"
                refill_until = None

                if not timed_out:
                    trigger.write_status("ready")

            else:
                print(f"[state] unknown command: {cmd!r}")

    except KeyboardInterrupt:
        print("\n[main] interrupted by user")

    finally:
        try:
            nav.cancel_current_goal()
        except Exception:
            pass
        nav.destroy_node()
        rclpy.shutdown()
        trigger.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())