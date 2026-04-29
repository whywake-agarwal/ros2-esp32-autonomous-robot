#!/usr/bin/env python3
"""
waypoint_navigator.py — ESP32-triggered waypoint navigation via direct serial.

═══════════════════════════════════════════════════════════════════════════════
PROTOCOL — plain text lines over USB serial to/from the trigger ESP32
═══════════════════════════════════════════════════════════════════════════════

ESP32 → RPi  (each command terminated by '\\n')
  "start"  : begin the sequence, drive to waypoint 1
  "next"   : drive to the next waypoint in the list
             (after the last one, wraps back to waypoint 1)
  "stop"   : cancel any active goal and stop immediately

RPi  → ESP32 (each status terminated by '\\n')
  "ready"      : bot is waiting for "start" or "next"
  "moving:N"   : bot started driving to waypoint N (1-indexed)
  "reached:N"  : bot just reached waypoint N
  "failed:N"   : nav2 failed to reach waypoint N
  "timeout"    : 2.5-minute global timeout fired, bot stopped
  "stopped"    : bot stopped on "stop" command
  "busy"       : got "next" while still moving — ignored

═══════════════════════════════════════════════════════════════════════════════
ESP32 EXAMPLE  (Arduino sketch)
═══════════════════════════════════════════════════════════════════════════════

  void setup() {
      Serial.begin(115200);
      pinMode(2, INPUT_PULLUP);   // start button
      pinMode(3, INPUT_PULLUP);   // next button
  }

  void loop() {
      if (digitalRead(2) == LOW) { Serial.println("start"); delay(500); }
      if (digitalRead(3) == LOW) { Serial.println("next");  delay(500); }

      if (Serial.available()) {
          String reply = Serial.readStringUntil('\\n');
          // act on "reached:N", "timeout", etc.
      }
  }

═══════════════════════════════════════════════════════════════════════════════
RUNTIME RULES
═══════════════════════════════════════════════════════════════════════════════

 * Total runtime = 150 seconds (2.5 min) from the FIRST "start" command.
 * On timeout: cancel active goal, write "timeout" to serial, ignore commands.
 * After last waypoint, the next "next" wraps back to waypoint 1.
 * "next" while still moving is ignored (replies "busy").

═══════════════════════════════════════════════════════════════════════════════
USAGE
═══════════════════════════════════════════════════════════════════════════════

  # Plug trigger ESP32 into the RPi (different USB than the motor ESP32!)
  # Find which port it's on:
  ls /dev/ttyUSB*  /dev/ttyACM*

  # Run the script:
  python3 waypoint_navigator.py --port /dev/ttyUSB2

  # Optional flags:
  #   --port /dev/ttyUSB2   serial port for trigger ESP32
  #   --baud 115200         must match ESP32 Serial.begin()
  #   --duration 150        total runtime in seconds (default 150 = 2.5 min)
"""

import argparse
import math
import sys
import threading
import time

import serial   # pip install pyserial

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus


# ─────────────────────────────────────────────────────────────────────────────
# Waypoints in the "map" frame: (x_m, y_m, yaw_rad)
# Edit these to match the spots you want the bot to visit.
# ─────────────────────────────────────────────────────────────────────────────
WAYPOINTS = [
    (1.069, -0.156, 0.5061),
    ( 1.826,  0.263, 0.5061),
    ( 2.425,  0.743, 0.5061),
]

TOTAL_RUNTIME_S = 150.0   # 2.5 minutes


def yaw_to_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class WaypointNavigator(Node):
    """ROS2 node wrapping the /navigate_to_pose action client."""

    def __init__(self):
        super().__init__("waypoint_navigator")
        self._client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._goal_handle = None
        self._goal_done = False
        self._goal_succeeded = False

    def wait_for_server(self, timeout=10.0):
        self.get_logger().info("Waiting for /navigate_to_pose action server...")
        return self._client.wait_for_server(timeout_sec=timeout)

    def send_waypoint(self, x, y, yaw):
        """Send a goal asynchronously. Returns immediately."""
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
    """Reads commands from / writes statuses to the trigger ESP32."""

    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self._lock = threading.Lock()

    def read_line(self):
        """Returns a stripped command string, or None if nothing arrived."""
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
        description="ESP32-triggered waypoint navigation via serial.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--port", default="/dev/ttyUSB2",
                        help="Serial port of trigger ESP32 (default /dev/ttyUSB2)")
    parser.add_argument("--baud", type=int, default=115200,
                        help="Baud rate (default 115200)")
    parser.add_argument("--duration", type=float, default=TOTAL_RUNTIME_S,
                        help=f"Total runtime seconds (default {TOTAL_RUNTIME_S})")
    args = parser.parse_args()

    # ── Open serial port ─────────────────────────────────────────────────
    try:
        trigger = TriggerSerial(args.port, args.baud)
    except serial.SerialException as e:
        print(f"ERROR: cannot open {args.port}: {e}", file=sys.stderr)
        return 1
    print(f"[serial] opened {args.port} @ {args.baud} baud")

    # ── Start ROS2 node ─────────────────────────────────────────────────
    rclpy.init()
    nav = WaypointNavigator()

    if not nav.wait_for_server(timeout=10.0):
        print("ERROR: nav2 action server not available — is Nav2 running?",
              file=sys.stderr)
        nav.destroy_node()
        rclpy.shutdown()
        trigger.close()
        return 1

    # Spin ROS in background so action callbacks fire
    spin_thread = threading.Thread(
        target=rclpy.spin, args=(nav,), daemon=True
    )
    spin_thread.start()

    # ── State machine ────────────────────────────────────────────────────
    started = False              # got the first "start" yet?
    timed_out = False            # has 2.5-min timeout fired?
    start_time = None
    current_idx = -1             # index into WAYPOINTS; -1 = none yet
    waiting_for_reached = False  # published "moving:N" but not yet "reached:N"

    trigger.write_status("ready")
    print("[state] waiting for 'start' from ESP32...")

    try:
        while rclpy.ok():
            # ── 1. Check the global 2.5-min timeout ───────────────────
            if started and not timed_out:
                elapsed = time.time() - start_time
                if elapsed >= args.duration:
                    print(f"[timeout] {args.duration:.0f}s elapsed — stopping")
                    nav.cancel_current_goal()
                    trigger.write_status("timeout")
                    timed_out = True

            # ── 2. Did the active nav goal just finish? ───────────────
            if waiting_for_reached and nav._goal_done:
                if nav._goal_succeeded:
                    msg = f"reached:{current_idx + 1}"
                    print(f"[nav] {msg}")
                    trigger.write_status(msg)
                else:
                    msg = f"failed:{current_idx + 1}"
                    print(f"[nav] {msg}")
                    trigger.write_status(msg)
                waiting_for_reached = False

            # ── 3. Read serial input from ESP32 ───────────────────────
            cmd = trigger.read_line()
            if cmd is None:
                time.sleep(0.05)
                continue

            cmd = cmd.lower()
            print(f"[serial] got: {cmd!r}")

            # After timeout, refuse all further commands
            if timed_out:
                trigger.write_status("timeout")
                continue

            if cmd == "start":
                if started:
                    print("[state] 'start' ignored (already started)")
                    continue
                started = True
                start_time = time.time()
                current_idx = 0
                x, y, yaw = WAYPOINTS[current_idx]
                print(f"[nav] driving to WP{current_idx+1}: "
                      f"({x:.2f}, {y:.2f}, yaw={yaw:.2f})")
                nav.send_waypoint(x, y, yaw)
                waiting_for_reached = True
                trigger.write_status(f"moving:{current_idx + 1}")

            elif cmd == "next":
                if not started:
                    print("[state] 'next' ignored — send 'start' first")
                    continue
                if waiting_for_reached or nav.is_moving:
                    print("[state] 'next' ignored — bot is still moving")
                    trigger.write_status("busy")
                    continue
                # Advance with wrap-around: ... -> last -> 0 -> 1 -> ...
                current_idx = (current_idx + 1) % len(WAYPOINTS)
                x, y, yaw = WAYPOINTS[current_idx]
                print(f"[nav] driving to WP{current_idx+1}: "
                      f"({x:.2f}, {y:.2f}, yaw={yaw:.2f})")
                nav.send_waypoint(x, y, yaw)
                waiting_for_reached = True
                trigger.write_status(f"moving:{current_idx + 1}")

            elif cmd == "stop":
                print("[state] received 'stop' — cancelling")
                nav.cancel_current_goal()
                trigger.write_status("stopped")
                # We don't set timed_out — user can still send 'start' fresh.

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