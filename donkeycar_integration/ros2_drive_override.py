"""Donkeycar Vehicle part that lets a ROS 2 controller override drive values.

Place this file beside GPSCAR/manage.py, then add the part after the existing
DriveMode part and before add_drivetrain(). See ros2_ws/README.md.
"""

import threading
import time

import rclpy
from ece148_interfaces.msg import DonkeycarDriveCommand
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node


class _DriveCommandSubscriber(Node):
    def __init__(self, state):
        super().__init__("donkeycar_ros2_drive_override")
        self._state = state
        self.create_subscription(DonkeycarDriveCommand, "/donkeycar/drive_command", self._on_command, 10)

    def _on_command(self, msg):
        with self._state["lock"]:
            self._state["message"] = msg
            self._state["received_at"] = time.monotonic()


class Ros2DriveOverride:
    """Pass through normal Donkeycar controls unless approach mode is enabled."""

    def __init__(self, timeout_sec=0.5):
        self.timeout_sec = max(0.1, float(timeout_sec))
        if not rclpy.ok():
            rclpy.init(args=None)
        self._state = {"lock": threading.Lock(), "message": None, "received_at": 0.0}
        self._node = _DriveCommandSubscriber(self._state)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def run(self, steering, throttle):
        with self._state["lock"]:
            msg = self._state["message"]
            received_at = self._state["received_at"]
        if msg is None or msg.mode not in ("person_approach", "gps_ping_navigation") or not msg.enabled:
            return steering, throttle
        if time.monotonic() - received_at > self.timeout_sec:
            # Keep the takeover active but stop the car if ROS messages go stale.
            return msg.steering, 0.0
        return msg.steering, msg.throttle

    def shutdown(self):
        self._executor.shutdown(timeout_sec=1.0)
        self._node.destroy_node()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if rclpy.ok():
            rclpy.shutdown()
