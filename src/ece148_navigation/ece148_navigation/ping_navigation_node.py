"""Validate a ping goal and publish its moving local ENU target."""

import math
import time
from typing import Optional

import rclpy
from ece148_interfaces.msg import DonkeycarDriveCommand, PingGoal, VehicleHeading
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

EARTH_RADIUS_M = 6371008.8


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    lat1, lat2 = math.radians(lat1), math.radians(lat2)
    dlat = lat2 - lat1
    dlon = math.radians(lon2 - lon1)
    a = math.sin(dlat / 2.0) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2.0) ** 2
    return 2.0 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))


def local_enu_m(lat: float, lon: float, goal_lat: float, goal_lon: float):
    """Small-area equirectangular projection from current fix to goal, in meters."""
    lat0 = math.radians(lat)
    east = EARTH_RADIUS_M * math.radians(goal_lon - lon) * math.cos(lat0)
    north = EARTH_RADIUS_M * math.radians(goal_lat - lat)
    return east, north


class PingNavigationNode(Node):
    def __init__(self) -> None:
        super().__init__("ping_navigation_node")
        self.declare_parameter("fix_topic", "/gps/fix")
        self.declare_parameter("goal_topic", "/ping/goal")
        self.declare_parameter("target_topic", "/navigation/target_enu")
        self.declare_parameter("status_topic", "/navigation/status")
        self.declare_parameter("heading_topic", "/gps/heading")
        self.declare_parameter("drive_topic", "/navigation/drive_command")
        self.declare_parameter("max_goal_distance_m", 50.0)
        self.declare_parameter("max_fix_age_sec", 2.0)
        self.declare_parameter("max_goal_age_sec", 120.0)
        self.declare_parameter("max_heading_age_sec", 5.0)
        self.declare_parameter("allow_motion", False)
        self.declare_parameter("arrival_distance_m", 1.0)
        self.declare_parameter("forward_throttle", -0.05)
        self.declare_parameter("steering_gain", 0.4)
        self.declare_parameter("steering_sign", -1.0)
        self.declare_parameter("max_abs_steering", 0.25)

        self._fix: Optional[NavSatFix] = None
        self._goal: Optional[PingGoal] = None
        self._heading: Optional[VehicleHeading] = None
        self._heading_received = 0.0
        self._reported_reason = ""
        self._max_distance = float(self.get_parameter("max_goal_distance_m").value)
        self._max_fix_age = float(self.get_parameter("max_fix_age_sec").value)
        self._max_goal_age = float(self.get_parameter("max_goal_age_sec").value)
        self._max_heading_age = float(self.get_parameter("max_heading_age_sec").value)
        self._allow_motion = bool(self.get_parameter("allow_motion").value)
        self._arrival_distance = float(self.get_parameter("arrival_distance_m").value)
        self._forward_throttle = float(self.get_parameter("forward_throttle").value)
        self._steering_gain = float(self.get_parameter("steering_gain").value)
        self._steering_sign = float(self.get_parameter("steering_sign").value)
        self._max_steering = abs(float(self.get_parameter("max_abs_steering").value))
        self._target_pub = self.create_publisher(PointStamped, str(self.get_parameter("target_topic").value), 10)
        self._status_pub = self.create_publisher(String, str(self.get_parameter("status_topic").value), 10)
        self._drive_pub = self.create_publisher(DonkeycarDriveCommand, str(self.get_parameter("drive_topic").value), 10)
        self.create_subscription(NavSatFix, str(self.get_parameter("fix_topic").value), self._on_fix, 10)
        self.create_subscription(PingGoal, str(self.get_parameter("goal_topic").value), self._on_goal, 10)
        self.create_subscription(VehicleHeading, str(self.get_parameter("heading_topic").value), self._on_heading, 10)
        self.create_timer(0.2, self._update_target)
        self.get_logger().info("Waiting for GPS fix, course estimate, and a VAST ping goal; allow_motion defaults to false")

    def _on_fix(self, msg: NavSatFix) -> None:
        self._fix = msg

    def _on_goal(self, msg: PingGoal) -> None:
        self._goal = msg
        self._reported_reason = ""

    def _on_heading(self, msg: VehicleHeading) -> None:
        self._heading = msg
        self._heading_received = time.monotonic()

    def _publish_status(self, text: str) -> None:
        if text == self._reported_reason:
            return
        status = String()
        status.data = text
        self._status_pub.publish(status)
        self._reported_reason = text
        self.get_logger().info(text)

    def _publish_drive(self, enabled: bool, steering: float = 0.0, throttle: float = 0.0) -> None:
        command = DonkeycarDriveCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.enabled = enabled
        command.steering = steering
        command.throttle = throttle
        command.mode = "gps_ping_navigation"
        self._drive_pub.publish(command)

    def _update_target(self) -> None:
        if self._goal is None:
            self._publish_drive(False)
            return
        if self._fix is None or self._fix.status.status < 0:
            self._publish_drive(self._allow_motion)
            self._publish_status("waiting: no valid GPS fix")
            return

        now = self.get_clock().now()
        fix_age = (now - rclpy.time.Time.from_msg(self._fix.header.stamp)).nanoseconds / 1e9
        if fix_age < -1.0 or fix_age > self._max_fix_age:
            self._publish_drive(self._allow_motion)
            self._publish_status("rejected: GPS fix is stale or has an invalid timestamp")
            return

        goal_age = time.time() - (self._goal.sent_at_unix_ms / 1000.0)
        if goal_age < -30.0 or goal_age > self._max_goal_age:
            self._publish_status("rejected: ping goal is stale or has an invalid timestamp")
            self._goal = None
            self._publish_drive(False)
            return

        distance = haversine_m(self._fix.latitude, self._fix.longitude, self._goal.latitude, self._goal.longitude)
        if distance > self._max_distance:
            self._publish_status(f"rejected: goal is {distance:.1f} m away (limit {self._max_distance:.1f} m)")
            self._goal = None
            self._publish_drive(False)
            return

        east, north = local_enu_m(self._fix.latitude, self._fix.longitude, self._goal.latitude, self._goal.longitude)
        target = PointStamped()
        target.header.stamp = now.to_msg()
        target.header.frame_id = "gps_local_enu"
        target.point.x = east
        target.point.y = north
        target.point.z = 0.0
        self._target_pub.publish(target)
        if distance <= self._arrival_distance:
            self._publish_drive(self._allow_motion, 0.0, 0.0)
            self._publish_status(f"arrived: ping location is {distance:.2f} m away")
            return

        if not self._allow_motion:
            self._publish_drive(False)
            self._publish_status(f"goal projected: {distance:.1f} m away; drive disabled")
            return
        if self._heading is None or time.monotonic() - self._heading_received > self._max_heading_age:
            self._publish_drive(True, 0.0, 0.0)
            self._publish_status("goal active but waiting for a fresh vehicle heading")
            return

        bearing = math.atan2(east, north)
        heading_error = (bearing - float(self._heading.yaw_rad) + math.pi) % (2.0 * math.pi) - math.pi
        steering = max(-self._max_steering, min(self._max_steering, self._steering_sign * self._steering_gain * heading_error))
        self._publish_drive(True, steering, self._forward_throttle)
        self._publish_status(f"navigating to ping: {distance:.1f} m; bearing error {math.degrees(heading_error):.1f} deg")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PingNavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
