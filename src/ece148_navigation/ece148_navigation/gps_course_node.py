"""Estimate vehicle yaw from successive GPS fixes once the car has moved."""

import math
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

from ece148_interfaces.msg import VehicleHeading

EARTH_RADIUS_M = 6371008.8


class GpsCourseNode(Node):
    def __init__(self) -> None:
        super().__init__("gps_course_node")
        self.declare_parameter("fix_topic", "/gps/fix")
        self.declare_parameter("heading_topic", "/gps/heading")
        self.declare_parameter("min_baseline_m", 0.75)
        self.declare_parameter("max_fix_interval_sec", 15.0)
        self._baseline = float(self.get_parameter("min_baseline_m").value)
        self._max_interval = float(self.get_parameter("max_fix_interval_sec").value)
        self._last_fix: Optional[Tuple[float, float, float]] = None
        self._last_heading: Optional[float] = None
        self._publisher = self.create_publisher(VehicleHeading, str(self.get_parameter("heading_topic").value), 10)
        self.create_subscription(NavSatFix, str(self.get_parameter("fix_topic").value), self._on_fix, 10)
        self.get_logger().info("GPS course is unavailable until valid fixes show enough movement")

    def _on_fix(self, msg: NavSatFix) -> None:
        if msg.status.status < 0 or not (-90 <= msg.latitude <= 90 and -180 <= msg.longitude <= 180):
            self._last_fix = None
            self._last_heading = None
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        current = (msg.latitude, msg.longitude, stamp)
        if self._last_fix is None:
            self._last_fix = current
            return

        lat0, lon0, last_stamp = self._last_fix
        interval = stamp - last_stamp
        if interval <= 0.0 or interval > self._max_interval:
            self._last_fix = current
            self._last_heading = None
            return

        mean_lat = math.radians((lat0 + msg.latitude) / 2.0)
        east = EARTH_RADIUS_M * math.radians(msg.longitude - lon0) * math.cos(mean_lat)
        north = EARTH_RADIUS_M * math.radians(msg.latitude - lat0)
        distance = math.hypot(east, north)
        if distance >= self._baseline:
            self._last_heading = math.atan2(east, north)
            self._last_fix = current
            heading = VehicleHeading()
            heading.header.stamp = msg.header.stamp
            heading.header.frame_id = "gps_local_enu"
            heading.yaw_rad = self._last_heading
            self._publisher.publish(heading)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GpsCourseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
