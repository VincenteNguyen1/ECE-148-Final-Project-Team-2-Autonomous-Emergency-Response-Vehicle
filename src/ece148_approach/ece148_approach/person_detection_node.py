"""Detect an upright person and read their distance from aligned OAK depth."""

import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from ece148_interfaces.msg import PersonObservation
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from sensor_msgs.msg import Image


class PersonDetectionNode(Node):
    def __init__(self) -> None:
        super().__init__("person_detection_node")
        self.declare_parameter("rgb_topic", "/oak/rgb/image_raw")
        self.declare_parameter("depth_topic", "/oak/stereo/depth")
        self.declare_parameter("observation_topic", "/person/observation")
        self.declare_parameter("min_depth_m", 0.35)
        self.declare_parameter("max_depth_m", 6.0)

        self._min_depth = float(self.get_parameter("min_depth_m").value)
        self._max_depth = float(self.get_parameter("max_depth_m").value)
        self._bridge = CvBridge()
        self._hog = cv2.HOGDescriptor()
        self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self._publisher = self.create_publisher(PersonObservation, str(self.get_parameter("observation_topic").value), 10)

        rgb_sub = Subscriber(self, Image, str(self.get_parameter("rgb_topic").value))
        depth_sub = Subscriber(self, Image, str(self.get_parameter("depth_topic").value))
        self._sync = ApproximateTimeSynchronizer([rgb_sub, depth_sub], queue_size=4, slop=0.15)
        self._sync.registerCallback(self._on_images)
        self.get_logger().info("Person detector uses OpenCV's built-in HOG pedestrian detector and OAK depth")

    def _publish_invalid(self, header) -> None:
        msg = PersonObservation()
        msg.header = header
        msg.valid = False
        msg.distance_m = 0.0
        msg.center_x_normalized = 0.0
        msg.confidence = 0.0
        self._publisher.publish(msg)

    def _on_images(self, rgb_msg: Image, depth_msg: Image) -> None:
        try:
            frame = self._bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="bgr8")
            depth_mm = self._bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
            if depth_mm.ndim != 2 or depth_mm.shape[:2] != frame.shape[:2]:
                self._publish_invalid(rgb_msg.header)
                return

            boxes, weights = self._hog.detectMultiScale(
                frame,
                hitThreshold=0.0,
                winStride=(8, 8),
                padding=(8, 8),
                scale=1.05,
            )
            candidates = []
            for (x, y, width, height), weight in zip(boxes, weights):
                # Sample the central body region to avoid background at box edges.
                x0 = max(0, x + width // 4)
                x1 = min(depth_mm.shape[1], x + (3 * width) // 4)
                y0 = max(0, y + height // 5)
                y1 = min(depth_mm.shape[0], y + (4 * height) // 5)
                roi = depth_mm[y0:y1, x0:x1]
                valid = roi[(roi > 0) & (roi < self._max_depth * 1000)]
                if valid.size == 0:
                    continue
                distance = float(np.median(valid)) / 1000.0
                if not self._min_depth <= distance <= self._max_depth:
                    continue
                score = float(np.asarray(weight).reshape(-1)[0])
                # HOG margin is not a calibrated probability; this is a bounded
                # ranking confidence and should only gate, never certify, safety.
                confidence = 1.0 / (1.0 + math.exp(-max(-20.0, min(20.0, score))))
                center_x = 2.0 * (x + width / 2.0) / frame.shape[1] - 1.0
                candidates.append((width * height, distance, center_x, confidence))

            if not candidates:
                self._publish_invalid(rgb_msg.header)
                return

            # Choose the largest valid person box (normally the nearest visible person).
            _area, distance, center_x, confidence = max(candidates, key=lambda candidate: candidate[0])
            observation = PersonObservation()
            observation.header = rgb_msg.header
            observation.valid = True
            observation.distance_m = distance
            observation.center_x_normalized = center_x
            observation.confidence = confidence
            self._publisher.publish(observation)
        except Exception as exc:
            self.get_logger().warning(f"Person observation skipped: {exc}")
            self._publish_invalid(rgb_msg.header)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PersonDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
