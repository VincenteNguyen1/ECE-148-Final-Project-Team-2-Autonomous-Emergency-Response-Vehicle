"""Associate the Victory hand sign with a person and track that box using OAK depth."""

import math
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from ece148_interfaces.msg import GestureDetection, PersonObservation
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool


class PersonDetectionNode(Node):
    def __init__(self) -> None:
        super().__init__("person_detection_node")
        self.declare_parameter("rgb_topic", "/oak/rgb/image_raw")
        self.declare_parameter("depth_topic", "/oak/stereo/depth")
        self.declare_parameter("gesture_topic", "/gesture/detections")
        self.declare_parameter("reset_topic", "/approach/reset")
        self.declare_parameter("observation_topic", "/person/observation")
        self.declare_parameter("min_depth_m", 0.35)
        self.declare_parameter("max_depth_m", 6.0)
        self.declare_parameter("max_gesture_age_sec", 0.75)
        self.declare_parameter("min_gesture_confidence", 0.80)
        self.declare_parameter("hand_box_margin_fraction", 0.20)
        self.declare_parameter("max_track_center_delta", 0.30)

        self._min_depth = float(self.get_parameter("min_depth_m").value)
        self._max_depth = float(self.get_parameter("max_depth_m").value)
        self._max_gesture_age = float(self.get_parameter("max_gesture_age_sec").value)
        self._min_gesture_confidence = float(
            self.get_parameter("min_gesture_confidence").value
        )
        self._hand_box_margin = max(
            0.0, float(self.get_parameter("hand_box_margin_fraction").value)
        )
        self._max_track_delta = max(
            0.05, float(self.get_parameter("max_track_center_delta").value)
        )
        self._latest_gesture = None
        self._gesture_received = 0.0
        self._target_locked = False
        self._target_center_normalized = None
        self._bridge = CvBridge()
        self._hog = cv2.HOGDescriptor()
        self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self._publisher = self.create_publisher(
            PersonObservation, str(self.get_parameter("observation_topic").value), 10
        )
        self.create_subscription(
            GestureDetection,
            str(self.get_parameter("gesture_topic").value),
            self._on_gesture,
            10,
        )
        self.create_subscription(
            Bool, str(self.get_parameter("reset_topic").value), self._on_reset, 10
        )

        rgb_sub = Subscriber(self, Image, str(self.get_parameter("rgb_topic").value))
        depth_sub = Subscriber(self, Image, str(self.get_parameter("depth_topic").value))
        self._sync = ApproximateTimeSynchronizer(
            [rgb_sub, depth_sub], queue_size=4, slop=0.15
        )
        self._sync.registerCallback(self._on_images)
        self.get_logger().info(
            "Person detector associates the Victory hand with a person box, then tracks "
            "that box until approach reset"
        )

    def _on_gesture(self, msg: GestureDetection) -> None:
        self._latest_gesture = msg
        self._gesture_received = time.monotonic()

    def _on_reset(self, msg: Bool) -> None:
        if msg.data:
            self._target_locked = False
            self._target_center_normalized = None
            self.get_logger().info("Cleared the signed-person target lock")

    def _current_victory_point(self, width: int, height: int):
        gesture = self._latest_gesture
        if gesture is None:
            return None
        if time.monotonic() - self._gesture_received > self._max_gesture_age:
            return None
        if gesture.label.strip().casefold() != "victory":
            return None
        if gesture.confidence < self._min_gesture_confidence:
            return None
        if not gesture.has_hand_position:
            return None

        x = float(gesture.hand_center_x_normalized)
        y = float(gesture.hand_center_y_normalized)
        if not math.isfinite(x) or not math.isfinite(y) or not 0.0 <= x <= 1.0 or not 0.0 <= y <= 1.0:
            return None
        return x * width, y * height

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

            hand_point = self._current_victory_point(frame.shape[1], frame.shape[0])
            if hand_point is None and not self._target_locked:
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
                center_x_px = x + width / 2.0
                center_y_px = y + height / 2.0
                tracking_x = center_x_px / frame.shape[1]
                tracking_y = center_y_px / frame.shape[0]
                center_x_normalized = 2.0 * tracking_x - 1.0

                if hand_point is not None:
                    hand_x, hand_y = hand_point
                    margin_x = width * self._hand_box_margin
                    margin_y = height * self._hand_box_margin
                    contains_hand = (
                        x - margin_x <= hand_x <= x + width + margin_x
                        and y - margin_y <= hand_y <= y + height + margin_y
                    )
                else:
                    contains_hand = False

                if contains_hand:
                    rank_group = 0
                    offset = (hand_x - center_x_px) ** 2 + (hand_y - center_y_px) ** 2
                elif self._target_locked and self._target_center_normalized is not None:
                    previous_x, previous_y = self._target_center_normalized
                    offset = (
                        (tracking_x - previous_x) ** 2
                        + (tracking_y - previous_y) ** 2
                    )
                    if offset > self._max_track_delta ** 2:
                        continue
                    rank_group = 1
                else:
                    continue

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
                confidence = 1.0 / (1.0 + math.exp(-max(-20.0, min(20.0, score))))
                candidates.append(
                    (
                        rank_group,
                        offset,
                        -(width * height),
                        distance,
                        center_x_normalized,
                        tracking_x,
                        tracking_y,
                        confidence,
                    )
                )

            if not candidates:
                self._publish_invalid(rgb_msg.header)
                return

            # Prefer a person box containing the hand; otherwise continue the
            # previously locked box only when its center remains nearby.
            (
                _rank_group,
                _offset,
                _negative_area,
                distance,
                center_x,
                tracking_x,
                tracking_y,
                confidence,
            ) = min(candidates, key=lambda candidate: candidate[:3])
            self._target_locked = True
            self._target_center_normalized = (tracking_x, tracking_y)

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
