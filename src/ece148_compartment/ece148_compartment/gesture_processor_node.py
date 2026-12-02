"""Map stable, confident gesture detections to compartment commands."""

import json
import time

import rclpy
from ece148_interfaces.msg import ApproachRequest, CompartmentCommand, GestureDetection
from rclpy.node import Node


class GestureProcessorNode(Node):
    def __init__(self) -> None:
        super().__init__("gesture_processor_node")
        self.declare_parameter("input_topic", "/gesture/detections")
        self.declare_parameter("command_topic", "/compartment/command")
        self.declare_parameter("approach_topic", "/approach/request")
        self.declare_parameter("gesture_map_json", '{"A":"APPROACH","B":"OPEN_BANDAID","C":"OPEN_OTHER"}')
        self.declare_parameter("min_confidence", 0.80)
        self.declare_parameter("stable_detections", 5)
        self.declare_parameter("cooldown_sec", 2.0)

        try:
            self._gesture_map = json.loads(str(self.get_parameter("gesture_map_json").value))
            if not isinstance(self._gesture_map, dict):
                raise ValueError("gesture_map_json must be a JSON object")
            self._gesture_map = {str(label): str(action).upper() for label, action in self._gesture_map.items()}
        except (json.JSONDecodeError, ValueError) as exc:
            raise ValueError(f"Invalid gesture_map_json: {exc}") from exc

        invalid_actions = set(self._gesture_map.values()) - {"APPROACH", "OPEN_BANDAID", "OPEN_OTHER"}
        if invalid_actions:
            raise ValueError("Mapped actions must be APPROACH, OPEN_BANDAID, or OPEN_OTHER")

        self._min_confidence = float(self.get_parameter("min_confidence").value)
        self._stable_required = max(1, int(self.get_parameter("stable_detections").value))
        self._cooldown = max(0.0, float(self.get_parameter("cooldown_sec").value))
        self._last_label = None
        self._stable_count = 0
        self._fired_label = None
        self._last_command_time = 0.0
        self._command_id = 0
        self._publisher = self.create_publisher(CompartmentCommand, str(self.get_parameter("command_topic").value), 10)
        self._approach_pub = self.create_publisher(ApproachRequest, str(self.get_parameter("approach_topic").value), 10)
        self.create_subscription(GestureDetection, str(self.get_parameter("input_topic").value), self._on_detection, 10)
        self.get_logger().info(f"Gesture actions configured: {self._gesture_map}")

    def _on_detection(self, msg: GestureDetection) -> None:
        label = msg.label.strip()
        if not label or msg.confidence < self._min_confidence:
            self._last_label = None
            self._stable_count = 0
            self._fired_label = None
            self._publish_approach(msg, False, "gesture_not_confirmed")
            return

        if label == self._last_label:
            self._stable_count += 1
        else:
            self._last_label = label
            self._stable_count = 1
            self._fired_label = None

        action = self._gesture_map.get(label)
        if action != "APPROACH":
            # A different/unknown sign should stop an active person approach.
            self._publish_approach(msg, False, "gesture_changed")
        if action is None or self._stable_count < self._stable_required:
            return
        now = time.monotonic()

        if action == "APPROACH":
            # Keep a short heartbeat flowing while A remains visible. The
            # approach controller times out this request if camera/model output
            # stops, so one old gesture cannot leave the drive mode enabled.
            self._publish_approach(msg, True, "gesture_A_confirmed")
            if self._fired_label != label:
                self.get_logger().info(f"Stable gesture {label!r} -> {action}")
            self._fired_label = label
            return

        if self._fired_label == label:
            return
        if now - self._last_command_time < self._cooldown:
            return

        command = CompartmentCommand()
        command.header = msg.header
        self._command_id += 1
        command.command_id = self._command_id
        command.action = action
        self._publisher.publish(command)
        self._last_command_time = now
        self._fired_label = label
        self.get_logger().info(f"Stable gesture {label!r} -> {action}")

    def _publish_approach(self, detection: GestureDetection, active: bool, reason: str) -> None:
        request = ApproachRequest()
        request.header = detection.header
        request.active = active
        request.reason = reason
        self._approach_pub.publish(request)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GestureProcessorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
