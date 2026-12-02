"""Publish A/B/C hand-gesture predictions from an Ultralytics YOLO model."""

import time
from pathlib import Path
from typing import Tuple

import rclpy
from cv_bridge import CvBridge
from ece148_interfaces.msg import GestureDetection
from rclpy.node import Node
from sensor_msgs.msg import Image


class GestureInferenceNode(Node):
    """Run YOLO classification or detection on sampled OAK-D RGB frames."""

    def __init__(self) -> None:
        super().__init__("gesture_inference_node")
        self.declare_parameter("image_topic", "/oak/rgb/image_raw")
        self.declare_parameter("detection_topic", "/gesture/detections")
        self.declare_parameter("model_path", "")
        self.declare_parameter("confidence_threshold", 0.80)
        self.declare_parameter("image_size", 320)
        self.declare_parameter("max_fps", 5.0)
        self.declare_parameter("device", "")

        self._bridge = CvBridge()
        self._model = None
        self._last_inference_time = 0.0
        self._min_confidence = float(self.get_parameter("confidence_threshold").value)
        self._max_fps = max(0.2, float(self.get_parameter("max_fps").value))
        self._image_size = max(32, int(self.get_parameter("image_size").value))
        self._device = str(self.get_parameter("device").value).strip()
        self._load_model(str(self.get_parameter("model_path").value).strip())

        self._publisher = self.create_publisher(
            GestureDetection, str(self.get_parameter("detection_topic").value), 10
        )
        self.create_subscription(
            Image, str(self.get_parameter("image_topic").value), self._on_image, 2
        )

    def _load_model(self, model_path: str) -> None:
        if not model_path:
            self.get_logger().warning(
                "No YOLO model configured; gesture inference is idle. "
                "Set model_path to trained A/B/C weights when available."
            )
            return
        if not Path(model_path).is_file():
            self.get_logger().error(f"YOLO model file does not exist: {model_path}")
            return
        try:
            from ultralytics import YOLO

            self._model = YOLO(model_path)
            self.get_logger().info(f"Loaded YOLO gesture model from {model_path}")
        except ImportError as exc:
            self.get_logger().error(
                "Ultralytics is not installed in this ROS Python environment; "
                "install it on the Pi before running gesture inference"
            )
            self.get_logger().debug(str(exc))
        except Exception as exc:
            self.get_logger().error(f"Could not load YOLO model: {type(exc).__name__}: {exc}")

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if self._model is None or now - self._last_inference_time < 1.0 / self._max_fps:
            return
        self._last_inference_time = now

        detection = GestureDetection()
        detection.header = msg.header
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            kwargs = {"source": frame, "verbose": False, "imgsz": self._image_size}
            if self._device:
                kwargs["device"] = self._device
            result = self._model.predict(**kwargs)[0]
            label, confidence = self._best_prediction(result)
            if confidence >= self._min_confidence:
                detection.label = label.strip().upper()
                detection.confidence = float(confidence)
            else:
                detection.label = ""
                detection.confidence = 0.0
        except Exception as exc:
            # Publish a negative observation so the gesture processor clears
            # its stability window instead of acting on stale repeated frames.
            detection.label = ""
            detection.confidence = 0.0
            self.get_logger().warning(
                f"YOLO inference skipped frame: {type(exc).__name__}: {exc}"
            )
        self._publisher.publish(detection)

    @staticmethod
    def _best_prediction(result) -> Tuple[str, float]:
        """Extract the best class from YOLO classification or detection output."""
        names = result.names
        probs = getattr(result, "probs", None)
        if probs is not None:
            index = int(probs.top1)
            confidence = float(probs.top1conf.item())
            return str(names[index]), confidence

        boxes = getattr(result, "boxes", None)
        if boxes is None or len(boxes) == 0:
            return "", 0.0
        confidences = boxes.conf.detach().cpu().tolist()
        best_index = max(range(len(confidences)), key=confidences.__getitem__)
        class_index = int(boxes.cls[best_index].item())
        return str(names[class_index]), float(confidences[best_index])


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GestureInferenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
