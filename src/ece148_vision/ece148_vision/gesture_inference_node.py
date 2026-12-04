"""Publish MediaPipe hand gestures and hand position from OAK-D RGB frames."""

import time
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from ece148_interfaces.msg import GestureDetection
from rclpy.node import Node
from sensor_msgs.msg import Image


class GestureInferenceNode(Node):
    """Run the bundled MediaPipe Gesture Recognizer on OAK-D frames."""

    def __init__(self) -> None:
        super().__init__("gesture_inference_node")
        self.declare_parameter("image_topic", "/oak/rgb/image_raw")
        self.declare_parameter("detection_topic", "/gesture/detections")
        self.declare_parameter("model_path", "")
        self.declare_parameter("confidence_threshold", 0.80)
        self.declare_parameter("max_fps", 5.0)

        self._bridge = CvBridge()
        self._mp = None
        self._recognizer = None
        self._last_inference_time = 0.0
        self._last_timestamp_ms = 0
        self._min_confidence = float(self.get_parameter("confidence_threshold").value)
        self._max_fps = max(0.2, float(self.get_parameter("max_fps").value))
        self._load_model(str(self.get_parameter("model_path").value).strip())

        self._publisher = self.create_publisher(
            GestureDetection, str(self.get_parameter("detection_topic").value), 10
        )
        self.create_subscription(
            Image, str(self.get_parameter("image_topic").value), self._on_image, 2
        )

    def _load_model(self, model_path: str) -> None:
        try:
            import mediapipe as mp

            resolved_path = Path(model_path) if model_path else self._bundled_model_path()
            if not resolved_path.is_file():
                self.get_logger().error(f"MediaPipe gesture model does not exist: {resolved_path}")
                return

            options = mp.tasks.vision.GestureRecognizerOptions(
                base_options=mp.tasks.BaseOptions(model_asset_path=str(resolved_path)),
                running_mode=mp.tasks.vision.RunningMode.VIDEO,
                num_hands=1,
            )
            self._mp = mp
            self._recognizer = mp.tasks.vision.GestureRecognizer.create_from_options(options)
            self.get_logger().info(f"Loaded MediaPipe gesture model from {resolved_path}")
        except ImportError as exc:
            self.get_logger().error(
                "MediaPipe is not installed in this ROS Python environment; "
                "install it on the Pi before running gesture inference"
            )
            self.get_logger().debug(str(exc))
        except Exception as exc:
            self.get_logger().error(f"Could not load MediaPipe model: {type(exc).__name__}: {exc}")

    @staticmethod
    def _bundled_model_path() -> Path:
        """Find the model in an installed ROS package or a source checkout."""
        try:
            from ament_index_python.packages import get_package_share_directory

            installed = (
                Path(get_package_share_directory("ece148_vision"))
                / "models"
                / "gesture_recognizer.task"
            )
            if installed.is_file():
                return installed
        except Exception:
            pass
        return Path(__file__).resolve().parents[1] / "models" / "gesture_recognizer.task"

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if self._recognizer is None or now - self._last_inference_time < 1.0 / self._max_fps:
            return
        self._last_inference_time = now

        detection = GestureDetection()
        detection.header = msg.header
        detection.has_hand_position = False
        detection.hand_center_x_normalized = 0.0
        detection.hand_center_y_normalized = 0.0
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = self._mp.Image(
                image_format=self._mp.ImageFormat.SRGB,
                data=rgb_frame,
            )
            timestamp_ms = max(int(now * 1000), self._last_timestamp_ms + 1)
            self._last_timestamp_ms = timestamp_ms
            result = self._recognizer.recognize_for_video(mp_image, timestamp_ms)
            candidates = result.gestures[0] if result.gestures else []
            best = max(candidates, key=lambda item: item.score) if candidates else None
            if best is not None and best.score >= self._min_confidence:
                detection.label = best.category_name
                detection.confidence = float(best.score)
                if result.hand_landmarks and result.hand_landmarks[0]:
                    landmarks = result.hand_landmarks[0]
                    detection.has_hand_position = True
                    detection.hand_center_x_normalized = sum(point.x for point in landmarks) / len(landmarks)
                    detection.hand_center_y_normalized = sum(point.y for point in landmarks) / len(landmarks)
            else:
                detection.label = ""
                detection.confidence = 0.0
        except Exception as exc:
            detection.label = ""
            detection.confidence = 0.0
            self.get_logger().warning(
                f"MediaPipe inference skipped frame: {type(exc).__name__}: {exc}"
            )
        self._publisher.publish(detection)

    def destroy_node(self):
        if self._recognizer is not None:
            self._recognizer.close()
            self._recognizer = None
        return super().destroy_node()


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
