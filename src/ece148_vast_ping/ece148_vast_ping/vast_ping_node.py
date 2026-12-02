"""Receive VAST location pings over MQTT and publish typed ROS 2 goals."""

import json
import math
import time
from typing import Any, Optional, Tuple

import paho.mqtt.client as mqtt
import rclpy
from ece148_interfaces.msg import PingGoal
from rclpy.node import Node


def _reason_failed(reason_code: Any) -> bool:
    """Handle both integer return codes (Paho 1.x) and Paho 2 reason codes."""
    failure = getattr(reason_code, "is_failure", None)
    if failure is not None:
        return bool(failure)
    return int(reason_code) != 0


def parse_ping(payload: bytes, now_ms: Optional[int] = None) -> Tuple[float, float, Optional[float], int]:
    """Validate the VAST page's JSON message and reject invalid or old pings."""
    data: Any = json.loads(payload.decode("utf-8"))
    if not isinstance(data, dict):
        raise ValueError("ping must be a JSON object")

    latitude_value = data["lat"]
    longitude_value = data["lon"]
    if isinstance(latitude_value, bool) or not isinstance(latitude_value, (int, float)):
        raise ValueError("latitude must be a JSON number")
    if isinstance(longitude_value, bool) or not isinstance(longitude_value, (int, float)):
        raise ValueError("longitude must be a JSON number")
    latitude = float(latitude_value)
    longitude = float(longitude_value)
    if not (math.isfinite(latitude) and -90.0 <= latitude <= 90.0):
        raise ValueError("latitude is outside the valid range")
    if not (math.isfinite(longitude) and -180.0 <= longitude <= 180.0):
        raise ValueError("longitude is outside the valid range")

    accuracy_value = data.get("acc")
    if isinstance(accuracy_value, bool) or (
        accuracy_value is not None and not isinstance(accuracy_value, (int, float))
    ):
        raise ValueError("accuracy must be a JSON number")
    accuracy = None if accuracy_value is None else float(accuracy_value)
    if accuracy is not None and (not math.isfinite(accuracy) or accuracy < 0.0):
        raise ValueError("accuracy must be a finite, nonnegative number")

    sent_at_ms = data.get("t")
    if isinstance(sent_at_ms, bool) or not isinstance(sent_at_ms, (int, float)):
        raise ValueError("ping timestamp is missing or invalid")
    if not math.isfinite(float(sent_at_ms)):
        raise ValueError("ping timestamp is invalid")
    sent_at_ms = int(sent_at_ms)
    current_ms = int(time.time() * 1000) if now_ms is None else now_ms
    age_ms = current_ms - sent_at_ms
    if age_ms < -30_000:
        raise ValueError("ping timestamp is too far in the future")
    if age_ms > 120_000:
        raise ValueError("ping is more than 120 seconds old")

    return latitude, longitude, accuracy, sent_at_ms


class VastPingNode(Node):
    def __init__(self) -> None:
        super().__init__("vast_ping_node")
        self.declare_parameter("broker_host", "broker.hivemq.com")
        self.declare_parameter("broker_port", 8884)
        self.declare_parameter("websocket_path", "/mqtt")
        self.declare_parameter("topic", "vast/team2-k8f3x92q/ping")
        self.declare_parameter("goal_topic", "/ping/goal")
        self.declare_parameter("frame_id", "ping_goal")

        self._topic = str(self.get_parameter("topic").value)
        self._frame_id = str(self.get_parameter("frame_id").value)
        goal_topic = str(self.get_parameter("goal_topic").value)
        self._publisher = self.create_publisher(PingGoal, goal_topic, 10)

        host = str(self.get_parameter("broker_host").value)
        port = int(self.get_parameter("broker_port").value)
        ws_path = str(self.get_parameter("websocket_path").value)

        client_id = f"vast_ros_{int(time.time()) % 1000000}"
        # VERSION1 keeps callback signatures compatible with common Pi packages;
        # the fallback supports Paho 1.x, which predates callback_api_version.
        try:
            self._client = mqtt.Client(
                callback_api_version=mqtt.CallbackAPIVersion.VERSION1,
                client_id=client_id,
                protocol=mqtt.MQTTv311,
                transport="websockets",
            )
        except (AttributeError, TypeError):
            self._client = mqtt.Client(
                client_id=client_id,
                protocol=mqtt.MQTTv311,
                transport="websockets",
            )
        self._client.ws_set_options(path=ws_path)
        self._client.tls_set()  # Use TLS and the operating system's trusted CA store.
        self._client.on_connect = self._on_connect
        self._client.on_message = self._on_message
        self._client.on_disconnect = self._on_disconnect
        self._client.connect_async(host, port, keepalive=30)
        self._client.loop_start()
        self.get_logger().info(
            f"Connecting to MQTT over TLS WebSockets at {host}:{port}{ws_path}; "
            f"publishing goals on {goal_topic}"
        )

    def _on_connect(self, client, userdata, *args) -> None:
        reason_code = args[-1] if args else 1
        if _reason_failed(reason_code):
            self.get_logger().error(f"MQTT connection failed: {reason_code}")
            return
        result, _mid = client.subscribe(self._topic, qos=1)
        if result != mqtt.MQTT_ERR_SUCCESS:
            self.get_logger().error(f"Could not subscribe to {self._topic} (code {result})")
            return
        self.get_logger().info(f"Connected; subscribed to {self._topic}")

    def _on_disconnect(self, client, userdata, *args) -> None:
        reason_code = args[-1] if args else 0
        if _reason_failed(reason_code):
            self.get_logger().warning(f"MQTT disconnected: {reason_code}; reconnecting")

    def _on_message(self, client, userdata, message) -> None:
        if message.topic != self._topic:
            return
        try:
            latitude, longitude, accuracy, sent_at_ms = parse_ping(message.payload)
        except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
            self.get_logger().warning(f"Ignored invalid ping: {exc}")
            return

        goal = PingGoal()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = self._frame_id
        goal.latitude = latitude
        goal.longitude = longitude
        goal.has_accuracy = accuracy is not None
        goal.accuracy_m = 0.0 if accuracy is None else accuracy
        goal.sent_at_unix_ms = sent_at_ms
        self._publisher.publish(goal)
        self.get_logger().info(f"Published ping goal: lat={latitude:.6f}, lon={longitude:.6f}")

    def destroy_node(self) -> bool:
        self._client.disconnect()
        self._client.loop_stop()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VastPingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
