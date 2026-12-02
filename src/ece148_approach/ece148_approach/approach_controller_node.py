"""Turn an A gesture into bounded Donkeycar steering/throttle commands."""

import time

import rclpy
from ece148_interfaces.msg import ApproachRequest, DonkeycarDriveCommand, PersonObservation
from rclpy.node import Node
from std_msgs.msg import String


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class ApproachControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("approach_controller_node")
        self.declare_parameter("request_topic", "/approach/request")
        self.declare_parameter("person_topic", "/person/observation")
        self.declare_parameter("drive_topic", "/approach/drive_command")
        self.declare_parameter("status_topic", "/approach/status")
        self.declare_parameter("allow_motion", False)
        self.declare_parameter("stop_distance_m", 1.0)
        self.declare_parameter("max_observation_age_sec", 0.5)
        self.declare_parameter("request_timeout_sec", 0.75)
        self.declare_parameter("min_person_confidence", 0.50)
        self.declare_parameter("forward_throttle", -0.05)
        self.declare_parameter("steering_gain", 0.5)
        self.declare_parameter("steering_sign", -1.0)
        self.declare_parameter("max_abs_steering", 0.25)

        self._active = False
        self._request_time = 0.0
        self._observation = None
        self._observation_time = 0.0
        self._allow_motion = bool(self.get_parameter("allow_motion").value)
        self._stop_distance = float(self.get_parameter("stop_distance_m").value)
        self._max_age = float(self.get_parameter("max_observation_age_sec").value)
        self._request_timeout = max(0.1, float(self.get_parameter("request_timeout_sec").value))
        self._min_confidence = float(self.get_parameter("min_person_confidence").value)
        self._throttle = float(self.get_parameter("forward_throttle").value)
        self._steering_gain = float(self.get_parameter("steering_gain").value)
        self._steering_sign = float(self.get_parameter("steering_sign").value)
        self._max_steering = abs(float(self.get_parameter("max_abs_steering").value))
        self._drive_pub = self.create_publisher(DonkeycarDriveCommand, str(self.get_parameter("drive_topic").value), 10)
        self._status_pub = self.create_publisher(String, str(self.get_parameter("status_topic").value), 10)
        self.create_subscription(ApproachRequest, str(self.get_parameter("request_topic").value), self._on_request, 10)
        self.create_subscription(PersonObservation, str(self.get_parameter("person_topic").value), self._on_person, 10)
        self.create_timer(0.1, self._control)
        self.get_logger().info("Approach controller is DISARMED; allow_motion defaults to false")

    def _on_request(self, msg: ApproachRequest) -> None:
        self._active = bool(msg.active)
        self._request_time = time.monotonic()
        if not self._active:
            self._status("approach disarmed")

    def _on_person(self, msg: PersonObservation) -> None:
        self._observation = msg
        self._observation_time = time.monotonic()

    def _status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)

    def _publish(self, enabled: bool, steering: float = 0.0, throttle: float = 0.0) -> None:
        command = DonkeycarDriveCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.enabled = enabled
        command.steering = steering
        command.throttle = throttle
        command.mode = "person_approach"
        self._drive_pub.publish(command)

    def _control(self) -> None:
        if not self._active:
            self._publish(False)
            return
        if not self._allow_motion:
            self._publish(False)
            self._status("approach requested but motion is inhibited (allow_motion=false)")
            return

        if time.monotonic() - self._request_time > self._request_timeout:
            self._active = False
            self._publish(False)
            self._status("approach disarmed: gesture request heartbeat timed out")
            return

        observation = self._observation
        if observation is None or time.monotonic() - self._observation_time > self._max_age:
            self._publish(True, 0.0, 0.0)
            self._status("approach paused: person observation missing or stale")
            return
        if not observation.valid or observation.confidence < self._min_confidence:
            self._publish(True, 0.0, 0.0)
            self._status("approach paused: no confident person detection")
            return

        if observation.distance_m <= self._stop_distance:
            self._publish(True, 0.0, 0.0)
            self._status(f"arrived: person is {observation.distance_m:.2f} m away")
            return

        steering = clamp(
            self._steering_sign * self._steering_gain * observation.center_x_normalized,
            -self._max_steering,
            self._max_steering,
        )
        self._publish(True, steering, self._throttle)
        self._status(f"approaching: person is {observation.distance_m:.2f} m away")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ApproachControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
