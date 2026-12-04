"""Bridge ROS compartment actions to the Arduino Mega over USB serial."""

import time

import rclpy
import serial
from ece148_interfaces.msg import CompartmentCommand
from rclpy.node import Node


class MegaServoNode(Node):
    """Translate compartment actions into the Mega's 'servoId,angle' protocol."""

    def __init__(self) -> None:
        super().__init__("mega_servo_node")
        self.declare_parameter("command_topic", "/compartment/command")
        self.declare_parameter("serial_port", "/dev/ttyACM0")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("serial_timeout_sec", 1.0)
        self.declare_parameter("reconnect_interval_sec", 2.0)
        self.declare_parameter("startup_delay_sec", 2.0)
        self.declare_parameter("servo1_open_angle", 150)
        self.declare_parameter("servo1_closed_angle", 60)
        self.declare_parameter("servo2_open_angle", 150)
        self.declare_parameter("servo2_closed_angle", 60)

        self._port = str(self.get_parameter("serial_port").value)
        self._baud = int(self.get_parameter("baud_rate").value)
        self._timeout = max(0.1, float(self.get_parameter("serial_timeout_sec").value))
        self._reconnect_interval = max(
            0.5, float(self.get_parameter("reconnect_interval_sec").value)
        )
        self._startup_delay = max(0.0, float(self.get_parameter("startup_delay_sec").value))
        self._servo1_open = self._angle("servo1_open_angle")
        self._servo1_closed = self._angle("servo1_closed_angle")
        self._servo2_open = self._angle("servo2_open_angle")
        self._servo2_closed = self._angle("servo2_closed_angle")
        self._serial = None
        self._last_connect_attempt = 0.0

        self.create_subscription(
            CompartmentCommand,
            str(self.get_parameter("command_topic").value),
            self._on_command,
            10,
        )
        self.create_timer(self._reconnect_interval, self._connect_if_needed)
        self._connect_if_needed(force=True)
        self.get_logger().info(
            f"Mega servo bridge listening on {self.get_parameter('command_topic').value}"
        )

    def _angle(self, parameter_name: str) -> int:
        angle = int(self.get_parameter(parameter_name).value)
        if not 0 <= angle <= 180:
            raise ValueError(f"{parameter_name} must be between 0 and 180 degrees")
        return angle

    def _connect_if_needed(self, force: bool = False) -> bool:
        if self._serial is not None and self._serial.is_open:
            return True
        now = time.monotonic()
        if not force and now - self._last_connect_attempt < self._reconnect_interval:
            return False
        self._last_connect_attempt = now
        try:
            self._serial = serial.Serial(
                port=self._port,
                baudrate=self._baud,
                timeout=self._timeout,
                write_timeout=self._timeout,
            )
            # USB serial opening may reset the Mega; wait until its setup() is done.
            if self._startup_delay:
                time.sleep(self._startup_delay)
            self._serial.reset_input_buffer()
            self.get_logger().info(f"Connected to Arduino Mega on {self._port} at {self._baud} baud")
            return True
        except (serial.SerialException, OSError, ValueError) as exc:
            self._serial = None
            self.get_logger().warning(f"Could not open Mega serial port {self._port}: {exc}")
            return False

    @staticmethod
    def _targets_for_action(action: str, servo1_open: int, servo1_closed: int,
                            servo2_open: int, servo2_closed: int):
        if action == "OPEN_BANDAID":
            return ((1, servo1_open), (2, servo2_closed))
        if action == "OPEN_OTHER":
            return ((1, servo1_closed), (2, servo2_open))
        if action == "CLOSE_BOTH":
            return ((1, servo1_closed), (2, servo2_closed))
        return None

    def _send_servo(self, servo_id: int, angle: int) -> None:
        if self._serial is None or not self._serial.is_open:
            raise serial.SerialException("Mega serial port is not connected")
        self._serial.write(f"{servo_id},{angle}\n".encode("ascii"))
        reply = self._serial.readline().decode("ascii", errors="replace").strip()
        expected = f"OK:S{servo_id}={angle}"
        if reply != expected:
            raise serial.SerialException(f"Mega reply was {reply!r}; expected {expected!r}")

    def _on_command(self, msg: CompartmentCommand) -> None:
        action = msg.action.strip().upper()
        targets = self._targets_for_action(
            action,
            self._servo1_open,
            self._servo1_closed,
            self._servo2_open,
            self._servo2_closed,
        )
        if targets is None:
            self.get_logger().warning(f"Ignoring unknown compartment action: {action!r}")
            return
        if not self._connect_if_needed():
            self.get_logger().error(f"Cannot execute {action}: Mega is not connected")
            return

        try:
            for servo_id, angle in targets:
                self._send_servo(servo_id, angle)
            self.get_logger().info(f"Executed {action} on Mega (command {msg.command_id})")
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f"Failed to execute {action}: {exc}")
            if self._serial is not None:
                try:
                    self._serial.close()
                except serial.SerialException:
                    pass
            self._serial = None

    def destroy_node(self):
        if self._serial is not None and self._serial.is_open:
            self._serial.close()
            self._serial = None
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MegaServoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
