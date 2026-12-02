"""Publish NMEA GGA fixes received from the NTRIP client's TCP server."""

import math
import socket
import threading
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus


def _verify_checksum(sentence: str) -> bool:
    """Accept sentences without checksums; validate them when supplied."""
    if "*" not in sentence:
        return True
    body, checksum = sentence.rsplit("*", 1)
    if len(checksum) < 2:
        return False
    value = 0
    for char in body.lstrip("$"):
        value ^= ord(char)
    try:
        return value == int(checksum[:2], 16)
    except ValueError:
        return False


def _nmea_coordinate(raw: str, hemisphere: str, degree_digits: int) -> float:
    """Convert NMEA degrees/minutes coordinates to signed decimal degrees."""
    if len(raw) <= degree_digits:
        raise ValueError("coordinate field is too short")
    degrees = float(raw[:degree_digits])
    minutes = float(raw[degree_digits:])
    if not 0.0 <= minutes < 60.0:
        raise ValueError("coordinate minutes are outside [0, 60)")
    decimal = degrees + minutes / 60.0
    if hemisphere in ("S", "W"):
        decimal = -decimal
    elif hemisphere not in ("N", "E"):
        raise ValueError("invalid coordinate hemisphere")
    return decimal


def parse_gga(sentence: str) -> Optional[Tuple[float, float, float, int]]:
    """Return latitude, longitude, altitude MSL, and fix quality for a GGA line."""
    sentence = sentence.strip()
    if not sentence.startswith("$") or not _verify_checksum(sentence):
        return None

    fields = sentence.split("*", 1)[0].split(",")
    # Accept all talker IDs, for example $GPGGA and $GNGGA.
    if not fields[0].endswith("GGA") or len(fields) < 10:
        return None
    try:
        quality = int(fields[6] or "0")
        if quality <= 0:
            return None
        latitude = _nmea_coordinate(fields[2], fields[3], 2)
        longitude = _nmea_coordinate(fields[4], fields[5], 3)
        altitude = float(fields[9])
        if not (-90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0):
            return None
        if not math.isfinite(altitude):
            return None
        return latitude, longitude, altitude, quality
    except (ValueError, IndexError):
        return None


class NtripGpsNode(Node):
    def __init__(self) -> None:
        super().__init__("ntrip_gps_node")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 5000)
        self.declare_parameter("topic", "/gps/fix")
        self.declare_parameter("frame_id", "gps_link")
        self.declare_parameter("reconnect_delay_sec", 2.0)

        self._host = str(self.get_parameter("host").value)
        self._port = int(self.get_parameter("port").value)
        self._frame_id = str(self.get_parameter("frame_id").value)
        self._reconnect_delay = max(0.2, float(self.get_parameter("reconnect_delay_sec").value))
        topic = str(self.get_parameter("topic").value)
        self._publisher = self.create_publisher(NavSatFix, topic, 10)
        self._stop_event = threading.Event()
        self._worker = threading.Thread(target=self._receive_loop, daemon=True)
        self._worker.start()
        self.get_logger().info(f"Reading NMEA from {self._host}:{self._port}; publishing {topic}")

    def _receive_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                with socket.create_connection((self._host, self._port), timeout=5.0) as stream:
                    stream.settimeout(1.0)
                    buffer = bytearray()
                    self.get_logger().info("Connected to NTRIP GPS TCP stream")
                    while not self._stop_event.is_set():
                        try:
                            chunk = stream.recv(4096)
                        except socket.timeout:
                            continue
                        if not chunk:
                            break
                        buffer.extend(chunk)
                        if len(buffer) > 16384:
                            # Retain only a tail in case a malformed stream omitted newlines.
                            del buffer[:-4096]
                        while b"\n" in buffer:
                            raw_line, _, remainder = buffer.partition(b"\n")
                            buffer = bytearray(remainder)
                            try:
                                sentence = raw_line.decode("ascii", errors="ignore").strip()
                            except UnicodeDecodeError:
                                continue
                            parsed = parse_gga(sentence)
                            if parsed is not None:
                                self._publish_fix(*parsed)
            except OSError as exc:
                if not self._stop_event.is_set():
                    self.get_logger().warning(f"GPS TCP stream unavailable ({exc}); retrying")
            if not self._stop_event.is_set():
                self._stop_event.wait(self._reconnect_delay)

    def _publish_fix(self, latitude: float, longitude: float, altitude: float, _quality: int) -> None:
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = latitude
        msg.longitude = longitude
        msg.altitude = altitude
        # GGA does not provide a full covariance matrix. Mark it unknown.
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self._publisher.publish(msg)

    def destroy_node(self) -> bool:
        self._stop_event.set()
        if self._worker.is_alive():
            self._worker.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NtripGpsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
