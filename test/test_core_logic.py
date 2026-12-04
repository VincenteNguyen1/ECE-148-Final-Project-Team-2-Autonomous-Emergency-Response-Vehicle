"""Unit checks for dependency-free parsing and navigation math functions."""

import ast
import json
import math
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Optional, Tuple


WORKSPACE = Path(__file__).resolve().parents[1]


def load_functions(relative_path, function_names, namespace):
    """Load selected real function definitions without importing ROS 2 modules."""
    source_path = WORKSPACE / relative_path
    tree = ast.parse(source_path.read_text(encoding="utf-8"), filename=str(source_path))
    functions = [
        node
        for node in tree.body
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
        and node.name in function_names
    ]
    found = {node.name for node in functions}
    if found != set(function_names):
        raise AssertionError(f"Missing functions in {relative_path}: {set(function_names) - found}")
    module = ast.Module(body=functions, type_ignores=[])
    exec(compile(module, str(source_path), "exec"), namespace)
    return namespace


GPS = load_functions(
    Path("src/ece148_gps_bridge/ece148_gps_bridge/ntrip_gps_node.py"),
    {"_verify_checksum", "_nmea_coordinate", "parse_gga"},
    {"math": math, "Optional": Optional, "Tuple": Tuple},
)
PING = load_functions(
    Path("src/ece148_vast_ping/ece148_vast_ping/vast_ping_node.py"),
    {"parse_ping"},
    {"json": json, "math": math, "time": time, "Any": Any, "Optional": Optional, "Tuple": Tuple},
)
GEO = load_functions(
    Path("src/ece148_navigation/ece148_navigation/ping_navigation_node.py"),
    {"haversine_m", "local_enu_m"},
    {"math": math, "EARTH_RADIUS_M": 6371008.8},
)


def load_gps_course_node():
    source_path = WORKSPACE / "src/ece148_navigation/ece148_navigation/gps_course_node.py"
    tree = ast.parse(source_path.read_text(encoding="utf-8"), filename=str(source_path))
    node_class = next(
        node
        for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "GpsCourseNode"
    )
    namespace = {
        "math": math,
        "EARTH_RADIUS_M": 6371008.8,
        "Optional": Optional,
        "Tuple": Tuple,
        "Node": object,
        "NavSatFix": object,
        "VehicleHeading": lambda: SimpleNamespace(
            header=SimpleNamespace(stamp=None, frame_id=""), yaw_rad=0.0
        ),
    }
    exec(compile(ast.Module(body=[node_class], type_ignores=[]), str(source_path), "exec"), namespace)
    return namespace["GpsCourseNode"]


GpsCourseNodeUnderTest = load_gps_course_node()


class GgaParsingTests(unittest.TestCase):
    def test_known_gga_sentence_and_checksum(self):
        sentence = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47"
        result = GPS["parse_gga"](sentence)
        self.assertIsNotNone(result)
        latitude, longitude, altitude, quality = result
        self.assertAlmostEqual(latitude, 48.1173, places=5)
        self.assertAlmostEqual(longitude, 11.5166667, places=5)
        self.assertEqual((altitude, quality), (545.4, 1))

    def test_rejects_bad_checksum_and_no_fix(self):
        sentence = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*00"
        self.assertIsNone(GPS["parse_gga"](sentence))
        self.assertIsNone(GPS["parse_gga"]("$GNGGA,123519,,,,,0,00,99.9,,,,,,"))


class PingValidationTests(unittest.TestCase):
    def test_accepts_valid_ping_and_optional_accuracy(self):
        payload = json.dumps({"lat": 32.88, "lon": -117.23, "acc": 2.5, "t": 1700000000000}).encode()
        self.assertEqual(PING["parse_ping"](payload, now_ms=1700000000000), (32.88, -117.23, 2.5, 1700000000000))

    def test_rejects_out_of_range_and_stale_ping(self):
        future_payload = json.dumps({"lat": 91, "lon": 0, "t": 1700000000000}).encode()
        with self.assertRaises(ValueError):
            PING["parse_ping"](future_payload, now_ms=1700000000000)
        old_payload = json.dumps({"lat": 32, "lon": -117, "t": 1700000000000}).encode()
        with self.assertRaises(ValueError):
            PING["parse_ping"](old_payload, now_ms=1700000120001)

    def test_rejects_boolean_coordinates(self):
        payload = json.dumps({"lat": True, "lon": -117.23, "t": 1700000000000}).encode()
        with self.assertRaises(ValueError):
            PING["parse_ping"](payload, now_ms=1700000000000)


class NavigationMathTests(unittest.TestCase):
    def test_local_enu_and_haversine_are_consistent_for_small_offsets(self):
        distance = GEO["haversine_m"](32.0, -117.0, 32.0, -116.999)
        east, north = GEO["local_enu_m"](32.0, -117.0, 32.0, -116.999)
        self.assertGreater(east, 0.0)
        self.assertAlmostEqual(north, 0.0, places=6)
        self.assertAlmostEqual(distance, math.hypot(east, north), delta=0.01)

    def test_gps_course_expires_when_stationary_or_fix_is_invalid(self):
        class Publisher:
            def __init__(self):
                self.messages = []

            def publish(self, message):
                self.messages.append(message)

        def fix(latitude, longitude, stamp_sec, status=0):
            return SimpleNamespace(
                status=SimpleNamespace(status=status),
                latitude=latitude,
                longitude=longitude,
                header=SimpleNamespace(
                    stamp=SimpleNamespace(sec=stamp_sec, nanosec=0)
                ),
            )

        node = GpsCourseNodeUnderTest.__new__(GpsCourseNodeUnderTest)
        node._baseline = 0.75
        node._max_interval = 15.0
        node._last_fix = None
        node._last_heading = None
        node._publisher = Publisher()

        node._on_fix(fix(0.0, 0.0, 100))
        node._on_fix(fix(0.0, 0.0, 101))
        self.assertEqual(node._publisher.messages, [])

        node._on_fix(fix(0.0, 0.00001, 102))
        self.assertEqual(len(node._publisher.messages), 1)
        self.assertAlmostEqual(node._last_heading, math.pi / 2.0, places=4)

        node._on_fix(fix(0.0, 0.00001, 103))
        self.assertEqual(len(node._publisher.messages), 1)
        node._on_fix(fix(0.0, 0.00001, 104, status=-1))
        self.assertIsNone(node._last_heading)
        self.assertIsNone(node._last_fix)


if __name__ == "__main__":
    unittest.main()
