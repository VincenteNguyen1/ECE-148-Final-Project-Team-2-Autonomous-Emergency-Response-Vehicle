import argparse
import glob
import os
import struct
import sys
import time

# Linux joystick event format: unsigned int time (ms), short value, unsigned char type, unsigned char number
EVENT_FORMAT = "IhBB"
EVENT_SIZE = struct.calcsize(EVENT_FORMAT)

JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80


def find_joysticks():
    return sorted(glob.glob("/dev/input/js*"))


def main():
    parser = argparse.ArgumentParser(description="Test a Linux joystick via /dev/input/jsX")
    parser.add_argument(
        "device",
        nargs="?",
        default=None,
        help="Path to joystick device (e.g., /dev/input/js0). Auto-detects if omitted.",
    )
    parser.add_argument(
        "--deadzone",
        type=int,
        default=500,
        help="Minimum axis delta (0-32767) to print live updates (default: 500)",
    )
    args = parser.parse_args()

    devices = find_joysticks()
    dev_path = args.device or (devices[0] if devices else None)

    if not dev_path or not os.path.exists(dev_path):
        print("No joystick device found under /dev/input/js*.")
        if devices:
            print("Available devices:", ", ".join(devices))
        sys.exit(1)

    print(f"Opening {dev_path} ... (Press Ctrl+C to exit)")
    last_axis = {}

    try:
        with open(dev_path, "rb") as js:
            while True:
                data = js.read(EVENT_SIZE)
                if len(data) < EVENT_SIZE:
                    time.sleep(0.01)
                    continue

                ts_ms, value, ev_type, number = struct.unpack(EVENT_FORMAT, data)
                is_init = bool(ev_type & JS_EVENT_INIT)
                kind = ev_type & ~JS_EVENT_INIT
                tag = "[INIT] " if is_init else ""

                if kind == JS_EVENT_BUTTON:
                    state = "PRESSED " if value else "RELEASED"
                    print(f"{tag}t={ts_ms:10d} ms | Button {number:2d} -> {state}")
                elif kind == JS_EVENT_AXIS:
                    prev = last_axis.get(number)
                    if is_init or prev is None or abs(value - prev) >= args.deadzone or value == 0:
                        last_axis[number] = value
                        norm = value / 32767.0
                        print(f"{tag}t={ts_ms:10d} ms | Axis   {number:2d} -> {value:6d} ({norm:+.3f})")
    except PermissionError:
        print(f"Permission denied reading {dev_path}. Try adding your user to the 'input' group or running with sudo.")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
