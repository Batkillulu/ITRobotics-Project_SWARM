import os
from pathlib import Path
import sys
import time
import msvcrt

if os.name == "nt":
    _dll_directory = os.add_dll_directory(str(Path(__file__).resolve().parent))

import hid

# From the mBot Linux udev rule: idVendor=0416, idProduct=ffff
VENDOR_ID = 0x0416
PRODUCT_ID = 0xFFFF

# The HID descriptor declares a 30-byte output report. The first byte is the
# Makeblock frame length, not a HID repsort ID.
REPORT_LENGTH = 30
HID_WRITE_RETRIES = 2
HID_WRITE_RETRY_DELAY = 0.1
ALL_ROBOTS = "all"


def build_report(left_speed, right_speed):
    left_speed = max(-250, min(250, left_speed))
    right_speed = max(-250, min(250, right_speed))

    left_sign = 1 if left_speed < 0 else 0
    right_sign = 1 if right_speed < 0 else 0

    left_speed = abs(left_speed)
    right_speed = abs(right_speed)

    # Makeblock motor command: length, command type, wheel signs and speeds.
    payload = [
        0x05,       # data length
        0x02,       # motor command (mBotRemoteControl.ino)
        left_sign,
        left_speed,
        right_sign,
        right_speed,
    ]

    frame = [0x1D, 0xFF, 0x55] + payload
    frame += [0x00] * (REPORT_LENGTH - len(frame))
    return bytes([0x00] + frame)


def is_pending_write_error(error):
    error_text = str(error)
    return (
        "0x000003E5" in error_text
        or "ERROR_IO_PENDING" in error_text
    )


def send_command(path, left_speed, right_speed, debug=False):
    report = build_report(left_speed, right_speed)
    for attempt in range(HID_WRITE_RETRIES):
        device = None
        try:
            # Use one native HID handle for exactly one report. The bundled
            # Windows hidapi can leave a persistent handle overlapped.
            device = hid.Device(path=path)
            device.nonblocking = False
            written = device.write(report)
            break
        except hid.HIDException as error:
            if (
                not is_pending_write_error(error)
                or attempt == HID_WRITE_RETRIES - 1
            ):
                raise
            time.sleep(HID_WRITE_RETRY_DELAY)
        finally:
            if device is not None:
                device.close()
    if written != len(report):
        raise IOError(
            f"Could not send the complete HID report: "
            f"wrote {written} of {len(report)} bytes"
        )
    if debug:
        print(
            f"write={written} bytes, command=({left_speed}, {right_speed}), "
            f"report={report.hex(' ')}"
        )


def send_command_to_all(paths, left_speed, right_speed, debug=False):
    for robot_index, path in enumerate(paths, start=1):
        try:
            send_command(path, left_speed, right_speed, debug)
        except (hid.HIDException, OSError, IOError) as error:
            raise RuntimeError(
                f"Could not command robot #{robot_index} "
                f"through HID path {path!r}: {error}"
            ) from error


def stop_all(paths, debug=False):
    send_command_to_all(paths, 0, 0, debug)


def _target_indexes(paths, target):
    if target == ALL_ROBOTS:
        return range(len(paths))
    if isinstance(target, bool) or not isinstance(target, int):
        raise ValueError(
            f"target must be a robot number from 1 to {len(paths)} "
            f"or {ALL_ROBOTS!r}"
        )
    if not 1 <= target <= len(paths):
        raise ValueError(
            f"robot number must be between 1 and {len(paths)}"
        )
    return (target - 1,)


def move(paths, target, left_speed, right_speed, debug=False):
    """Move one robot or all robots using independent wheel speeds."""
    selected_indexes = _target_indexes(paths, target)
    failures = []
    for index in selected_indexes:
        path = paths[index]
        try:
            send_command(path, left_speed, right_speed, debug)
            if debug:
                print(
                    f"mBot #{index + 1}: HID report written to {path!r}",
                    flush=True,
                )
        except (hid.HIDException, OSError, IOError) as error:
            failures.append((index + 1, path, error))
    if failures:
        details = "; ".join(
            f"mBot #{index} at HID path {path!r}: {error}"
            for index, path, error in failures
        )
        raise RuntimeError(
            f"Command {target!r} ({left_speed}, {right_speed}) failed for "
            f"{len(failures)} of {len(selected_indexes)} selected mBots; "
            f"all selected dongles were attempted. {details}"
        ) from failures[0][2]


def forward(paths, target=ALL_ROBOTS, speed=200, debug=False):
    move(paths, target, speed, speed, debug)


def backward(paths, target=ALL_ROBOTS, speed=200, debug=False):
    move(paths, target, -speed, -speed, debug)


def turn_left(paths, target=ALL_ROBOTS, speed=150, debug=False):
    move(paths, target, -speed, speed, debug)


def turn_right(paths, target=ALL_ROBOTS, speed=150, debug=False):
    move(paths, target, speed, -speed, debug)


def stop(paths, target=ALL_ROBOTS, debug=False):
    move(paths, target, 0, 0, debug)


def open_devices():
    matching_devices = sorted(
        hid.enumerate(VENDOR_ID, PRODUCT_ID),
        key=lambda device: str(device["path"]),
    )
    paths = [device["path"] for device in matching_devices]
    return paths, matching_devices


def main():
    debug = "--debug" in sys.argv
    paths, matching_devices = open_devices()
    if not paths:
        raise RuntimeError(
            f"No mBot HID devices found (VID={VENDOR_ID:04X}, "
            f"PID={PRODUCT_ID:04X})."
        )
    time.sleep(2)

    print(f"mBot HID controller started for {len(paths)} bots")
    for index, matching_device in enumerate(matching_devices):
        print(
            f"mBot #{index + 1}: path={matching_device['path']}, "
            f"serial={matching_device.get('serial_number')!r}"
        )
    print(
        "Z/S/Q/D = move all; 1-5 = select one mBot; "
        "SPACE = stop all; ESC = quit"
    )
    if debug:
        print(
            f"HID output report length: {REPORT_LENGTH} bytes "
            f"(+ 1 report-ID byte)"
        )
        print("Console keyboard diagnostics enabled.")

    try:
        command = (0, 0)
        while True:
            if msvcrt.kbhit():
                key = msvcrt.getwch().lower()
                if debug:
                    print(f"key={key!r}", flush=True)
                target = ALL_ROBOTS
                if key == "z":
                    command = (200, 200)
                elif key == "s":
                    command = (-200, -200)
                elif key == "q":
                    command = (-150, 150)
                elif key == "d":
                    command = (150, -150)
                elif key == " ":
                    command = (0, 0)
                elif key in "12345":
                    robot_number = int(key)
                    if robot_number > len(paths):
                        print(
                            f"No mBot #{robot_number}; detected {len(paths)}.",
                            flush=True,
                        )
                        continue
                    target = robot_number
                    command = (200, 200)
                    print(
                        f"Testing mBot #{robot_number} at "
                        f"{paths[robot_number - 1]!r}.",
                        flush=True,
                    )
                elif key == "\x1b":
                    break
                else:
                    continue

                if debug:
                    print(
                        f"selected target={target!r}, command={command}",
                        flush=True,
                    )
                move(paths, target, command[0], command[1], debug)

            time.sleep(0.05)
    finally:
        try:
            stop(paths, ALL_ROBOTS, debug)
        except (hid.HIDException, IOError, RuntimeError) as error:
            print(f"Could not stop all mBots during shutdown: {error}")


if __name__ == "__main__":
    main()