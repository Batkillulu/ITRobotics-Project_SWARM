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


def send_command(device, left_speed, right_speed, debug=False):
    report = build_report(left_speed, right_speed)
    written = device.write(report)
    if debug:
        print(
            f"write={written} bytes, command=({left_speed}, {right_speed}), "
            f"report={report.hex(' ')}"
        )


def stop(device, debug=False):
    send_command(device, 0, 0, debug)


def main():
    device = hid.Device(vid=VENDOR_ID, pid=PRODUCT_ID)
    device.nonblocking = True
    debug = "--debug" in sys.argv
    time.sleep(2)

    print("mBot HID controller started")
    print("Press Z/S/Q/D in this terminal; SPACE = stop, ESC = quit")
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
                if key == "z":
                    command = (200, 200)
                    print(f"selected command={command}", flush=True)
                elif key == "s":
                    command = (-200, -200)
                    print(f"selected command={command}", flush=True)
                elif key == "q":
                    command = (-150, 150)
                    print(f"selected command={command}", flush=True)
                elif key == "d":
                    command = (150, -150)
                    print(f"selected command={command}", flush=True)
                elif key == " ":
                    command = (0, 0)
                    print(f"selected command={command}", flush=True)
                elif key == "\x1b":
                    break
                else:
                    continue

                if debug:
                    print(f"selected command={command}", flush=True)
                send_command(device, command[0], command[1], debug)

            time.sleep(0.05)
    finally:
        stop(device, debug)
        device.close()


if __name__ == "__main__":
    main()