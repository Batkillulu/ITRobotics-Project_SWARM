"""Drive mBots with an Xbox controller (Bluetooth) through the Makeblock HID dongles.

Put this file in mBot/python/ (next to HIDCommunicationHandler.py) and run:

    pip install pygame
    python xbox_control.py            # normal use
    python xbox_control.py --debug    # prints raw axes/buttons to check the mapping

Controls
    Left stick Y ........ forward / backward
    Left stick X ........ turn          (set AXIS_TURN = 2 to use the right stick)
    Right trigger (RT) .. boost (max speed goes from SPEED_NORMAL to SPEED_BOOST)
    LB / RB ............. previous / next target (all -> mBot#0 -> mBot#1 ...)
    B or Start .......... emergency stop
    Ctrl+C .............. quit (stops every mBot first)
"""

import argparse
import contextlib
import io
import math
import os
import sys
import time

# Keep receiving controller events while the terminal (not a pygame window) has focus.
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import pygame

from HIDCommunicationHandler import HIDCommunicationHandler
from sendCommandTomBot import _motor_command

# --- Tunables ---------------------------------------------------------------
AXIS_FORWARD = 1      # left stick Y (up = negative)
AXIS_TURN = 0         # left stick X (use 2 for right stick X)
AXIS_RT = 5           # right trigger: -1 released ... +1 fully pressed (SDL2)
BTN_B, BTN_LB, BTN_RB, BTN_START = 1, 4, 5, 7

DEADZONE = 0.15
SPEED_NORMAL = 140    # max wheel speed without boost (0-250)
SPEED_BOOST = 250     # max wheel speed with RT fully pressed (firmware caps at 250)
SEND_PERIOD = 0.08    # min delay between two HID sends (sendData already sleeps 50 ms)
KEEPALIVE = 0.5       # resend the current command at least this often
LOOP_PERIOD = 0.01

# Smooth steering
EXPO = 1.7            # stick response curve: 1.0 = linear, higher = finer control near center
TURN_GAIN = 0.7       # 0-1: how strongly the X axis steers (lower = wider, gentler arcs)
MOTOR_MIN = 60        # lowest wheel speed that really moves the mBot (below it the motors stall)
RAMP = 3.0            # acceleration: full-scale change per second (3.0 = 0 -> max in ~0.33 s)
# ----------------------------------------------------------------------------

ALL = "all"


def apply_deadzone(value):
    """Zero inside the deadzone, then rescale so the output still reaches +-1."""
    if abs(value) < DEADZONE:
        return 0.0
    sign = 1.0 if value > 0 else -1.0
    return sign * (abs(value) - DEADZONE) / (1.0 - DEADZONE)


def shape(value):
    """Exponential response curve: gentle near the center, full range at the edge."""
    return math.copysign(abs(value) ** EXPO, value)


def mix(forward, turn):
    """Arcade drive: stick values in [-1, 1] -> (left, right) wheel values in [-1, 1].

    Matches the repo's convention: turning right = left wheel forward, right wheel backward.
    Scaling by the biggest value keeps the ratio between wheels, so the curve stays smooth.
    """
    left = forward + turn * TURN_GAIN
    right = forward - turn * TURN_GAIN
    biggest = max(abs(left), abs(right), 1.0)
    return left / biggest, right / biggest


def approach(current, target, max_step):
    """Move current toward target by at most max_step (acceleration limit)."""
    return current + max(-max_step, min(max_step, target - current))


def to_speed(value, limit):
    """Wheel value in [-1, 1] -> motor speed, skipping the dead range below MOTOR_MIN."""
    if abs(value) < 0.02:
        return 0
    top = max(limit, MOTOR_MIN)
    return int(round(math.copysign(MOTOR_MIN + (top - MOTOR_MIN) * abs(value), value)))


def send(handler, target, left, right):
    """Send one motor command to one mBot (index) or to all of them."""
    payload = _motor_command(left, right)
    indexes = range(handler.mBots_nb) if target == ALL else (target,)
    for index in indexes:
        try:
            # sendData prints a line per call; silence it to keep the console readable.
            with contextlib.redirect_stdout(io.StringIO()):
                handler.sendData(index, payload)
        except Exception as error:  # keep driving the other robots
            print("[WARN] mBot#%s: %s" % (index, error))


def stop_all(handler):
    send(handler, ALL, 0, 0)


def open_joystick(device_index=0):
    # Do not quit()/init() the joystick module here: that re-emits
    # JOYDEVICEREMOVED/ADDED events and would loop forever.
    if pygame.joystick.get_count() <= device_index:
        return None
    joystick = pygame.joystick.Joystick(device_index)
    print("[INFO] Controller: %s (%d axes, %d buttons)"
          % (joystick.get_name(), joystick.get_numaxes(), joystick.get_numbuttons()))
    return joystick


def describe(target):
    return "all mBots" if target == ALL else "mBot#%s" % target


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0]) # type: ignore
    parser.add_argument("--debug", action="store_true", help="print raw axes/buttons")
    args = parser.parse_args(argv)

    pygame.init()
    pygame.joystick.init()

    handler = HIDCommunicationHandler()
    if handler.mBots_nb == 0:
        handler.closeHIDConnection()
        raise RuntimeError("No mBot HID dongle found (VID 0x0416, PID 0xFFFF).")

    joystick = open_joystick()
    if joystick is None:
        print("[INFO] Waiting for the controller (press the Xbox button)...")

    targets = [ALL] + list(range(handler.mBots_nb))
    target_pos = 0
    last_command = (0, 0)
    last_sent_at = 0.0
    wheels = [0.0, 0.0]   # smoothed wheel values in [-1, 1]
    last_loop = time.monotonic()
    print("[INFO] Target: %s. Ctrl+C to quit." % describe(ALL))

    try:
        stop_all(handler)
        while True:
            force_stop = False
            for event in pygame.event.get():
                if event.type == pygame.JOYDEVICEADDED:
                    if joystick is None:
                        joystick = open_joystick(event.device_index)
                elif event.type == pygame.JOYDEVICEREMOVED:
                    if joystick is not None and event.instance_id == joystick.get_instance_id():
                        print("[WARN] Controller disconnected -> stop")
                        joystick = None
                        force_stop = True
                elif event.type == pygame.JOYBUTTONDOWN:
                    if event.button in (BTN_B, BTN_START):
                        force_stop = True
                    elif event.button in (BTN_LB, BTN_RB):
                        step = 1 if event.button == BTN_RB else -1
                        send(handler, targets[target_pos], 0, 0)  # stop the old target
                        target_pos = (target_pos + step) % len(targets)
                        last_command = (0, 0)
                        wheels[0] = wheels[1] = 0.0
                        print("[INFO] Target: %s" % describe(targets[target_pos]))

            now = time.monotonic()
            dt = now - last_loop
            last_loop = now

            command = (0, 0)
            if joystick is not None and not force_stop:
                forward = shape(-apply_deadzone(joystick.get_axis(AXIS_FORWARD)))
                turn = shape(apply_deadzone(joystick.get_axis(AXIS_TURN)))
                boost = 0.0
                if joystick.get_numaxes() > AXIS_RT:
                    boost = max(0.0, min(1.0, (joystick.get_axis(AXIS_RT) + 1.0) / 2.0))
                limit = SPEED_NORMAL + (SPEED_BOOST - SPEED_NORMAL) * boost
                want_left, want_right = mix(forward, turn)
                step = RAMP * dt
                wheels[0] = approach(wheels[0], want_left, step)
                wheels[1] = approach(wheels[1], want_right, step)
                command = (to_speed(wheels[0], limit), to_speed(wheels[1], limit))
                if args.debug:
                    axes = [round(joystick.get_axis(i), 2) for i in range(joystick.get_numaxes())]
                    print("axes=%s -> cmd=%s   " % (axes, command), end="\r")
            else:
                wheels[0] = wheels[1] = 0.0  # stop / no controller: no ramp, stop at once

            target = targets[target_pos]
            if force_stop:
                send(handler, ALL, 0, 0)
                last_command, last_sent_at = (0, 0), now
            elif now - last_sent_at >= SEND_PERIOD and (
                command != last_command or now - last_sent_at >= KEEPALIVE
            ):
                send(handler, target, *command)
                last_command, last_sent_at = command, now

            time.sleep(LOOP_PERIOD)
    except KeyboardInterrupt:
        print("\n[INFO] Stopping all mBots.")
    finally:
        try:
            stop_all(handler)
        finally:
            handler.closeHIDConnection()
            pygame.quit()
    return 0


if __name__ == "__main__":
    sys.exit(main())
