"""Run a multi-round mBot green-light/red-light game."""

import argparse
import random
import sys
import time

from HIDCommunicationHandler import HIDCommunicationHandler
from sendCommandTomBot import _motor_command
from xbox_control import LOOP_PERIOD, XboxRobotController


DEFAULT_ROUNDS = 2
GREEN_LIGHT_DURATION = 4.0
FAILURE_RATE = 0.40
CONTINUE_DURATION = 0.8
RETURN_DURATION = 4.5
MBOT_FORWARD_SPEED = 150


def _send_to_all(handler, left_speed, right_speed):
	payload = _motor_command(left_speed, right_speed)
	first_error = None
	for robot in range(handler.mBots_nb):
		try:
			handler.sendData(robot, payload)
		except Exception as error:
			if first_error is None:
				first_error = error
	if first_error is not None:
		raise RuntimeError("Could not send motor command to all mBots.") \
			from first_error


def _send_mbot_states(
	handler, moving_robots=(), left_speed=0, right_speed=0, excluded_robots=()
):
	"""Move selected robots at the requested speed and stop the others."""
	moving_robots = set(moving_robots)
	excluded_robots = set(excluded_robots)
	first_error = None
	for robot in range(handler.mBots_nb):
		if robot in excluded_robots:
			continue
		speeds = (
			(left_speed, right_speed) if robot in moving_robots else (0, 0)
		)
		try:
			handler.sendData(robot, _motor_command(*speeds))
		except Exception as error:
			if first_error is None:
				first_error = error
	if first_error is not None:
		raise RuntimeError("Could not update the mBot motor states.") from first_error


def _wait(duration, controller=None):
	if controller is None:
		time.sleep(duration)
		return

	end_time = time.monotonic() + duration
	while True:
		controller.update()
		remaining = end_time - time.monotonic()
		if remaining <= 0:
			break
		time.sleep(min(LOOP_PERIOD, remaining))


def run_game(handler, rounds, controller=None, controller_robot=None):
	active_robots = set(range(handler.mBots_nb))
	if controller_robot is not None:
		active_robots.discard(controller_robot)
	excluded_robots = (
		(controller_robot,) if controller_robot is not None else ()
	)
	for round_number in range(1, rounds + 1):
		if not active_robots:
			print("No mBots remain in the game.")
			break

		print(
			"Round %s/%s: green light - all active mBots drive for "
			"%.0f seconds (1, 2, 3, soleil)."
			% (round_number, rounds, GREEN_LIGHT_DURATION)
		)
		_send_mbot_states(
			handler,
			active_robots,
			MBOT_FORWARD_SPEED,
			MBOT_FORWARD_SPEED,
			excluded_robots,
		)
		_wait(GREEN_LIGHT_DURATION, controller)

		failing_count = int(len(active_robots) * FAILURE_RATE + 0.5)
		failing_robots = set(
			random.sample(sorted(active_robots), failing_count)
		)
		cheater = random.choice(sorted(failing_robots)) if failing_robots else None
		ordinary_failures = failing_robots.copy()
		if cheater is not None:
			ordinary_failures.remove(cheater)

		_send_mbot_states(
			handler,
			failing_robots,
			MBOT_FORWARD_SPEED,
			MBOT_FORWARD_SPEED,
			excluded_robots,
		)
		print("Red light.")
		if not failing_robots:
			print("No mBots failed this round.")
			continue

		print(
			"%s mBot(s) continue for %.1f seconds."
			% (len(failing_robots), CONTINUE_DURATION)
		)
		_wait(CONTINUE_DURATION, controller)

		if cheater is not None:
			print(
				"mBot#%s is the cheater; it stays in place and is eliminated."
				% (cheater + 1)
			)
			active_robots.remove(cheater)
		if ordinary_failures:
			print(
				"Returning non-cheating mBot(s): %s."
				% ", ".join(str(robot + 1) for robot in sorted(ordinary_failures))
			)
			_send_mbot_states(
				handler,
				ordinary_failures,
				-MBOT_FORWARD_SPEED,
				-MBOT_FORWARD_SPEED,
				excluded_robots,
			)
			print("Non-cheating mBots reverse for %.1f seconds." % RETURN_DURATION)
			_wait(RETURN_DURATION, controller)

		_send_mbot_states(handler, excluded_robots=excluded_robots)

	print("Game complete. Eliminated mBots will remain stopped.")


def main(argv=None):
	parser = argparse.ArgumentParser(
		description="Run a green-light/red-light game with connected mBots."
	)
	parser.add_argument(
		"--rounds",
		type=int,
		default=DEFAULT_ROUNDS,
		help="number of rounds to play (default: %(default)s)",
	)
	args = parser.parse_args(argv)
	if args.rounds < 1:
		parser.error("--rounds must be at least 1")

	handler = HIDCommunicationHandler()
	if handler.mBots_nb == 0:
		handler.closeHIDConnection()
		raise RuntimeError("No mBot dongles are connected.")

	controller = None
	controller_robot = random.randrange(handler.mBots_nb)
	try:
		_send_to_all(handler, 0, 0)
		print(
			"[INFO] Xbox controls mBot#%s (HID dongle index %s) for this game."
			% (controller_robot + 1, controller_robot)
		)
		controller = XboxRobotController(handler, controller_robot)
		while controller.joystick is None:
			controller.update()
			time.sleep(LOOP_PERIOD)
		print("[INFO] Xbox controller connected; starting the game.")
		run_game(handler, args.rounds, controller, controller_robot)
		return 0
	except KeyboardInterrupt:
		print("\nGame interrupted; stopping all mBots.")
		return 130
	finally:
		try:
			if controller is not None:
				controller.close()
		finally:
			try:
				_send_to_all(handler, 0, 0)
			finally:
				handler.closeHIDConnection()


if __name__ == "__main__":
	sys.exit(main())
