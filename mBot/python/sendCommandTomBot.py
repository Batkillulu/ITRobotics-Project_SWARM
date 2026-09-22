import sys, getopt
import time
from concurrent.futures import ThreadPoolExecutor
from hid_loader import hid
from HIDCommunicationHandler import HIDCommunicationHandler

ALL_ROBOTS = "all"


def _target_indexes(handler, target):
	"""Convert a 1-based robot target or "all" into HID indexes."""
	if target == ALL_ROBOTS:
		return range(handler.mBots_nb)
	if isinstance(target, bool) or not isinstance(target, int):
		raise ValueError(
			"target must be a robot number from 1 to %s or %r"
			% (handler.mBots_nb, ALL_ROBOTS)
		)
	if not 1 <= target <= handler.mBots_nb:
		raise ValueError(
			"robot number must be between 1 and %s" % handler.mBots_nb
		)
	return (target - 1,)


def _motor_command(left_speed, right_speed):
	"""Build the Makeblock motor payload from signed wheel speeds."""
	for speed in (left_speed, right_speed):
		if not isinstance(speed, int) or isinstance(speed, bool):
			raise ValueError("motor speeds must be integers")
		if not -255 <= speed <= 255:
			raise ValueError("motor speeds must be between -255 and 255")

	return [
		0x05,
		0x02,
		1 if left_speed < 0 else 0,
		abs(left_speed),
		1 if right_speed < 0 else 0,
		abs(right_speed),
	]


def move(handler, target, left_speed, right_speed):
	"""Move one mBot or all mBots with independent signed wheel speeds.

	`target` is a 1-based robot number, or "all" for every connected mBot.
	"""
	command = _motor_command(left_speed, right_speed)
	for mBotIndex in _target_indexes(handler, target):
		handler.sendData(mBotIndex, command)


def forward(handler, target=ALL_ROBOTS, speed=200):
	"""Drive the selected mBots forward at the requested speed."""
	move(handler, target, speed, speed)


def backward(handler, target=ALL_ROBOTS, speed=200):
	"""Drive the selected mBots backward at the requested speed."""
	move(handler, target, -speed, -speed)


def turn_left(handler, target=ALL_ROBOTS, speed=150):
	"""Turn the selected mBots left by reversing the left wheel."""
	move(handler, target, -speed, speed)


def turn_right(handler, target=ALL_ROBOTS, speed=150):
	"""Turn the selected mBots right by reversing the right wheel."""
	move(handler, target, speed, -speed)


def stop(handler, target=ALL_ROBOTS):
	"""Stop one selected mBot or all connected mBots."""
	move(handler, target, 0, 0)


def _dance_robot(handler, robot, first_move, second_move, duration, pause, speed):
	"""Run one robot's two movements in order, with stops between them."""
	first_move(handler, robot, speed)
	time.sleep(duration)
	stop(handler, robot)
	time.sleep(pause)
	second_move(handler, robot, speed)
	time.sleep(duration)
	stop(handler, robot)


def symmetric_dance(handler, duration=1.0, pause=0.2, speed=150):
	"""Run the three robot sequences concurrently.

	Robot 1 turns left then right, robot 2 moves forward then backward,
	and robot 3 turns right then left.
	"""
	if duration <= 0:
		raise ValueError("duration must be greater than zero")
	if pause < 0:
		raise ValueError("pause cannot be negative")

	sequence = (
		(1, turn_left, turn_right),
		(2, forward, backward),
		(3, turn_right, turn_left),
	)
	with ThreadPoolExecutor(max_workers=len(sequence)) as executor:
		# Each worker owns one robot sequence; commands remain ordered per robot.
		futures = [
			executor.submit(
				_dance_robot,
				handler,
				robot,
				first_move,
				second_move,
				duration,
				pause,
				speed,
			)
			for robot, first_move, second_move in sequence
		]
		for future in futures:
			future.result()

# 1 = first detected HID dongle
# 2 = second detected HID dongle
# 3 = third detected HID dongle
# "all" = all detected dongles


def main(argv):
	# Connect with both USB HID dongles.
	handler = HIDCommunicationHandler()
	if handler.mBots_nb < 3:
		handler.closeHIDConnection()
		raise RuntimeError(
			"This dance requires three connected mBots; found %s."
			% handler.mBots_nb
		)

	# These are dongle indexes, not guaranteed physical robot numbers.
	dongles = range(handler.mBots_nb)

	try:
		print("\nRunning the symmetric mBot dance.")
		symmetric_dance(handler)
	finally:
		for dongle in dongles:
			try:
				stop(handler, dongle + 1)
			except (hid.HIDException, OSError) as error:
				print("Could not stop dongle %s: %s" % (dongle, error))
		handler.closeHIDConnection()


if __name__ == "__main__":
	main(sys.argv[1:])