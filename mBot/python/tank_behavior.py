"""Safe, camera-guided tank approach with a timed reverse replay."""

import math
import time


SAFE_STANDOFF_DISTANCE = 0.1
MAX_APPROACH_DURATION = 15.0
MAX_LINEAR_SPEED = 0.4
MAX_ANGULAR_SPEED = 0.30
CONTROL_PERIOD = 0.10
BRIDGE_WATCHDOG = 0.35


def _record_command(path, command, started_at, now):
	if command != (0.0, 0.0):
		duration = min(now - started_at, BRIDGE_WATCHDOG)
		if duration > 0:
			path.append((command[0], command[1], duration))


def _return_along_path(bridge, path, stop_event=None):
	try:
		for linear_x, angular_z, duration in reversed(path):
			deadline = time.monotonic() + duration
			while True:
				if stop_event is not None and stop_event.is_set():
					return
				remaining = deadline - time.monotonic()
				if remaining <= 0:
					break
				bridge.send_velocity(-linear_x, -angular_z)
				time.sleep(min(CONTROL_PERIOD, remaining))
	finally:
		bridge.stop()


def approach_and_return(
	bridge, marker_id, robot_number, on_update=None, stop_event=None
):
	path = []
	sequence = bridge.latest_sequence
	command = (0.0, 0.0)
	command_started_at = time.monotonic()
	deadline = command_started_at + MAX_APPROACH_DURATION
	reason = "Approach time limit reached; returning along the timed path."

	try:
		while (
			time.monotonic() < deadline
			and (stop_event is None or not stop_event.is_set())
		):
			snapshot = bridge.wait_for_markers(
				{marker_id}, timeout=2.0, after_sequence=sequence
			)
			now = time.monotonic()
			_record_command(path, command, command_started_at, now)
			sequence = snapshot["sequence"]
			marker = snapshot["markers"][marker_id]
			distance = marker["distance"]
			if distance <= SAFE_STANDOFF_DISTANCE:
				reason = "Stopped %.2f m from mBot#%s (no contact)."
				reason %= (distance, robot_number)
				break

			x = marker["x"]
			z = marker["z"]
			heading_error = math.atan2(x, max(z, 0.01))
			angular_z = max(
				-MAX_ANGULAR_SPEED,
				min(MAX_ANGULAR_SPEED, -0.6 * heading_error),
			)
			linear_x = (
				min(0.4, 0.39)
				if z > 0 else 0.0
			)
			command = (linear_x, angular_z)
			bridge.send_velocity(*command)
			command_started_at = now
		else:
			reason = "Approach time limit reached; returning along the timed path."
	except TimeoutError:
		reason = "Marker lost; tank stopped and is returning along its timed path."
	finally:
		_record_command(path, command, command_started_at, time.monotonic())
		bridge.stop()

	if on_update is not None:
		on_update(
			{
				"phase": "red",
				"message": "Tank: %s" % reason,
			}
		)
	_return_along_path(bridge, path, stop_event)
	return reason
