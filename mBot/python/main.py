"""Run a multi-round mBot green-light/red-light game."""

import argparse
import math
import random
import sys
import time

from HIDCommunicationHandler import HIDCommunicationHandler
from sendCommandTomBot import _motor_command
from tank_behavior import SAFE_STANDOFF_DISTANCE, approach_and_return
from aruco_bridge import DEFAULT_HOST


<<<<<<< Updated upstream
DEFAULT_ROUNDS = 2
DEFAULT_RETURN_MOTION_THRESHOLD_CM = 5.0
GREEN_LIGHT_DURATION = 2.5
FAILURE_RATE = 0.40
CONTINUE_DURATION = 1.0
RETURN_DURATION = 1.0
=======
DEFAULT_HOST = "ubuntu@caterpillar.local"
EXPECTED_MBOT_COUNT = 4
STARTUP_TIMEOUT = 30
TANK_NODE_STARTUP_TIMEOUT = 30
MBOT_INITIAL_DRIVE_MIN_DURATION = 5.0
MBOT_INITIAL_DRIVE_MAX_DURATION = 10.0
MBOT_CONTINUE_MIN_DURATION = 1
MBOT_CONTINUE_MAX_DURATION = 1.5
>>>>>>> Stashed changes
MBOT_FORWARD_SPEED = 150
CHEAT_CHANCE_AFTER_ONE_LOSS = 0.20
CHEAT_CHANCE_AFTER_TWO_LOSSES = 0.60


def _cheat_chance(non_cheating_losses):
	if non_cheating_losses == 1:
		return CHEAT_CHANCE_AFTER_ONE_LOSS
	if non_cheating_losses >= 2:
		return CHEAT_CHANCE_AFTER_TWO_LOSSES
	return 0.0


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
	handler, moving_robots=(), left_speed=0, right_speed=0
):
	"""Move selected robots at the requested speed and stop the others."""
	moving_robots = set(moving_robots)
	first_error = None
	for robot in range(handler.mBots_nb):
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


def _wait(duration, stop_event=None):
	if stop_event is None:
		time.sleep(duration)
		return True
	return not stop_event.wait(duration)


def _publish_state(callback, **state):
	if callback is not None:
		callback(state)


def _loss_history_snapshot(non_cheating_losses):
	return tuple(
		(robot, losses, _cheat_chance(losses))
		for robot, losses in sorted(non_cheating_losses.items())
	)


def _position_change(start, end):
	return (
		(start["x"] - end["x"]) ** 2
		+ (start["z"] - end["z"]) ** 2
	) ** 0.5


def run_game(
	handler, rounds, on_update=None, stop_event=None,
	marker_bridge=None, robot_marker_ids=None,
	return_motion_threshold=DEFAULT_RETURN_MOTION_THRESHOLD_CM / 100.0,
):
	if isinstance(rounds, bool) or not isinstance(rounds, int) or rounds < 1:
		raise ValueError("The number of rounds must be a positive integer.")
	if (
		isinstance(return_motion_threshold, bool)
		or not isinstance(return_motion_threshold, (int, float))
		or not math.isfinite(return_motion_threshold)
		or return_motion_threshold <= 0
	):
		raise ValueError("The return-motion threshold must be a positive distance.")

	active_robots = set(range(handler.mBots_nb))
	if marker_bridge is not None:
		if robot_marker_ids is None:
			raise ValueError("A marker ID mapping is required when using camera tracking.")
		if set(robot_marker_ids) != active_robots:
			raise ValueError("A marker ID must be assigned to every connected mBot.")
		if len(set(robot_marker_ids.values())) != handler.mBots_nb:
			raise ValueError("Each connected mBot must have a unique marker ID.")
	non_cheating_losses = {robot: 0 for robot in active_robots}
	cheaters = []
	for round_number in range(1, rounds + 1):
		if stop_event is not None and stop_event.is_set():
			break
		if not active_robots:
			print("No mBots remain in the game.")
			break

		_publish_state(
			on_update,
			phase="green",
			round_number=round_number,
			total_rounds=rounds,
			cheater=None,
			cheaters=tuple(cheaters),
			loss_history=_loss_history_snapshot(non_cheating_losses),
			active_robots=tuple(sorted(active_robots)),
			message="Green light - active mBots are moving.",
		)
		print(
			"Round %s/%s: green light - all active mBots drive for "
			"%.1f seconds (1, 2, 3, soleil)."
			% (round_number, rounds, GREEN_LIGHT_DURATION)
		)
		_send_mbot_states(
			handler,
			active_robots,
			MBOT_FORWARD_SPEED,
			MBOT_FORWARD_SPEED,
		)
		if not _wait(GREEN_LIGHT_DURATION, stop_event):
			break

		failing_count = int(len(active_robots) * FAILURE_RATE + 0.5)
		failing_robots = set(
			random.sample(sorted(active_robots), failing_count)
		)
		expected_cheaters = set()
		if failing_robots:
			expected_cheaters.add(random.choice(sorted(failing_robots)))
		for robot in sorted(failing_robots - expected_cheaters):
			chance = _cheat_chance(non_cheating_losses[robot])
			if chance and random.random() < chance:
				expected_cheaters.add(robot)

		_publish_state(
			on_update,
			phase="red",
			round_number=round_number,
			total_rounds=rounds,
			cheater=None,
			cheaters=tuple(cheaters),
			loss_history=_loss_history_snapshot(non_cheating_losses),
			cheater_pending=True,
			active_robots=tuple(sorted(active_robots)),
			message="Red light - checking for mBots that kept moving.",
		)
		_send_mbot_states(
			handler,
			failing_robots,
			MBOT_FORWARD_SPEED,
			MBOT_FORWARD_SPEED,
		)
		print("Red light.")
		if not failing_robots:
			print("No mBots failed this round.")
			_publish_state(
				on_update,
				phase="red",
				round_number=round_number,
				total_rounds=rounds,
				cheater=None,
				cheaters=tuple(cheaters),
				loss_history=_loss_history_snapshot(non_cheating_losses),
				cheater_pending=False,
				active_robots=tuple(sorted(active_robots)),
				message="Red light - no mBots failed this round.",
			)
			if not _wait(CONTINUE_DURATION, stop_event):
				break
			continue

		print(
			"%s mBot(s) continue for %.1f seconds."
			% (len(failing_robots), CONTINUE_DURATION)
		)
		if not _wait(CONTINUE_DURATION, stop_event):
			break

		if marker_bridge is None:
			round_cheaters = expected_cheaters
			ordinary_failures = failing_robots - round_cheaters
			for robot in ordinary_failures:
				non_cheating_losses[robot] += 1
		else:
			failing_marker_ids = {
				robot_marker_ids[robot] for robot in failing_robots
			}
			planned_returners = failing_robots - expected_cheaters
			round_cheaters = set(expected_cheaters)
			ordinary_failures = failing_robots - round_cheaters
			if planned_returners:
				print(
					"Returning mBot(s): %s."
					% ", ".join(
						str(robot + 1) for robot in sorted(planned_returners)
					)
				)
				_send_mbot_states(
					handler,
					planned_returners,
					-MBOT_FORWARD_SPEED,
					-MBOT_FORWARD_SPEED,
				)
			else:
				_send_mbot_states(handler)

			return_baseline_sequence = marker_bridge.latest_sequence
			return_start = marker_bridge.wait_for_markers(
				failing_marker_ids,
				after_sequence=return_baseline_sequence,
			)
			print(
				"Checking mBot return movement for %.1f seconds."
				% RETURN_DURATION
			)
			if not _wait(RETURN_DURATION, stop_event):
				break
			return_end = marker_bridge.wait_for_markers(
				failing_marker_ids,
				timeout=RETURN_DURATION,
				after_sequence=return_start["sequence"],
			)
			for robot in failing_robots:
				marker_id = robot_marker_ids[robot]
				displacement = _position_change(
					return_start["markers"][marker_id],
					return_end["markers"][marker_id],
				)
				if robot in round_cheaters:
					print(
						"mBot#%s is the selected cheater (camera movement: "
						"%.1f cm)."
						% (robot + 1, displacement * 100)
					)
				elif displacement < return_motion_threshold:
					non_cheating_losses[robot] += 1
					print(
						"mBot#%s moved only %.1f cm while returning; it remains "
						"in the game. Loss history is now %s."
						% (
							robot + 1,
							displacement * 100,
							non_cheating_losses[robot],
						)
					)
				else:
					non_cheating_losses[robot] += 1
					print(
						"mBot#%s returned %.1f cm; loss history is now %s."
						% (
							robot + 1,
							displacement * 100,
							non_cheating_losses[robot],
						)
					)

		if marker_bridge is None and ordinary_failures:
			_send_mbot_states(
				handler,
				ordinary_failures,
				-MBOT_FORWARD_SPEED,
				-MBOT_FORWARD_SPEED,
			)
			if not _wait(RETURN_DURATION, stop_event):
				break

		if round_cheaters:
			for robot in sorted(round_cheaters):
				active_robots.remove(robot)
				cheaters.append(robot)
		_send_mbot_states(handler)

		_publish_state(
			on_update,
			phase="red",
			round_number=round_number,
			total_rounds=rounds,
			cheaters=tuple(cheaters),
			loss_history=_loss_history_snapshot(non_cheating_losses),
			round_cheaters=tuple(sorted(round_cheaters)),
			cheater_pending=False,
			active_robots=tuple(sorted(active_robots)),
			message=(
				"Red light - mBot(s) %s detected cheating."
				% ", #".join(str(robot + 1) for robot in sorted(round_cheaters))
				if round_cheaters
				else "Red light - no cheaters this round."
			),
		)
		for robot in sorted(round_cheaters):
			marker_id = robot_marker_ids[robot] if robot_marker_ids else None
			if marker_bridge is not None:
				_publish_state(
					on_update,
					phase="red",
					round_number=round_number,
					total_rounds=rounds,
					cheaters=tuple(cheaters),
					loss_history=_loss_history_snapshot(non_cheating_losses),
					round_cheaters=tuple(sorted(round_cheaters)),
					active_robots=tuple(sorted(active_robots)),
					message=(
						"Tank approaching mBot#%s; stopping before contact "
						"(%.2f m safety gap)."
						% (robot + 1, SAFE_STANDOFF_DISTANCE)
					),
				)
				approach_and_return(
					marker_bridge,
					marker_id,
					robot + 1,
					on_update,
					stop_event,
				)

	if stop_event is not None and stop_event.is_set():
		print("Game stopped. Eliminated mBots will remain stopped.")
		_publish_state(
			on_update,
			phase="stopped",
			round_number=round_number,
			total_rounds=rounds,
			cheaters=tuple(cheaters),
			loss_history=_loss_history_snapshot(non_cheating_losses),
			active_robots=tuple(sorted(active_robots)),
			message="Game stopped.",
		)
	else:
		winner = None
		final_distances = ()
		message = "Game complete. Final camera distances are unavailable."
		if marker_bridge is not None:
			_publish_state(
				on_update,
				phase="scoring",
				round_number=round_number,
				total_rounds=rounds,
				cheaters=tuple(cheaters),
				loss_history=_loss_history_snapshot(non_cheating_losses),
				active_robots=tuple(sorted(active_robots)),
				message="Tank returned; measuring final camera distances.",
			)
			try:
				final_snapshot = marker_bridge.wait_for_markers(
					set(robot_marker_ids.values()),
					after_sequence=marker_bridge.latest_sequence,
				)
			except TimeoutError as error:
				message = "Game complete; no winner: %s" % error
			else:
				final_distances = tuple(
					(
						robot,
						final_snapshot["markers"][marker_id]["distance"],
					)
					for robot, marker_id in sorted(robot_marker_ids.items())
				)
				winner, winner_distance = min(
					final_distances, key=lambda score: score[1]
				)
				message = (
					"Winner: mBot#%s (%.2f m from the camera)."
					% (winner + 1, winner_distance)
				)
		print(message)
		_publish_state(
			on_update,
			phase="finished",
			round_number=round_number,
			total_rounds=rounds,
			cheaters=tuple(cheaters),
			loss_history=_loss_history_snapshot(non_cheating_losses),
			active_robots=tuple(sorted(active_robots)),
			winner=winner,
			final_distances=final_distances,
			message=message,
		)


def main(argv=None):
	parser = argparse.ArgumentParser(
		description="Open the green-light/red-light game dashboard."
	)
	parser.add_argument(
		"--rounds",
		type=int,
		default=DEFAULT_ROUNDS,
		help="number of rounds to play (default: %(default)s)",
	)
	parser.add_argument(
		"--host",
		default=DEFAULT_HOST,
		help="SSH host for the Raspberry Pi (default: %(default)s)",
	)
	parser.add_argument(
		"--return-motion-threshold-cm",
		type=float,
		default=DEFAULT_RETURN_MOTION_THRESHOLD_CM,
		help="movement below this distance counts as not returning (default: %(default)s cm)",
	)
	args = parser.parse_args(argv)
	if args.rounds < 1:
		parser.error("--rounds must be at least 1")
	if (
		not math.isfinite(args.return_motion_threshold_cm)
		or args.return_motion_threshold_cm <= 0
	):
		parser.error("--return-motion-threshold-cm must be greater than zero")

	from game_dashboard import launch_dashboard

	return launch_dashboard(
		args.rounds,
		_send_to_all,
		run_game,
		args.host,
		args.return_motion_threshold_cm,
	)


if __name__ == "__main__":
	sys.exit(main())
