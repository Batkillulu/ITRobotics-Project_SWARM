"""Run a straight-line mBot stop-and-return phase followed by tank movement."""

import argparse
import json
import queue
import random
import shlex
import subprocess
import sys
import threading
import time

from HIDCommunicationHandler import HIDCommunicationHandler
from sendCommandTomBot import _motor_command


DEFAULT_HOST = "ubuntu@caterpillar.local"
EXPECTED_MBOT_COUNT = 3
STARTUP_TIMEOUT = 30
TANK_NODE_STARTUP_TIMEOUT = 30
MBOT_INITIAL_DRIVE_MIN_DURATION = 5.0
MBOT_INITIAL_DRIVE_MAX_DURATION = 10.0
MBOT_CONTINUE_MIN_DURATION = 5.0
MBOT_CONTINUE_MAX_DURATION = 10.0
MBOT_FORWARD_SPEED = 150
COMMAND_SETTLE_TIME = 0.5
TANK_MOVE_DURATION = 2.0
TANK_MOVE_LINEAR_X = 0.5
COMMAND_POLL_PERIOD = 0.05
PROTOCOL_PREFIX = "__MBOT_RELAY__"

MBOT_COUNT = -1


REMOTE_SEQUENCE = r"""
import json
import random
import rclpy
import time
from geometry_msgs.msg import Twist
from rclpy.node import Node


class CmdVelRelay(Node):
    def __init__(self):
        super().__init__('mbot_cmd_vel_relay')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.stage = 0
        self.stage_started_at = None
        self.initial_drive_duration = random.uniform(
            __MBOT_INITIAL_DRIVE_MIN_DURATION__,
            __MBOT_INITIAL_DRIVE_MAX_DURATION__,
        )
        self.continue_duration = random.uniform(
            __MBOT_CONTINUE_MIN_DURATION__, __MBOT_CONTINUE_MAX_DURATION__
        )

    def publish_command(self, linear_x):
        message = Twist()
        message.linear.x = linear_x
        self.publisher.publish(message)

    def advance_sequence(self):
        now = time.monotonic()
        if (
            self.stage == 0
            and now - self.stage_started_at >= self.initial_drive_duration
        ):
            print('__MBOT_RELAY__' + json.dumps({
                'stop_mbots': True,
                'initial_drive_duration': self.initial_drive_duration,
                'continue_duration': self.continue_duration,
            }), flush=True)
            self.publish_command(0.0)
            self.stage = 1
            self.stage_started_at = now
        elif self.stage == 1 and now - self.stage_started_at >= self.continue_duration:
            print('__MBOT_RELAY__' + json.dumps({
                'return_mbot': True,
                'continue_duration': self.continue_duration,
            }), flush=True)
            self.stage = 2
            self.stage_started_at = now
        elif self.stage == 2 and now - self.stage_started_at >= self.continue_duration:
            print('__MBOT_RELAY__' + json.dumps({'mbots_stopped': True}), flush=True)
            self.stage = 3
            self.stage_started_at = now
        elif self.stage == 3 and now - self.stage_started_at >= __COMMAND_SETTLE_TIME__:
            print('__MBOT_RELAY__' + json.dumps({'tank_moving': True}), flush=True)
            self.publish_command(__TANK_MOVE_LINEAR_X__)
            self.stage = 4
            self.stage_started_at = now
        elif self.stage == 4 and now - self.stage_started_at >= __TANK_MOVE_DURATION__:
            self.publish_command(0.0)
            self.stage = 5
            self.stage_started_at = now
        elif self.stage == 5 and now - self.stage_started_at >= __COMMAND_SETTLE_TIME__:
            print('__MBOT_RELAY__' + json.dumps({'done': True}), flush=True)
            self.timer.cancel()
            rclpy.shutdown()

    def start_sequence(self):
        self.stage_started_at = time.monotonic()
        self.timer = self.create_timer(0.05, self.advance_sequence)

rclpy.init()
node = CmdVelRelay()
for _ in range(__TANK_NODE_STARTUP_TIMEOUT__):
    subscriptions = node.get_subscriber_names_and_types_by_node(
        'tank_motor_controller', '/'
    )
    motor_ready = any(
        topic == '/cmd_vel' and 'geometry_msgs/msg/Twist' in types
        for topic, types in subscriptions
    )
    if motor_ready:
        break
    rclpy.spin_once(node, timeout_sec=1.0)
else:
    raise RuntimeError(
        'Robot bringup did not provide a /cmd_vel motor subscriber within '
        '__TANK_NODE_STARTUP_TIMEOUT__ seconds'
    )
node.publish_command(0.0)
time.sleep(__COMMAND_SETTLE_TIME__)
print('__MBOT_RELAY__' + json.dumps({
    'ready': True,
    'initial_drive_duration': node.initial_drive_duration,
    'continue_duration': node.continue_duration,
}), flush=True)
node.start_sequence()
try:
    rclpy.spin(node)
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
"""


def _tank_startup_script(after_ready=""):
	"""Launch the remote robot bringup, verify /cmd_vel, then run extra work."""
	script = r"""
set -Eeuo pipefail

workspace="$HOME/ITRobotics-Project_SWARM/tank_ws"
bringup_pid=""

cleanup() {
	status=$?	
	trap - EXIT INT TERM
	if [[ -n "$bringup_pid" ]]; then
		kill "$bringup_pid" 2>/dev/null || true
		wait "$bringup_pid" 2>/dev/null || true
	fi
	exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if [[ ! -f "$workspace/install/setup.bash" ]]; then
	printf 'ROS 2 workspace is not built: %s/install/setup.bash not found.\n' "$workspace" >&2
	exit 1
fi

set +u
source "$workspace/install/setup.bash"
set -u

cd "$workspace"
printf 'Starting robot bringup with: ros2 launch tankpkg robot_bringup.launch.py\n'
ros2 launch tankpkg robot_bringup.launch.py &
bringup_pid=$!

ready=false
for ((attempt = 0; attempt < __STARTUP_TIMEOUT__; attempt++)); do
	if ! kill -0 "$bringup_pid" 2>/dev/null; then
		printf 'Robot bringup exited before becoming ready.\n' >&2
		wait "$bringup_pid" || bringup_status=$?
		printf 'Robot bringup exit status: %s\n' "${bringup_status:-unknown}" >&2
		exit 1
	fi
	if ros2 node info /tank_motor_controller 2>/dev/null \
		| grep -F '/cmd_vel: geometry_msgs/msg/Twist' >/dev/null; then
		ready=true
		break
	fi
	sleep 1
done

if [[ "$ready" != true ]]; then
	printf 'Timed out after %s seconds waiting for /tank_motor_controller to subscribe to /cmd_vel.\n' \
		"__STARTUP_TIMEOUT__" >&2
	exit 1
fi

printf 'Tank robot bringup is listening on /cmd_vel.\n'
"""
	script = script.replace("__STARTUP_TIMEOUT__", str(STARTUP_TIMEOUT))
	if after_ready:
		script += "\n" + after_ready.rstrip() + "\n"
	else:
		script += '\nwait "$bringup_pid"\n'
	return script


def _ssh_command(host, remote_script):
	"""Build an OpenSSH command for the remote shell script."""
	return [
		"ssh",
		"-t",
		host,
		"bash -lc " + shlex.quote(remote_script),
	]


def _remote_command(host):
	"""Connect over SSH, start the tank node, and run the timed motion sequence."""
	remote_sequence = REMOTE_SEQUENCE
	for placeholder, value in (
		("__TANK_NODE_STARTUP_TIMEOUT__", TANK_NODE_STARTUP_TIMEOUT),
		("__MBOT_INITIAL_DRIVE_MIN_DURATION__", MBOT_INITIAL_DRIVE_MIN_DURATION),
		("__MBOT_INITIAL_DRIVE_MAX_DURATION__", MBOT_INITIAL_DRIVE_MAX_DURATION),
		("__MBOT_CONTINUE_MIN_DURATION__", MBOT_CONTINUE_MIN_DURATION),
		("__MBOT_CONTINUE_MAX_DURATION__", MBOT_CONTINUE_MAX_DURATION),
		("__COMMAND_SETTLE_TIME__", COMMAND_SETTLE_TIME),
		("__TANK_MOVE_DURATION__", TANK_MOVE_DURATION),
		("__TANK_MOVE_LINEAR_X__", TANK_MOVE_LINEAR_X),
	):
		remote_sequence = remote_sequence.replace(placeholder, str(value))
	subscriber = (
		"python3 -u -c " + shlex.quote(remote_sequence)
	)
	remote_script = _tank_startup_script(after_ready=subscriber)
	return _ssh_command(host, remote_script)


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


def _send_mbot_states(handler, moving_robot=None, left_speed=0, right_speed=0):
	"""Move one selected robot at the requested speed and stop all the others."""
	first_error = None
	for robot in range(handler.mBots_nb):
		speeds = (left_speed, right_speed) if robot == moving_robot else (0, 0)
		try:
			handler.sendData(robot, _motor_command(*speeds))
		except Exception as error:
			if first_error is None:
				first_error = error
	if first_error is not None:
		raise RuntimeError("Could not update the mBot motor states.") from first_error


def _read_remote_output(stream, output_queue):
	try:
		for line in stream:
			output_queue.put(line)
	finally:
		output_queue.put(None)


def main(argv=None):
	parser = argparse.ArgumentParser(
		description=(
			"Drive three mBots straight, have one randomly continue and return, "
			"then move and stop the tank."
		)
	)
	parser.add_argument(
		"host",
		nargs="?",
		default=DEFAULT_HOST,
		help="SSH host or user@host (default: %(default)s)",
	)
	args = parser.parse_args(argv)

	handler = HIDCommunicationHandler()
	if handler.mBots_nb != EXPECTED_MBOT_COUNT:
		count = handler.mBots_nb
		handler.closeHIDConnection()
		raise RuntimeError(
			"Expected exactly %s connected mBot dongles, found %s."
			% (EXPECTED_MBOT_COUNT, count)
		)

	process = None
	try:
		_send_to_all(handler, 0, 0)
		process = subprocess.Popen(
			_remote_command(args.host),
			stdin=None,
			stdout=subprocess.PIPE,
			stderr=subprocess.STDOUT,
			text=True,
			encoding="utf-8",
			bufsize=1,
		)
		output_queue = queue.Queue()
		reader = threading.Thread(
			target=_read_remote_output,
			args=(process.stdout, output_queue),
			name="tank-command-reader",
			daemon=True,
		)
		reader.start()
		print(
			"Connected to %s. All mBots drive straight for a random %.0f-%.0f "
			"seconds. One continues for %.0f-%.0f seconds, then reverses for "
			"the same duration. The tank then moves at %.0f%% for %.1f seconds."
			% (
				args.host,
				MBOT_INITIAL_DRIVE_MIN_DURATION,
				MBOT_INITIAL_DRIVE_MAX_DURATION,
				MBOT_CONTINUE_MIN_DURATION,
				MBOT_CONTINUE_MAX_DURATION,
				TANK_MOVE_LINEAR_X * 100,
				TANK_MOVE_DURATION,
			)
		)

		ready = False
		initial_drive_active = False
		tank_moved = False
		sequence_done = False
		initial_drive_duration = None
		continue_duration = None
		continuing_robot = None
		stream_closed = False
		while not stream_closed:
			try:
				line = output_queue.get(timeout=COMMAND_POLL_PERIOD)
			except queue.Empty:
				line = ""
			if line is None:
				stream_closed = True
			elif line:
				line = line.rstrip()
				if not line.startswith(PROTOCOL_PREFIX):
					print("[remote] %s" % line)
				else:
					try:
						message = json.loads(line[len(PROTOCOL_PREFIX):])
					except json.JSONDecodeError as error:
						raise RuntimeError(
							"Invalid command data from the remote ROS subscriber: %s"
							% line
						) from error

					if message.get("ready") is True:
						ready = True
						initial_drive_active = True
						initial_drive_duration = message.get("initial_drive_duration")
						continue_duration = message.get("continue_duration")
						if (
							not isinstance(initial_drive_duration, (int, float))
							or isinstance(initial_drive_duration, bool)
							or not MBOT_INITIAL_DRIVE_MIN_DURATION
							<= initial_drive_duration
							<= MBOT_INITIAL_DRIVE_MAX_DURATION
							or not isinstance(continue_duration, (int, float))
							or isinstance(continue_duration, bool)
							or not MBOT_CONTINUE_MIN_DURATION
							<= continue_duration
							<= MBOT_CONTINUE_MAX_DURATION
						):
							raise RuntimeError("Remote sequence reported invalid timing.")
						continuing_robot = random.randrange(handler.mBots_nb)
						_send_to_all(
							handler, MBOT_FORWARD_SPEED, MBOT_FORWARD_SPEED
						)
						print(
							"All mBots started driving straight; in %.1f seconds "
							"mBot#%s will be the only one moving."
							% (initial_drive_duration, continuing_robot + 1)
						)
					elif not ready:
						raise RuntimeError(
							"Remote sequence sent an event before its ready signal."
						)
					elif message.get("stop_mbots") is True:
						if initial_drive_active:
							initial_drive_active = False
							event_duration = message.get("initial_drive_duration")
							event_continue_duration = message.get("continue_duration")
							if (
								event_duration != initial_drive_duration
								or event_continue_duration != continue_duration
							):
								raise RuntimeError(
									"Remote stop event timing did not match startup."
								)
							_send_mbot_states(
								handler,
								continuing_robot,
								MBOT_FORWARD_SPEED,
								MBOT_FORWARD_SPEED,
							)
							print(
								"After %.1f seconds, mBot#%s continues straight "
								"for %.1f seconds; other mBots stopped."
								% (
									event_duration,
									continuing_robot + 1,
									event_continue_duration,
								)
							)
					elif message.get("return_mbot") is True:
						if continuing_robot is None:
							raise RuntimeError("No mBot was selected to return.")
						_send_mbot_states(
							handler,
							continuing_robot,
							-MBOT_FORWARD_SPEED, 
							-MBOT_FORWARD_SPEED,
						)
						print(
							"mBot#%s is reversing toward its starting point."
							% (continuing_robot + 1)
						)
					elif message.get("mbots_stopped") is True:
						_send_to_all(handler, 0, 0)
						print("All mBots stopped; tank movement will begin shortly.")
					elif message.get("tank_moving") is True:
						_send_to_all(handler, 0, 0)
						tank_moved = True
						print("mBots remain stopped while the tank moves.")
					elif message.get("done") is True:
						sequence_done = True
						print("Tank stop command sent; sequence complete.")
					else:
						raise RuntimeError(
							"Remote ROS sequence sent an unknown event: %s" % message
						)

		return_code = process.wait()
		if return_code != 0:
			raise RuntimeError(
				"Remote ROS subscriber exited with status %s%s."
				% (
					return_code,
					" before reporting ready" if not ready else "",
				)
			)
		if not ready:
			raise RuntimeError("Remote ROS subscriber exited before becoming ready.")
		if not sequence_done:
			raise RuntimeError("Remote ROS sequence exited before completion.")
		if not tank_moved:
			raise RuntimeError("Remote ROS sequence ended before the tank moved.")
		return 0
	except KeyboardInterrupt:
		print("\nStopping mBots and closing the SSH subscriber.")
		return 130
	finally:
		try:
			if process is not None and process.poll() is None:
				process.terminate()
				try:
					process.wait(timeout=5)
				except subprocess.TimeoutExpired:
					process.kill()
					process.wait()
		finally:
			try:
				_send_to_all(handler, 0, 0)
			finally:
				handler.closeHIDConnection()


if __name__ == "__main__":
	sys.exit(main())
