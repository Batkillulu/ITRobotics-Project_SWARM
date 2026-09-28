"""Run a synchronized tank and mBot forward test with low-latency HID writes."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import queue
import shlex
import subprocess
import sys
import threading

from HIDCommunicationHandler import HIDCommunicationHandler
from sendCommandTomBot import _motor_command


DEFAULT_HOST = "ubuntu@caterpillar.local"
EXPECTED_MBOT_COUNT = 3
MAX_MOTOR_SPEED = 250
STARTUP_TIMEOUT = 30
TANK_NODE_STARTUP_TIMEOUT = 30
FORWARD_LINEAR_X = 1.0
FORWARD_DURATION = 5.0
STOP_REPEAT_COUNT = 3
PUBLISH_PERIOD = 0.1
PROTOCOL_PREFIX = "__MBOT_RELAY__"
MBOT_COUNT = 3


REMOTE_SUBSCRIBER = r"""
import json
import rclpy
import time
from geometry_msgs.msg import Twist
from rclpy.node import Node

class CmdVelRelay(Node):
    def __init__(self):
        super().__init__('mbot_cmd_vel_relay')
        self.forwarding = False
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subscription = self.create_subscription(
            Twist, '/cmd_vel', self.on_cmd_vel, 10
        )
        self.started_at = None
        self.stop_messages_sent = 0

    def on_cmd_vel(self, message):
        if not self.forwarding:
            return
        print('__MBOT_RELAY__' + json.dumps({
            'linear_x': message.linear.x,
            'angular_z': message.angular.z,
        }), flush=True)

    def publish_forward_burst(self):
        message = Twist()
        if time.monotonic() - self.started_at < __FORWARD_DURATION__:
            message.linear.x = __FORWARD_LINEAR_X__
            self.publisher.publish(message)
            return

        self.publisher.publish(message)
        self.stop_messages_sent += 1
        if self.stop_messages_sent >= __STOP_REPEAT_COUNT__:
            self.burst_timer.cancel()
            print('__MBOT_RELAY__' + json.dumps({'done': True}), flush=True)
            rclpy.shutdown()

rclpy.init()
node = CmdVelRelay()
for _ in range(__TANK_NODE_STARTUP_TIMEOUT__):
    subscriptions = node.get_subscriber_names_and_types_by_node(
        'tank_motor_controller', '/'
    )
    if any(
        topic == '/cmd_vel' and 'geometry_msgs/msg/Twist' in types
        for topic, types in subscriptions
    ):
        break
    time.sleep(1)
else:
    raise RuntimeError(
        'tank_motor_controller did not subscribe to /cmd_vel within '
        '__TANK_NODE_STARTUP_TIMEOUT__ seconds'
    )
print('__MBOT_RELAY__' + json.dumps({'ready': True}), flush=True)
node.forwarding = True
node.started_at = time.monotonic()
node.burst_timer = node.create_timer(
    __PUBLISH_PERIOD__, node.publish_forward_burst
)
try:
    rclpy.spin(node)
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
"""


def _tank_startup_script(after_ready=""):
	"""Start the remote ROS motor node, verify /cmd_vel, then run extra work."""
	script = r"""
set -Eeuo pipefail

workspace="$HOME/ITRobotics-Project_SWARM/tank_ws"
node_pid=""

cleanup() {
	status=$?
	trap - EXIT INT TERM
	if [[ -n "$node_pid" ]]; then
		kill "$node_pid" 2>/dev/null || true
		wait "$node_pid" 2>/dev/null || true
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

if ! executables="$(ros2 pkg executables tankpkg)"; then
	printf 'Could not find the ROS 2 package tankpkg in the sourced workspace.\n' >&2
	exit 1
fi

if grep -Fxq 'tankpkg motor_pkg' <<< "$executables"; then
	printf 'Starting motor controller with: ros2 run tankpkg motor_pkg\n'
	ros2 run tankpkg motor_pkg &
else
	motor_script="$workspace/src/tankpkg/tankpkg/motor_sub.py"
	if [[ ! -f "$motor_script" ]]; then
		printf 'No installed motor_pkg executable and source script not found: %s\n' \
			"$motor_script" >&2
		printf 'Executables registered for tankpkg:\n%s\n' "$executables" >&2
		exit 1
	fi
	printf 'No motor_pkg executable is installed; running %s directly.\n' \
		"$motor_script"
	python3 "$motor_script" &
fi
node_pid=$!

ready=false
for ((attempt = 0; attempt < __STARTUP_TIMEOUT__; attempt++)); do
	if ! kill -0 "$node_pid" 2>/dev/null; then
		printf 'Motor controller exited before becoming ready.\n' >&2
		wait "$node_pid" || node_status=$?
		printf 'Motor controller exit status: %s\n' "${node_status:-unknown}" >&2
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

printf 'Tank motor controller is listening on /cmd_vel.\n'
"""
	script = script.replace("__STARTUP_TIMEOUT__", str(STARTUP_TIMEOUT))
	if after_ready:
		script += "\n" + after_ready.rstrip() + "\n"
	else:
		script += '\nwait "$node_pid"\n'
	return script


def _ssh_command(host, remote_script):
	"""Build an OpenSSH command for the remote shell script."""
	return [
		"ssh",
		"-t",
		host,
		"bash -lc " + shlex.quote(remote_script),
	]


def motor_speeds(linear_x, angular_z, max_speed=MAX_MOTOR_SPEED):
	"""Mirror the tank node's direction rules, capped to a safe motor speed."""
	if max_speed < 0:
		raise ValueError("max_speed cannot be negative")
	if not math.isfinite(linear_x) or not math.isfinite(angular_z):
		raise ValueError("cmd_vel values must be finite numbers")

	if linear_x == 0.0 and angular_z == 0.0:
		return 0, 0
	if linear_x > 0.0:
		speed = min(abs(0.5 + linear_x), 1.0)
		left, right = speed, speed
	elif linear_x < 0.0:
		speed = min(abs(0.5 + linear_x), 1.0)
		left, right = -speed, -speed
	elif angular_z > 0.0:
		speed = min(abs(0.5 + angular_z), 1.0)
		left, right = speed, -speed
	else:
		speed = min(abs(0.5 + angular_z), 1.0)
		left, right = -speed, speed

	return round(left * max_speed), round(right * max_speed)


def _remote_command(host):
	"""Connect over SSH, start the tank node, and stream /cmd_vel."""
	remote_subscriber = REMOTE_SUBSCRIBER
	for placeholder, value in (
		("__TANK_NODE_STARTUP_TIMEOUT__", TANK_NODE_STARTUP_TIMEOUT),
		("__FORWARD_LINEAR_X__", FORWARD_LINEAR_X),
		("__FORWARD_DURATION__", FORWARD_DURATION),
		("__STOP_REPEAT_COUNT__", STOP_REPEAT_COUNT),
		("__PUBLISH_PERIOD__", PUBLISH_PERIOD),
	):
		remote_subscriber = remote_subscriber.replace(placeholder, str(value))
	subscriber = (
		"python3 -u -c " + shlex.quote(remote_subscriber)
	)
	remote_script = _tank_startup_script(after_ready=subscriber)
	return _ssh_command(host, remote_script)


class LatestCommandSender:
	"""Send one latest-value motor command to all robots concurrently."""

	def __init__(self, handler):
		self.handler = handler
		self.commands = queue.Queue(maxsize=1)
		self.errors = []
		self.error_lock = threading.Lock()
		self.executor = ThreadPoolExecutor(max_workers=MBOT_COUNT)
		self.worker = threading.Thread(
			target=self._run,
			name="mbot-command-sender",
			daemon=True,
		)
		self.closed = False
		self.worker.start()

	def _raise_error(self):
		with self.error_lock:
			if self.errors:
				raise RuntimeError("Could not send motor command to all mBots.") \
					from self.errors[0]

	def _send_all(self, left_speed, right_speed):
		payload = _motor_command(left_speed, right_speed)
		futures = [
			self.executor.submit(self.handler.sendData, robot, payload)
			for robot in range(self.handler.mBots_nb)
		]
		first_error = None
		for future in futures:
			try:
				future.result()
			except Exception as error:
				if first_error is None:
					first_error = error
		if first_error is not None:
			raise first_error

	def _run(self):
		while True:
			command = self.commands.get()
			try:
				if command is None:
					return
				self._send_all(*command)
			except Exception as error:
				with self.error_lock:
					self.errors.append(error)
			finally:
				self.commands.task_done()

	def submit(self, left_speed, right_speed):
		if self.closed:
			raise RuntimeError("Motor command sender is already closed.")
		self._raise_error()
		command = (left_speed, right_speed)
		try:
			self.commands.put_nowait(command)
		except queue.Full:
			try:
				self.commands.get_nowait()
			except queue.Empty:
				pass
			else:
				self.commands.task_done()
			self.commands.put_nowait(command)

	def wait_until_idle(self):
		self.commands.join()
		self._raise_error()

	def close(self):
		if self.closed:
			self._raise_error()
			return

		self.closed = True
		try:
			while True:
				self.commands.get_nowait()
				self.commands.task_done()
		except queue.Empty:
			pass
		self.commands.put((0, 0))
		self.commands.put(None)
		self.worker.join()
		self.executor.shutdown(wait=True)
		self._raise_error()


def _stop_and_close(handler, sender):
	"""Stop all mBots through the sender and close every HID connection."""
	try:
		sender.close()
	finally:
		handler.closeHIDConnection()


def main(argv=None):
	parser = argparse.ArgumentParser(
		description=(
			"Run the tank's forward test and relay its /cmd_vel to three mBots."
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

	sender = LatestCommandSender(handler)
	process = None
	try:
		sender.submit(0, 0)
		sender.wait_until_idle()
		process = subprocess.Popen(
			_remote_command(args.host),
			stdin=None,
			stdout=subprocess.PIPE,
			stderr=subprocess.STDOUT,
			text=True,
			encoding="utf-8",
			bufsize=1,
		)
		print(
			"Connected to %s. Waiting for tank /cmd_vel commands; "
			"press Ctrl+C to stop." % args.host
		)

		ready = False
		for line in process.stdout:
			line = line.rstrip()
			if not line.startswith(PROTOCOL_PREFIX):
				print("[remote] %s" % line)
				continue
			try:
				message = json.loads(line[len(PROTOCOL_PREFIX):])
			except json.JSONDecodeError as error:
				raise RuntimeError(
					"Invalid command data from the remote ROS subscriber: %s"
					% line
				) from error

			if message.get("ready") is True:
				ready = True
				print("Remote /cmd_vel subscriber is ready.")
				continue
			if message.get("done") is True:
				print("Forward burst complete; stop commands sent.")
				break
			if not ready:
				raise RuntimeError(
					"Remote ROS subscriber sent a command before its ready signal."
				)

			left, right = motor_speeds(
				float(message["linear_x"]),
				float(message["angular_z"]),
			)
			sender.submit(left, right)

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
			_stop_and_close(handler, sender)


if __name__ == "__main__":
	sys.exit(main())
