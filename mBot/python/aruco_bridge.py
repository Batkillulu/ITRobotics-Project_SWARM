"""SSH bridge to the Raspberry Pi's ArUco topic and tank velocity controller."""

import json
import math
import queue
import shlex
import subprocess
import threading
import time


DEFAULT_HOST = "ubuntu@caterpillar.local"
PROTOCOL_PREFIX = "__ARUCO_BRIDGE__"
STARTUP_TIMEOUT = 60.0
REMOTE_GRAPH_TIMEOUT = 45.0
MARKER_TIMEOUT = 5.0
INITIAL_MARKER_TIMEOUT = 20.0


REMOTE_NODE = r"""
import json
import queue
import sys
import threading
import time

import rclpy
from aruco_interfaces.msg import ArucoMarkerArray
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

PREFIX = '__ARUCO_BRIDGE__'
ENABLE_TANK_CONTROL = __ENABLE_TANK_CONTROL__
commands = queue.Queue()


class ArucoRelay(Node):
    def __init__(self):
        super().__init__('mbot_game_aruco_bridge')
        self.publisher = (
            self.create_publisher(Twist, '/cmd_vel', 10)
            if ENABLE_TANK_CONTROL else None
        )
        self.subscription = self.create_subscription(
            ArucoMarkerArray,
            '/aruco/markers',
            self.on_markers,
            qos_profile_sensor_data,
        )
        self.velocity = (0.0, 0.0)
        self.last_command_at = time.monotonic()
        if ENABLE_TANK_CONTROL:
            self.timer = self.create_timer(0.05, self.publish_velocity)

    def on_markers(self, message):
        print(PREFIX + json.dumps({
            'event': 'markers',
            'frame_id': message.header.frame_id,
            'stamp_sec': message.header.stamp.sec,
            'stamp_nanosec': message.header.stamp.nanosec,
            'markers': [{
                'id': marker.id,
                'pixel_x': marker.pixel_x,
                'pixel_y': marker.pixel_y,
                'x': marker.pose.position.x,
                'y': marker.pose.position.y,
                'z': marker.pose.position.z,
                'distance': marker.distance,
            } for marker in message.markers],
        }), flush=True)

    def publish_velocity(self):
        while True:
            try:
                self.velocity = commands.get_nowait()
                self.last_command_at = time.monotonic()
            except queue.Empty:
                break
        if time.monotonic() - self.last_command_at > 0.4:
            self.velocity = (0.0, 0.0)
        message = Twist()
        message.linear.x = self.velocity[0]
        message.angular.z = self.velocity[1]
        self.publisher.publish(message)

    def set_velocity(self, linear_x, angular_z):
        self.velocity = (linear_x, angular_z)
        self.last_command_at = time.monotonic()


def read_commands():
    for line in sys.stdin:
        try:
            command = json.loads(line)
            if command.get('event') == 'velocity':
                linear_x = float(command['linear_x'])
                angular_z = float(command['angular_z'])
                if not all(map(lambda value: abs(value) < 10, (linear_x, angular_z))):
                    raise ValueError('velocity command is out of range')
                commands.put((linear_x, angular_z))
        except (ValueError, KeyError, TypeError) as error:
            print(PREFIX + json.dumps({
                'event': 'error',
                'message': 'Invalid velocity command: ' + str(error),
            }), flush=True)


rclpy.init()
node = ArucoRelay()
deadline = time.monotonic() + __REMOTE_GRAPH_TIMEOUT__
while (
    rclpy.ok()
    and time.monotonic() < deadline
    and (
        node.count_publishers('/aruco/markers') == 0
        or (
            ENABLE_TANK_CONTROL
            and node.count_subscribers('/cmd_vel') == 0
        )
    )
):
    rclpy.spin_once(node, timeout_sec=0.1)
missing_endpoints = []
if node.count_publishers('/aruco/markers') == 0:
    missing_endpoints.append('/aruco/markers publisher')
if ENABLE_TANK_CONTROL and node.count_subscribers('/cmd_vel') == 0:
    missing_endpoints.append('/cmd_vel tank subscriber')
if missing_endpoints:
    print(PREFIX + json.dumps({
        'event': 'error',
        'message': 'Required ROS endpoint(s) not found: ' + ', '.join(
            missing_endpoints
        ),
    }), flush=True)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(1)
command_thread = threading.Thread(target=read_commands, daemon=True)
command_thread.start()
print(PREFIX + json.dumps({'event': 'ready'}), flush=True)
try:
    while rclpy.ok() and command_thread.is_alive():
        rclpy.spin_once(node, timeout_sec=0.1)
finally:
    if ENABLE_TANK_CONTROL:
        node.set_velocity(0.0, 0.0)
        node.publish_velocity()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
"""


def _remote_script(control_tank=True):
	script = r"""
set -Eeuo pipefail
tank_workspace="$HOME/ITRobotics-Project_SWARM/tank_ws"
aruco_workspace="$HOME/ITRobotics-Project_SWARM/arucows"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-11}"
if [[ ! -f "$tank_workspace/install/local_setup.bash" ]]; then
	printf 'Tank ROS 2 workspace setup not found: %s/install/local_setup.bash\n' "$tank_workspace" >&2
	exit 1
fi
if [[ ! -f "$aruco_workspace/install/local_setup.bash" ]]; then
	printf 'ArUco ROS 2 workspace setup not found: %s/install/local_setup.bash\n' "$aruco_workspace" >&2
	exit 1
fi
cd "$tank_workspace"
set +u
if ! command -v ros2 >/dev/null 2>&1; then
	if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
		source "/opt/ros/$ROS_DISTRO/setup.bash"
	else
		shopt -s nullglob
		ros_setups=(/opt/ros/*/setup.bash)
		shopt -u nullglob
		if (( ${#ros_setups[@]} != 1 )); then
			printf 'Could not identify one ROS 2 underlay under /opt/ros.\n' >&2
			exit 1
		fi
		source "${ros_setups[0]}"
	fi
fi
source "$tank_workspace/install/local_setup.bash"
source "$aruco_workspace/install/local_setup.bash"
set -u
if ! command -v ros2 >/dev/null 2>&1; then
	printf 'ROS 2 setup completed, but ros2 is still not on PATH.\n' >&2
	exit 1
fi
cd "$tank_workspace"
exec python3 -u -c __REMOTE_NODE__
"""
	remote_node = REMOTE_NODE.replace(
		"__REMOTE_GRAPH_TIMEOUT__", str(int(REMOTE_GRAPH_TIMEOUT))
	).replace(
		"__ENABLE_TANK_CONTROL__", "True" if control_tank else "False"
	)
	return script.replace("__REMOTE_NODE__", shlex.quote(remote_node))


class ArucoBridge:
	def __init__(self, host=DEFAULT_HOST, control_tank=True):
		self.control_tank = control_tank
		self.process = subprocess.Popen(
			[
				"ssh",
				"-T",
				host,
				"bash -lc " + shlex.quote(_remote_script(control_tank)),
			],
			stdin=subprocess.PIPE,
			stdout=subprocess.PIPE,
			stderr=subprocess.STDOUT,
			text=True,
			encoding="utf-8",
			bufsize=1,
		)
		self.condition = threading.Condition()
		self.reader = threading.Thread(
			target=self._read_output,
			name="aruco-bridge-reader",
			daemon=True,
		)
		self.ready = False
		self.error = None
		self.latest = None
		self.sequence = 0
		self.output_lines = []
		self.reader_finished = False
		self.reader.start()
		try:
			self._wait_until_ready()
		except (RuntimeError, TimeoutError):
			self.close()
			raise

	@property
	def latest_sequence(self):
		with self.condition:
			return self.sequence

	@property
	def latest_snapshot(self):
		with self.condition:
			return self.latest

	def _read_output(self):
		try:
			for line in self.process.stdout:
				line = line.rstrip()
				if not line.startswith(PROTOCOL_PREFIX):
					with self.condition:
						self.output_lines.append(line)
						del self.output_lines[:-10]
						self.condition.notify_all()
					print("[tank] %s" % line)
					continue
				try:
					message = json.loads(line[len(PROTOCOL_PREFIX):])
				except json.JSONDecodeError as error:
					with self.condition:
						self.error = RuntimeError(
							"Invalid data from the Pi's ArUco bridge."
						)
						self.condition.notify_all()
					continue
				if not isinstance(message, dict):
					with self.condition:
						self.error = RuntimeError(
							"Invalid data from the Pi's ArUco bridge."
						)
						self.condition.notify_all()
					continue

				with self.condition:
					if message.get("event") == "ready":
						self.ready = True
					elif message.get("event") == "error":
						self.error = RuntimeError(
							message.get("message", "The ArUco bridge reported an error.")
						)
					elif message.get("event") == "markers":
						markers = {}
						try:
							for marker in message.get("markers", []):
								marker_id = int(marker["id"])
								values = {
									key: float(marker[key])
									for key in (
										"pixel_x",
										"pixel_y",
										"x",
										"y",
										"z",
										"distance",
									)
								}
								if not all(math.isfinite(value) for value in values.values()):
									raise ValueError("marker contains a non-finite value")
								if marker_id in markers:
									raise ValueError("frame contains a duplicate marker ID")
								markers[marker_id] = dict(id=marker_id, **values)
						except (KeyError, TypeError, ValueError) as error:
							self.error = RuntimeError(
								"Camera sent invalid ArUco marker data: %s." % error
							)
							self.condition.notify_all()
							continue
						self.sequence += 1
						self.latest = {
							"sequence": self.sequence,
							"received_at": time.monotonic(),
							"frame_id": message.get("frame_id", ""),
							"markers": markers,
						}
					self.condition.notify_all()
		finally:
			with self.condition:
				self.reader_finished = True
				self.condition.notify_all()

	def _wait_until_ready(self):
		deadline = time.monotonic() + STARTUP_TIMEOUT
		with self.condition:
			while not self.ready:
				if self.error is not None:
					raise self.error
				if self.process.poll() is not None:
					if not self.reader_finished:
						self.condition.wait(0.2)
					details = "\n".join(self.output_lines)
					message = "The SSH ArUco bridge exited before becoming ready."
					if details:
						message += "\nPi startup output:\n" + details
					raise RuntimeError(
						message
					)
				remaining = deadline - time.monotonic()
				if remaining <= 0:
					raise TimeoutError(
						"Timed out waiting for the Pi's ArUco bridge to start."
					)
				self.condition.wait(min(remaining, 0.25))

	def wait_for_markers(self, marker_ids, timeout=MARKER_TIMEOUT, after_sequence=0):
		required_ids = set(marker_ids)
		deadline = time.monotonic() + timeout
		with self.condition:
			while True:
				if self.error is not None:
					raise self.error
				snapshot = self.latest
				if (
					snapshot is not None
					and snapshot["sequence"] > after_sequence
					and required_ids.issubset(snapshot["markers"])
				):
					return snapshot
				if self.process.poll() is not None:
					raise RuntimeError(
						"The SSH ArUco bridge stopped while waiting for marker data."
					)
				remaining = deadline - time.monotonic()
				if remaining <= 0:
					if not required_ids:
						raise TimeoutError(
							"Camera did not publish a new marker frame."
						)
					missing = (
						required_ids - set(snapshot["markers"])
						if snapshot is not None else required_ids
					)
					raise TimeoutError(
						"Camera did not report marker ID(s): %s."
						% ", ".join(str(marker_id) for marker_id in sorted(missing))
					)
				self.condition.wait(min(remaining, 0.25))

	def wait_for_marker_count(self, count, timeout=INITIAL_MARKER_TIMEOUT):
		deadline = time.monotonic() + timeout
		with self.condition:
			while True:
				if self.error is not None:
					raise self.error
				if self.latest is not None and len(self.latest["markers"]) >= count:
					return self.latest
				if self.process.poll() is not None:
					raise RuntimeError(
						"The SSH ArUco bridge stopped before all markers were seen."
					)
				remaining = deadline - time.monotonic()
				if remaining <= 0:
					found = (
						len(self.latest["markers"]) if self.latest is not None else 0
					)
					raise TimeoutError(
						"Camera saw %s marker(s); need at least %s for the connected mBots."
						% (found, count)
					)
				self.condition.wait(min(remaining, 0.25))

	def send_velocity(self, linear_x, angular_z):
		if not self.control_tank:
			raise RuntimeError("Tank control is disabled for this ArUco bridge.")
		if not all(
			math.isfinite(value) and abs(value) <= 0.5
			for value in (linear_x, angular_z)
		):
			raise ValueError("Tank velocity exceeds the safe command limit.")
		if self.process.poll() is not None or self.process.stdin is None:
			raise RuntimeError("The SSH ArUco bridge is not running.")
		command = json.dumps(
			{
				"event": "velocity",
				"linear_x": linear_x,
				"angular_z": angular_z,
			}
		)
		try:
			self.process.stdin.write(command + "\n")
			self.process.stdin.flush()
		except OSError as error:
			raise RuntimeError("Could not send a tank command over SSH.") from error

	def stop(self):
		if self.control_tank and self.process.poll() is None:
			self.send_velocity(0.0, 0.0)

	def close(self):
		close_error = None
		if self.process.poll() is None:
			try:
				self.stop()
			except (OSError, RuntimeError) as error:
				close_error = error
			if self.process.stdin is not None:
				try:
					self.process.stdin.close()
				except OSError as error:
					if close_error is None:
						close_error = error
			try:
				self.process.wait(timeout=3)
			except subprocess.TimeoutExpired:
				self.process.terminate()
				try:
					self.process.wait(timeout=3)
				except subprocess.TimeoutExpired:
					self.process.kill()
					self.process.wait()
		if close_error is not None:
			raise RuntimeError("Could not cleanly stop the SSH ArUco bridge.") \
				from close_error
