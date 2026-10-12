"""Connect to the tank over SSH and keep its ROS 2 motor node running."""

import argparse
import shlex
import subprocess
import sys


DEFAULT_HOST = "ubuntu@caterpillar.local"
STARTUP_TIMEOUT = 30


def ssh_command(host, remote_script, allocate_terminal=True):
	"""Build an OpenSSH command for a shell script on the remote host."""
	command = ["ssh", "-t" if allocate_terminal else "-T", host]
	command.append("bash -lc " + shlex.quote(remote_script))
	return command


def tank_startup_script(after_ready=""):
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


def main(argv=None):
	parser = argparse.ArgumentParser(
		description=(
			"Connect to the tank over SSH and start its ROS 2 motor controller "
			"without sending movement test commands."
		)
	)
	parser.add_argument(
		"host",
		nargs="?",
		default=DEFAULT_HOST,
		help="SSH host or user@host (default: %(default)s)",
	)
	args = parser.parse_args(argv)
	return subprocess.run(
		ssh_command(args.host, tank_startup_script()),
		check=False,
	).returncode


if __name__ == "__main__":
	sys.exit(main())
