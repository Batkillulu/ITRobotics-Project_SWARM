"""Start the tank's ROS 2 bringup over SSH and report its health."""

import argparse
import shlex
import subprocess
import sys


DEFAULT_HOST = "ubuntu@caterpillar.local"
STARTUP_TIMEOUT = 60
COMMAND_TIMEOUT = 5


def ssh_command(host, remote_script):
	"""Build an OpenSSH command for a script on the remote host."""
	return [
		"ssh",
		"-t",
		host,
		"bash -lc " + shlex.quote(remote_script),
	]


def tank_startup_script(ros_setup=""):
	"""Launch robot bringup and verify the ROS graph and motor topic."""
	script = r"""
set -Eeuo pipefail

workspace="$HOME/ITRobotics-Project_SWARM/tank_ws"
ros_setup=__ROS_SETUP__
bringup_pid=""

cleanup() {
	status=$?
	trap - EXIT INT TERM
	if [[ -n "$bringup_pid" ]]; then
		kill -INT "$bringup_pid" 2>/dev/null || true
		for ((attempt = 0; attempt < 5; attempt++)); do
			if ! kill -0 "$bringup_pid" 2>/dev/null; then
				break
			fi
			sleep 1
		done
		kill "$bringup_pid" 2>/dev/null || true
		wait "$bringup_pid" 2>/dev/null || true
	fi
	exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if [[ ! -d "$workspace" ]]; then
	printf 'ROS 2 workspace not found: %s\n' "$workspace" >&2
	exit 1
fi
cd "$workspace"
if [[ ! -f "$workspace/install/local_setup.bash" ]]; then
	printf 'ROS 2 workspace setup file not found: %s/install/local_setup.bash\n' \
		"$workspace" >&2
	exit 1
fi
if ! command -v timeout >/dev/null 2>&1; then
	printf 'The remote timeout utility is required for bounded ROS health checks.\n' >&2
	exit 1
fi

set +u
if [[ -n "$ros_setup" ]]; then
	if [[ ! -f "$ros_setup" ]]; then
		printf 'Specified ROS 2 setup file not found: %s\n' "$ros_setup" >&2
		exit 1
	fi
	printf 'Sourcing ROS 2 underlay: %s\n' "$ros_setup"
	source "$ros_setup"
elif ! command -v ros2 >/dev/null 2>&1; then
	if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
		ros_setup="/opt/ros/$ROS_DISTRO/setup.bash"
	else
		shopt -s nullglob
		ros_setups=(/opt/ros/*/setup.bash)
		shopt -u nullglob
		if (( ${#ros_setups[@]} == 1 )); then
			ros_setup="${ros_setups[0]}"
		elif (( ${#ros_setups[@]} == 0 )); then
			printf 'Could not find a ROS 2 installation under /opt/ros, and ros2 is not on PATH.\n' >&2
			printf 'Install/source the ROS 2 distro setup file before the workspace overlay, or pass --ros-setup.\n' >&2
			exit 1
		else
			printf 'Multiple ROS 2 installations found; specify the underlay using --ros-setup:\n' >&2
			printf '  %s\n' "${ros_setups[@]}" >&2
			exit 1
		fi
	fi
	printf 'Sourcing ROS 2 underlay: %s\n' "$ros_setup"
	source "$ros_setup"
fi
source "$workspace/install/local_setup.bash"
set -u

if ! command -v ros2 >/dev/null 2>&1; then
	printf 'ROS 2 setup completed, but ros2 is still not on PATH.\n' >&2
	printf 'Check the selected underlay and workspace installation, or pass --ros-setup.\n' >&2
	exit 1
fi
report_health() {
	local nodes
	printf '\n========== ROS 2 connection health ==========\n'
	printf '\n--- Nodes ---\n'
	nodes="$(timeout __COMMAND_TIMEOUT__s ros2 node list 2>/dev/null || true)"
	if [[ -n "$nodes" ]]; then
		printf '%s\n' "$nodes"
		while IFS= read -r node; do
			[[ -n "$node" ]] || continue
			printf '\n--- Node: %s ---\n' "$node"
			timeout __COMMAND_TIMEOUT__s ros2 node info "$node" \
				|| printf 'Could not retrieve details for node %s.\n' "$node"
		done <<< "$nodes"
	else
		printf 'No ROS 2 nodes could be discovered.\n'
	fi

	printf '\n--- Topics and types ---\n'
	timeout __COMMAND_TIMEOUT__s ros2 topic list -t \
		|| printf 'Could not retrieve the ROS 2 topic list.\n'

	printf '\n--- /cmd_vel endpoints ---\n'
	timeout __COMMAND_TIMEOUT__s ros2 topic info /cmd_vel --verbose \
		|| printf 'Could not retrieve /cmd_vel endpoint details.\n'

	printf '=============================================\n\n'
}

printf 'Starting robot bringup with: ros2 launch tankpkg robot_bringup.launch.py\n'
ros2 launch tankpkg robot_bringup.launch.py &
bringup_pid=$!

ready=false
deadline=$((SECONDS + __STARTUP_TIMEOUT__))
while ((SECONDS < deadline)); do
	if ! kill -0 "$bringup_pid" 2>/dev/null; then
		printf 'Robot bringup exited before the ROS graph became ready.\n' >&2
		wait "$bringup_pid" || bringup_status=$?
		printf 'Robot bringup exit status: %s\n' "${bringup_status:-unknown}" >&2
		report_health
		exit 1
	fi

	nodes="$(timeout __COMMAND_TIMEOUT__s ros2 node list 2>/dev/null || true)"
	motor_info="$(timeout __COMMAND_TIMEOUT__s ros2 node info /tank_motor_controller 2>/dev/null || true)"
	cmd_vel_info="$(timeout __COMMAND_TIMEOUT__s ros2 topic info /cmd_vel --verbose 2>/dev/null || true)"

	if grep -Fxq '/tank_motor_controller' <<< "$nodes" \
		&& grep -Fq '/cmd_vel: geometry_msgs/msg/Twist' <<< "$motor_info" \
		&& grep -Fq 'Type: geometry_msgs/msg/Twist' <<< "$cmd_vel_info" \
		&& grep -Eq '^Subscription count: [1-9][0-9]*$' <<< "$cmd_vel_info"; then
		ready=true
		break
	fi
	sleep 1
done

if [[ "$ready" != true ]]; then
	printf 'Robot bringup did not pass all health checks within %s seconds.\n' \
		"__STARTUP_TIMEOUT__" >&2
	printf 'Required: /tank_motor_controller subscribes to /cmd_vel.\n' >&2
	report_health
	exit 1
fi

printf 'Health check passed: /tank_motor_controller subscribes to /cmd_vel.\n'
report_health
printf 'Bringup is running. Press Ctrl+C to stop it and close the SSH connection.\n'
wait "$bringup_pid"
"""
	for placeholder, value in (
		("__STARTUP_TIMEOUT__", STARTUP_TIMEOUT),
		("__COMMAND_TIMEOUT__", COMMAND_TIMEOUT),
	):
		script = script.replace(placeholder, str(value))
	script = script.replace("__ROS_SETUP__", shlex.quote(ros_setup))
	return script


def main(argv=None):
	parser = argparse.ArgumentParser(
		description=(
			"Connect to the tank over SSH, launch its ROS 2 bringup, and verify "
			"the running nodes and /cmd_vel topic."
		)
	)
	parser.add_argument(
		"host",
		nargs="?",
		default=DEFAULT_HOST,
		help="SSH host or user@host (default: %(default)s)",
	)
	parser.add_argument(
		"--ros-setup",
		metavar="REMOTE_PATH",
		default="",
		help=(
			"ROS 2 underlay setup.bash on the remote host; auto-detected when "
			"there is exactly one installation under /opt/ros"
		),
	)
	args = parser.parse_args(argv)
	return subprocess.run(
		ssh_command(args.host, tank_startup_script(args.ros_setup)),
		check=False,
	).returncode


if __name__ == "__main__":
	sys.exit(main())
