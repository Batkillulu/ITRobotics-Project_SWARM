"""Connect to the tank over SSH and start the robot bringup."""

import argparse
import shlex
import subprocess
import sys


DEFAULT_HOST = "ubuntu@caterpillar.local"
ROS_SETUP = "/opt/ros/humble/setup.bash"
WORKSPACE_SETUP = (
	"/home/ubuntu/ITRobotics-Project_SWARM/tank_ws/install/local_setup.bash"
)


def main(argv=None):
	parser = argparse.ArgumentParser(
		description="Connect over SSH and run the robot bringup launch file."
	)
	parser.add_argument(
		"host",
		nargs="?",
		default=DEFAULT_HOST,
		help="SSH host or user@host (default: %(default)s)",
	)
	args = parser.parse_args(argv)
	remote_script = (
		"source "
		+ shlex.quote(ROS_SETUP)
		+ " && source "
		+ shlex.quote(WORKSPACE_SETUP)
		+ " && ros2 launch tankpkg robot_bringup.launch.py"
	)
	command = [
		"ssh",
		"-tt",
		args.host,
		"bash -lc " + shlex.quote(remote_script),
	]
	return subprocess.run(command, check=False).returncode


if __name__ == "__main__":
	sys.exit(main())
