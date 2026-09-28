"""Open an interactive SSH shell using OpenSSH."""

import argparse
import subprocess
import sys


DEFAULT_HOST = "ubuntu@caterpillar.local"


def main(argv=None):
	parser = argparse.ArgumentParser(
		description="Open an interactive SSH connection."
	)
	parser.add_argument(
		"host",
		nargs="?",
		default=DEFAULT_HOST,
		help="SSH host or user@host (default: %(default)s)",
	)
	args = parser.parse_args(argv)

	# Inherit the terminal so OpenSSH can prompt for the password if needed.
	result = subprocess.run(["ssh", args.host], check=False)
	return result.returncode


if __name__ == "__main__":
	sys.exit(main())
