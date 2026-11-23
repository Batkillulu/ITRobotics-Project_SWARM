"""Display live ArUco marker data from the Raspberry Pi camera."""

import argparse
import math
import sys
import time

from aruco_bridge import ArucoBridge, DEFAULT_HOST


FRAME_TIMEOUT = 10.0
DEFAULT_DISPLAY_INTERVAL = 1.0


def _print_snapshot(snapshot):
	markers = snapshot["markers"]
	print(
		"\nFrame %s (%s): %s marker(s)"
		% (snapshot["sequence"], snapshot["frame_id"], len(markers))
	)
	if not markers:
		print("No markers detected in this frame.")
		return

	for marker_id, marker in sorted(markers.items()):
		print(
			"  ID %s | pixel=(%.1f, %.1f) | "
			"xyz=(%.3f, %.3f, %.3f) m | distance=%.3f m"
			% (
				marker_id,
				marker["pixel_x"],
				marker["pixel_y"],
				marker["x"],
				marker["y"],
				marker["z"],
				marker["distance"],
			)
		)


def main(argv=None):
	parser = argparse.ArgumentParser(
		description="Read ArUco marker data from the Raspberry Pi camera."
	)
	parser.add_argument(
		"--host",
		default=DEFAULT_HOST,
		help="SSH host for the Raspberry Pi (default: %(default)s)",
	)
	parser.add_argument(
		"--interval",
		type=float,
		default=DEFAULT_DISPLAY_INTERVAL,
		help="seconds between displayed frames (default: %(default)s)",
	)
	args = parser.parse_args(argv)
	if not math.isfinite(args.interval) or args.interval <= 0:
		parser.error("--interval must be a positive number")

	bridge = None
	try:
		bridge = ArucoBridge(args.host, control_tank=False)
		print(
			"Camera bridge connected. Reading /aruco/markers from %s; "
			"press Ctrl+C to stop."
			% args.host
		)
		sequence = bridge.latest_sequence
		while True:
			snapshot = bridge.wait_for_markers(
				(), timeout=FRAME_TIMEOUT, after_sequence=sequence
			)
			time.sleep(args.interval)
			latest = bridge.latest_snapshot
			if latest is not None and latest["sequence"] > snapshot["sequence"]:
				snapshot = latest
			sequence = snapshot["sequence"]
			_print_snapshot(snapshot)
	except KeyboardInterrupt:
		print("\nCamera test stopped.")
		return 0
	except (RuntimeError, TimeoutError) as error:
		print("[camera] ERROR: %s" % error, file=sys.stderr)
		return 1
	finally:
		if bridge is not None:
			bridge.close()


if __name__ == "__main__":
	sys.exit(main())
