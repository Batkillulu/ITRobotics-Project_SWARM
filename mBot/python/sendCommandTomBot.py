import sys, getopt
import time
from hid_loader import hid
from HIDCommunicationHandler import HIDCommunicationHandler




def main(argv):
	# Connect with both USB HID dongles.
	handler = HIDCommunicationHandler()
	if handler.mBots_nb < 2:
		handler.closeHIDConnection()
		raise RuntimeError(
			"This demo requires two connected mBots; found %s."
			% handler.mBots_nb
		)

	# These are dongle indexes, not guaranteed physical robot numbers.
	dongle0 = 0
	dongle1 = 1
	forward = [0x05, 0x02, 0x00, 0xff, 0x00, 0xff]
	stop = [0x05, 0x02, 0x00, 0x00, 0x00, 0x00]

	try:
		for dongle in (dongle0, dongle1):
			print(
				"\nTesting dongle %s. The paired robot should move forward."
				% dongle
			)
			handler.sendData(dongle, forward)
			time.sleep(5)
			handler.sendData(dongle, stop)
			time.sleep(1)
	finally:
		# Stop both robots before closing the HID devices.
		for dongle in (dongle0, dongle1):
			try:
				handler.sendData(dongle, stop)
			except (hid.HIDException, OSError) as error:
				print("Could not stop dongle %s: %s" % (dongle, error))
		handler.closeHIDConnection()


if __name__ == "__main__":
	main(sys.argv[1:])