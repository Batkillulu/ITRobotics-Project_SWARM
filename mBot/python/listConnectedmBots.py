import sys, getopt

from hid_loader import hid

# mBot HID dongle
vendor_id = 0x0416 #1046
product_id = 0xFFFF #65535


def main(argv):
	#lists the connected all the HID devices
	print("[INFO] The connected HID devices are:")
	for device in hid.enumerate():
		keys = list(device.keys())
		keys.sort()
		for key in keys:
			print("%s : %s" % (key, device[key]))
		print()
	
	# lists the connected mBots
	print("=================================")
	mBots_list = hid.enumerate(vendor_id, product_id)

	# counts the number of connected mBots
	mBots_nb = len(mBots_list)
	print("[INFO] There is/are %s connected mBots:" % mBots_nb)

	# prints the path of eac connected mBot
	for i in range(0, mBots_nb):
		print("-> mBot#%s : path=%s" % (i, mBots_list[i]["path"]))


if __name__ == "__main__":
	main(sys.argv[1:])