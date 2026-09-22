import time

from hid_loader import hid #this works, unlike the simple "import hid" which is not compatible with the Makeblock HID driver


class HIDCommunicationHandler():
	HID_REPORT_LENGTH = 30
	HID_REPORT_ID = 0x00
	MAKEBLOCK_HEADER = [0x1D, 0xFF, 0x55]

	def __init__(self) -> None:
		
		# mBot HID dongle characteristics
		self.vendor_id = 0x416 #1046
		self.product_id = 0xFFFF #65535
		
		# member variables
		self.mBots_list = []
		self.mBots_nb = 0
		self.mBots_path = []
		self.mBots = []
		
		# lists the connected mBots
		self.listConnectedmBots()
		
		# opens the HID communication with each mBot
		print("[INFO] Opening HID communication with each mBot:")
		for i in range(0, self.mBots_nb):
			print("-> mBot#%s : path=%s... " % (i, self.mBots_path[i]), end='')
			self.mBots.append(self.openHIDConnection(self.mBots_path[i]))
			print("Opened!")
			
	def listConnectedmBots(self):
		self.mBots_list = []
		self.mBots_path = []
		self.mBots_list = hid.enumerate(self.vendor_id, self.product_id)
		
		# counts the number of connected mBots
		self.mBots_nb = len(self.mBots_list)
		print("[INFO] There is/are %s connected mBots:" % self.mBots_nb)

		# prints the path of each connected mBot
		for i in range(0, self.mBots_nb):
			self.mBots_path.append(self.mBots_list[i]["path"])
			print("-> mBot#%s : path=%s" % (i, self.mBots_path[i]))
			
	def openHIDConnection(self, path):
		device = hid.Device(path=path)
		# Writes must complete before the next report is sent on Windows.
		device.nonblocking = False
		return device
		
	def closeHIDConnection(self):
		print("[INFO] Closing HID communication with each mBot:")
		for i in range(0, len(self.mBots)):
			print("-> mBot#%s : path=%s... " % (i, self.mBots_path[i]), end='')
			self.mBots[i].close()
			print("Closed!")
		self.mBots = []
		
	def sendData(self, mBotIndex, data):
		if not 0 <= mBotIndex < len(self.mBots):
			raise IndexError(
				"mBot index %s is not connected (connected: %s)"
				% (mBotIndex, len(self.mBots))
			)
		if not data:
			raise ValueError("mBot command data cannot be empty")
		if any(not isinstance(value, int) or not 0 <= value <= 0xff for value in data):
			raise ValueError("mBot command data must contain only bytes")

		# The HID API expects a report-ID byte before the 30-byte Makeblock frame.
		frame_length = self.HID_REPORT_LENGTH - len(self.MAKEBLOCK_HEADER)
		if len(data) > frame_length:
			raise ValueError(
				"mBot command data is too long (maximum: %s bytes)" % frame_length
			)

		padding_length = frame_length - len(data)
		
		byte_str = bytes(
			[self.HID_REPORT_ID] +
			self.MAKEBLOCK_HEADER +
			data+
			[0x00] * padding_length
		)
		
		print(
			"[INFO] Sending command to mBot#%s (%s)"
			% (mBotIndex, self.mBots_path[mBotIndex])
		)
		
		written = self.mBots[mBotIndex].write(byte_str)
		if written != len(byte_str):
			raise IOError(
				"Could not send the complete command to mBot#%s: "
				"wrote %s of %s bytes"
				% (mBotIndex, written, len(byte_str))
			)
		
		time.sleep(0.05)
		