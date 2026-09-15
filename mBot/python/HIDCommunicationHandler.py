import hid
import time

class HIDCommunicationHandler():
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
			
		pass
		
		
	def listConnectedmBots(self):
		self.mBots_list = hid.enumerate(self.vendor_id, self.product_id)
		
		# counts the number of connected mBots
		self.mBots_nb = len(self.mBots_list)
		print("[INFO] There is/are %s connected mBots:" % self.mBots_nb)

		# prints the path of each connected mBot
		for i in range(0, self.mBots_nb):
			self.mBots_path.append(self.mBots_list[i]["path"])
			print("-> mBot#%s : path=%s" % (i, self.mBots_path[i]))
			
	def openHIDConnection(self, path):
		device = hid.device()
		device.open_path(path)
		device.set_nonblocking(1)
		return device
		
	def closeHIDConnection(self):
		print("[INFO] Closing HID communication with each mBot:")
		for i in range(0,  self.mBots_nb):
			print("-> mBot#%s : path=%s... " % (i, self.mBots_path[i]), end='')
			self.mBots[i].close()
			print("Closed!")
		pass
		
	def sendData(self, mBotIndex, data):
		# creates the header
		header = [ 29, 0xff, 0x55 ]
		
		# sets the total and padding lengths
		total_length = 29 #original size in Makeblock software but could be less
		padding_length = max(0, total_length-len(header)-len(data)+1)
		
		byte_str = bytes(
			header +
			data+
			[0x00] * padding_length
		)
		
		#print("[INFO] Data sent to mBot#%s:", mBotIndex)
		#print(byte_str)
		
		self.mBots[mBotIndex].write(byte_str)
		
		time.sleep(0.05)
			
		pass
		
		
		
		