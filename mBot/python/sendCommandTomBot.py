import sys, getopt
import time
from HIDCommunicationHandler import HIDCommunicationHandler




def main(argv):
	# Connect with mBot1 and 2
	handler = HIDCommunicationHandler()
		
	#possible movements
	#-> controlling each wheel speed separately
	# dataLen cmdType leftWheelSpeedSign leftWheelSpeed rightWheelSpeedSign rightWheelSpeed
		#forward 0x05, 0x00, 0x00, 0xff, 0x00, 0xff,
		#backward 0x05, 0x00, 0x01, 0xff, 0x01, 0xff,
		#stop 0x05, 0x00, 0x00, 0x00, 0x00, 0x00,
		#turn left 0x05, 0x00, 0x01, 0xff, 0x00, 0xff,
		#turn right 0x05, 0x00, 0x00, 0xff, 0x01, 0x0ff
		
	#-> controlling the robot angle
	# dataLen cmdType angleSign angle
	
	# mBot1 goes forward
	data = [0x05, 0x01, 0x00, 0xff, 0x00, 0xff]
	handler.sendData(0, data)
	
	# mBot2 spins left 
	data = [0x05, 0x01, 0x01, 0xff, 0x00, 0xff]
	handler.sendData(1, data)
	
	time.sleep(1)
	
	# mBot1 goes backward
	data = [0x05, 0x01, 0x01, 0xff, 0x01, 0xff]
	handler.sendData(0, data)
	
	# mBot2 spins right
	data = [0x05, 0x01, 0x00, 0xff, 0x01, 0xff]
	handler.sendData(1, data)
	
	time.sleep(1)
		
	# mBot1 and 2 stop
	data = [0x05, 0x01, 0x00, 0x00, 0x00, 0x00]
	handler.sendData(0, data)
	handler.sendData(1, data)
	
	# mBot1 spins to 45
	data = [0x05, 0x00, 0x00, 0x2d]
	handler.sendData(0, data)
	
	# mBot2 spins to -90
	data = [0x05, 0x00, 0x01, 0x5a]
	handler.sendData(1, data)
	
	time.sleep(3)
	
	# Disconnect with mBot1 and 2
	handler.closeHIDConnection()


if __name__ == "__main__":
	main(sys.argv[1:])