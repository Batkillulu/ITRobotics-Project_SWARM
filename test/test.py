import serial
import time
import keyboard

COM_PORT = "COM3"
BAUDRATE = 115200

ser = serial.Serial(COM_PORT, BAUDRATE, timeout=0.1)

time.sleep(2)

def send_command(left_speed, right_speed):
    # Limit speed
    left_speed = max(-250, min(250, left_speed))
    right_speed = max(-250, min(250, right_speed))

    # Sign: 0 = positive, 1 = negative
    left_sign = 1 if left_speed < 0 else 0
    right_sign = 1 if right_speed < 0 else 0

    left_speed = abs(left_speed)
    right_speed = abs(right_speed)

    # Command 2 = motor control
    packet = bytes([
        0xFF,
        0x55,
        0x05,       # data length
        0x02,       # command index
        left_sign,
        left_speed,
        right_sign,
        right_speed
    ])

    ser.write(packet)


def stop():
    send_command(0, 0)


print("mBot controller started")
print("W = forward")
print("S = backward")
print("A = left")
print("D = right")
print("SPACE = stop")
print("ESC = quit")

try:
    while True:

        if keyboard.is_pressed("z"):
            send_command(200, 200)

        elif keyboard.is_pressed("s"):
            send_command(-200, -200)

        elif keyboard.is_pressed("q"):
            send_command(-150, 150)

        elif keyboard.is_pressed("d"):
            send_command(150, -150)

        elif keyboard.is_pressed("space"):
            stop()

        else:
            stop()

        if keyboard.is_pressed("esc"):
            break

        time.sleep(0.05)

finally:
    stop()
    ser.close()