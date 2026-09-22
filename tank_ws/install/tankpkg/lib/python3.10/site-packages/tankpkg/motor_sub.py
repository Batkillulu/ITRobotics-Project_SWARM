#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from rrb2 import RRB2

class TankMotorController(Node):
    def __init__(self):
        super().__init__('tank_motor_controller')
        self.rr = RRB2()
        
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )
        self.get_logger().info('Tank Motor Controller Node Started. Listening to /cmd_vel...')

    def cmd_vel_callback(self, msg):
        linear_x = msg.linear.x    # Forward / Backward
        angular_z = msg.angular.z  # Left / Right

        if linear_x == 0.0 and angular_z == 0.0:
            self.rr.stop()
            return

        if linear_x > 0:
            speed = min(abs(0.5 + linear_x), 1.0)
            self.rr.set_motors(speed, 0, speed, 0)
        elif linear_x < 0:
            speed = min(abs(0.5 + linear_x), 1.0)
            self.rr.set_motors(speed, 1, speed, 1)
        elif angular_z > 0:
            # Turn Left
            speed = min(abs(0.5 + angular_z), 1.0)
            self.rr.set_motors(speed, 0, speed, 1)
        elif angular_z < 0:
            # Turn Right
            speed = min(abs(0.5 + angular_z), 1.0)
            self.rr.set_motors(speed, 1, speed, 0)

    def destroy_node(self):
        self.rr.stop()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = TankMotorController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()