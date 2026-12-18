"""Convert the team's /ackermann_cmd (speed, steering angle) into the /cmd_vel Twist that the
Gazebo AckermannSteering plugin expects: linear.x = v, angular.z = v * tan(delta) / L."""
import math

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Twist
from rclpy.node import Node


class AckermannToTwist(Node):
    def __init__(self):
        super().__init__('ackermann_to_twist')
        self.declare_parameter('wheelbase_m', 0.23)
        self.L = float(self.get_parameter('wheelbase_m').value)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(AckermannDriveStamped, '/ackermann_cmd', self.cb, 10)

    def cb(self, msg):
        v = float(msg.drive.speed)
        delta = float(msg.drive.steering_angle)
        t = Twist()
        t.linear.x = v
        t.angular.z = v * math.tan(delta) / self.L
        self.pub.publish(t)


def main(args=None):
    rclpy.init(args=args)
    node = AckermannToTwist()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())   # stop the car when the adapter stops
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
