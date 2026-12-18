"""Turn the simulated ultrasonic (LaserScan fan) into the single distance the team's
obstacle_detector expects on /obstacle_distance (std_msgs/Float32, metres, +inf = no echo)."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class ScanToDistance(Node):
    def __init__(self):
        super().__init__('scan_to_distance')
        self.pub = self.create_publisher(Float32, '/obstacle_distance', 10)
        self.create_subscription(LaserScan, '/ultrasonic/scan', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        out = Float32()
        out.data = min(valid) if valid else float('inf')
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ScanToDistance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
