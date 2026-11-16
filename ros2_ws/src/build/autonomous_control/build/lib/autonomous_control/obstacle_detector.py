import math

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32, Bool


class ObstacleDetector(Node):

    def __init__(self):
        super().__init__('obstacle_detector')

        # Parameters
        self.declare_parameter('obstacle_threshold', 1.5)
        self.declare_parameter('sensor_timeout', 0.5)

        self.obstacle_threshold = (
            self.get_parameter('obstacle_threshold')
            .get_parameter_value()
            .double_value
        )

        self.sensor_timeout = (
            self.get_parameter('sensor_timeout')
            .get_parameter_value()
            .double_value
        )

        # Latest sensor information
        self.last_sensor_time = None
        self.obstacle_detected = True

        # Subscriber: obstacle distance from Isaac Sim
        self.distance_sub = self.create_subscription(
            Float32,
            '/obstacle_distance',
            self.distance_callback,
            10
        )

        # Publisher: obstacle detection state
        self.obstacle_pub = self.create_publisher(
            Bool,
            '/obstacle_detected',
            10
        )

        # Timer to check whether sensor data is still arriving
        self.timer = self.create_timer(
            0.1,
            self.check_sensor_timeout
        )

        self.get_logger().info('Obstacle Detector started.')
        self.get_logger().info(
            f'Obstacle threshold: {self.obstacle_threshold:.2f} m'
        )

    def distance_callback(self, msg):

        distance = float(msg.data)

        # Record when the latest sensor message arrived
        self.last_sensor_time = self.get_clock().now()

        # Validate measurement
        if not math.isfinite(distance) or distance < 0.0:
            self.get_logger().warning(
                f'Invalid obstacle distance: {distance}'
            )

            self.update_obstacle_state(True)
            return

        # Check whether an obstacle is within the safety threshold
        detected = distance <= self.obstacle_threshold

        self.update_obstacle_state(detected)

        # Print the current measurement
        self.get_logger().info(
            f'Distance: {distance:.2f} m | '
            f'Obstacle detected: {detected}'
        )

    def update_obstacle_state(self, detected):

        # Only publish and log when the state changes
        if detected != self.obstacle_detected:

            self.obstacle_detected = detected

            msg = Bool()
            msg.data = detected

            self.obstacle_pub.publish(msg)

            if detected:
                self.get_logger().warning('OBSTACLE DETECTED!')
            else:
                self.get_logger().info('Path is clear.')

        else:
            # Keep publishing the current state
            msg = Bool()
            msg.data = detected

            self.obstacle_pub.publish(msg)

    def check_sensor_timeout(self):

        # No sensor message has arrived yet
        if self.last_sensor_time is None:
            self.update_obstacle_state(True)
            return

        elapsed = (
            self.get_clock().now() - self.last_sensor_time
        ).nanoseconds / 1e9

        # If sensor data stops arriving, use a conservative state
        if elapsed > self.sensor_timeout:

            if not self.obstacle_detected:
                self.get_logger().warning(
                    'Obstacle sensor timeout! '
                    'Assuming unsafe condition.'
                )

            self.update_obstacle_state(True)


def main(args=None):

    rclpy.init(args=args)

    node = ObstacleDetector()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()