#!/usr/bin/env python3
"""Estimate planar vehicle pose by integrating Isaac Sim odometry twist."""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data


class OdomPoseEstimator(Node):
    def __init__(self):
        super().__init__('odom_pose_estimator')

        self.declare_parameter('input_odom_topic', '/odom')
        self.declare_parameter('estimated_odom_topic', '/estimated_odom')
        self.declare_parameter('maximum_integration_dt_s', 0.25)

        input_topic = str(
            self.get_parameter('input_odom_topic').value
        )
        output_topic = str(
            self.get_parameter('estimated_odom_topic').value
        )
        self.maximum_integration_dt = max(
            0.0,
            float(self.get_parameter('maximum_integration_dt_s').value),
        )

        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.yaw = 0.0
        self.last_source_stamp = None
        self.initialized = False

        self.odom_pub = self.create_publisher(
            Odometry, output_topic, QoSProfile(depth=10)
        )
        self.odom_sub = self.create_subscription(
            Odometry,
            input_topic,
            self.odom_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            'Integrating planar pose from {} and publishing {}.'.format(
                input_topic, output_topic
            )
        )

    @staticmethod
    def stamp_seconds(stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    @staticmethod
    def yaw_from_quaternion(orientation):
        return math.atan2(
            2.0 * (
                orientation.w * orientation.z
                + orientation.x * orientation.y
            ),
            1.0 - 2.0 * (
                orientation.y * orientation.y
                + orientation.z * orientation.z
            ),
        )

    @staticmethod
    def normalized_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def seed_from_source_pose(self, msg):
        position = msg.pose.pose.position
        self.x = float(position.x)
        self.y = float(position.y)
        self.z = float(position.z)
        self.yaw = self.yaw_from_quaternion(msg.pose.pose.orientation)

    def odom_callback(self, msg):
        stamp = self.stamp_seconds(msg.header.stamp)
        linear = msg.twist.twist.linear
        angular_z = float(msg.twist.twist.angular.z)
        velocity_x = float(linear.x)
        velocity_y = float(linear.y)
        source_values = (
            velocity_x,
            velocity_y,
            angular_z,
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            float(msg.pose.pose.position.z),
        )
        if not all(math.isfinite(value) for value in source_values):
            self.get_logger().warning(
                'Ignoring odometry sample with non-finite pose or twist.'
            )
            return

        if not self.initialized:
            self.seed_from_source_pose(msg)
            self.initialized = True
        else:
            delta_time = stamp - self.last_source_stamp
            if delta_time <= 0.0 or delta_time > self.maximum_integration_dt:
                self.seed_from_source_pose(msg)
                self.get_logger().warning(
                    'Odometry timestamp interval {:.3f} s is outside (0, {:.3f}]; '
                    're-anchoring estimated pose from Isaac Sim.'.format(
                        delta_time, self.maximum_integration_dt
                    ),
                    throttle_duration_sec=2.0,
                )
            else:
                delta_yaw = angular_z * delta_time
                midpoint_yaw = self.yaw + 0.5 * delta_yaw
                cosine = math.cos(midpoint_yaw)
                sine = math.sin(midpoint_yaw)

                self.x += (
                    velocity_x * cosine - velocity_y * sine
                ) * delta_time
                self.y += (
                    velocity_x * sine + velocity_y * cosine
                ) * delta_time
                self.z = float(msg.pose.pose.position.z)
                self.yaw = self.normalized_angle(self.yaw + delta_yaw)

        self.last_source_stamp = stamp
        self.publish_estimated_odom(msg)

    def publish_estimated_odom(self, source):
        estimated = Odometry()
        estimated.header = source.header
        estimated.child_frame_id = source.child_frame_id or 'base_link'
        estimated.twist = source.twist
        estimated.pose.covariance = source.pose.covariance
        estimated.twist.covariance = source.twist.covariance

        estimated.pose.pose.position.x = self.x
        estimated.pose.pose.position.y = self.y
        estimated.pose.pose.position.z = self.z
        estimated.pose.pose.orientation.x = 0.0
        estimated.pose.pose.orientation.y = 0.0
        estimated.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        estimated.pose.pose.orientation.w = math.cos(self.yaw / 2.0)

        self.odom_pub.publish(estimated)


def main(args=None):
    rclpy.init(args=args)
    node = OdomPoseEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
