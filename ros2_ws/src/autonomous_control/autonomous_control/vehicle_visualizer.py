#!/usr/bin/env python3
"""Publish visualization-only vehicle joints, pose, paths, and telemetry."""

import math
import json
import os
from collections import deque
from datetime import datetime, timezone
from statistics import median

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


class VehicleVisualizer(Node):
    def __init__(self):
        super().__init__('vehicle_visualizer')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('ackermann_topic', '/ackermann_cmd')
        self.declare_parameter('obstacle_distance_topic', '/obstacle_distance')
        self.declare_parameter('obstacle_topic', '/obstacle_detected')
        self.declare_parameter('wheelbase_m', 0.23)
        self.declare_parameter('track_width_m', 0.18824)
        self.declare_parameter('wheel_radius_m', 0.025)
        self.declare_parameter('visualization_frame', 'viz_base_link')
        self.declare_parameter('joint_states_topic', '/visualization/joint_states')
        self.declare_parameter('vehicle_markers_topic', '/visualization/vehicle_state')
        self.declare_parameter('planner_markers_topic', '/visualization/planner_paths')
        self.declare_parameter('odom_trail_topic', '/visualization/odom_points')
        self.declare_parameter('obstacle_map_topic', '/visualization/obstacle_map')
        self.declare_parameter(
            'obstacle_map_file_path',
            '~/Study/Projects/Autonomous/Autonomous-Project/ros2_ws/data/obstacle_map.json',
        )
        self.declare_parameter('clear_obstacle_map_on_start', True)
        self.declare_parameter('obstacle_threshold_m', 1.5)
        self.declare_parameter('obstacle_sensor_forward_offset_m', 0.185819)
        self.declare_parameter('obstacle_sensor_lateral_offset_m', 0.000191)
        self.declare_parameter('obstacle_minimum_readings', 3)
        self.declare_parameter('obstacle_merge_radius_m', 0.35)
        self.declare_parameter('obstacle_radius_m', 0.15)
        self.declare_parameter('obstacle_height_m', 0.30)
        self.declare_parameter('obstacle_ground_z_m', 0.0)

        get = lambda name: self.get_parameter(name).value
        self.wheelbase = float(get('wheelbase_m'))
        self.track_width = float(get('track_width_m'))
        self.wheel_radius = float(get('wheel_radius_m'))
        self.visualization_frame = str(get('visualization_frame'))
        self.obstacle_map_file_path = os.path.abspath(
            os.path.expanduser(str(get('obstacle_map_file_path')))
        )
        self.clear_obstacle_map_on_start = bool(
            get('clear_obstacle_map_on_start')
        )
        self.obstacle_threshold = float(get('obstacle_threshold_m'))
        self.obstacle_sensor_forward = float(
            get('obstacle_sensor_forward_offset_m')
        )
        self.obstacle_sensor_lateral = float(
            get('obstacle_sensor_lateral_offset_m')
        )
        self.obstacle_minimum_readings = max(
            1, int(get('obstacle_minimum_readings'))
        )
        self.obstacle_merge_radius = max(
            0.0, float(get('obstacle_merge_radius_m'))
        )
        self.obstacle_radius = max(0.01, float(get('obstacle_radius_m')))
        self.obstacle_height = max(0.01, float(get('obstacle_height_m')))
        self.obstacle_ground_z = float(get('obstacle_ground_z_m'))

        self.latest_odometry = None
        self.latest_distance = None
        self.obstacle_detected = None
        self.odom_pose = None
        self.odom_frame_id = None
        self.obstacle_map_frame = None
        self.obstacle_samples = deque(maxlen=5)
        self.last_obstacle_map_update = 0.0
        self.obstacles = []
        self.next_obstacle_id = 0
        if self.clear_obstacle_map_on_start:
            self.save_obstacle_map()
        else:
            self.load_obstacle_map()
        self.commanded_speed = 0.0
        self.commanded_steering = 0.0
        self.previous_stamp = None
        self.previous_speed = 0.0
        self.acceleration = 0.0
        self.wheel_position = 0.0
        self.left_path = None
        self.right_path = None
        self.selected_path = None
        self.odom_trail = deque(maxlen=1500)

        self.joint_pub = self.create_publisher(
            JointState, str(get('joint_states_topic')), 10
        )
        self.vehicle_marker_pub = self.create_publisher(
            MarkerArray, str(get('vehicle_markers_topic')), 10
        )
        self.planner_marker_pub = self.create_publisher(
            MarkerArray, str(get('planner_markers_topic')), 10
        )
        self.odom_trail_pub = self.create_publisher(
            Marker, str(get('odom_trail_topic')), 10
        )
        self.obstacle_map_pub = self.create_publisher(
            MarkerArray, str(get('obstacle_map_topic')), 10
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        self.odom_sub = self.create_subscription(
            Odometry, str(get('odom_topic')), self.odom_callback, 20
        )
        self.ackermann_sub = self.create_subscription(
            AckermannDriveStamped,
            str(get('ackermann_topic')),
            self.ackermann_callback,
            10,
        )
        self.distance_sub = self.create_subscription(
            Float32,
            str(get('obstacle_distance_topic')),
            self.distance_callback,
            10,
        )
        self.obstacle_sub = self.create_subscription(
            Bool, str(get('obstacle_topic')), self.obstacle_callback, 10
        )
        self.left_path_sub = self.create_subscription(
            Path, '/lane_planning/left_path', self.left_path_callback, 10
        )
        self.right_path_sub = self.create_subscription(
            Path, '/lane_planning/right_path', self.right_path_callback, 10
        )
        self.selected_path_sub = self.create_subscription(
            Path,
            '/lane_planning/selected_path',
            self.selected_path_callback,
            10,
        )
        self.obstacle_map_timer = self.create_timer(
            1.0, self.publish_obstacle_map
        )

    def ackermann_callback(self, msg):
        self.commanded_speed = float(msg.drive.speed)
        self.commanded_steering = float(msg.drive.steering_angle)
        self.publish_vehicle_markers()

    def distance_callback(self, msg):
        self.latest_distance = float(msg.data)
        self.record_obstacle_reading()
        self.publish_vehicle_markers()

    def obstacle_callback(self, msg):
        self.obstacle_detected = bool(msg.data)
        if not self.obstacle_detected:
            self.obstacle_samples.clear()
        self.publish_vehicle_markers()

    def left_path_callback(self, msg):
        self.left_path = msg
        self.publish_planner_markers()

    def right_path_callback(self, msg):
        self.right_path = msg
        self.publish_planner_markers()

    def selected_path_callback(self, msg):
        self.selected_path = msg
        self.publish_planner_markers()

    @staticmethod
    def stamp_seconds(stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def odom_callback(self, msg):
        self.latest_odometry = msg
        self.odom_frame_id = msg.header.frame_id or 'odom'
        if self.obstacle_map_frame is None:
            self.obstacle_map_frame = self.odom_frame_id
            if self.clear_obstacle_map_on_start:
                self.save_obstacle_map()
        pose = msg.pose.pose
        orientation = pose.orientation
        yaw = math.atan2(
            2.0 * (
                orientation.w * orientation.z
                + orientation.x * orientation.y
            ),
            1.0 - 2.0 * (
                orientation.y * orientation.y
                + orientation.z * orientation.z
            ),
        )
        self.odom_pose = (
            float(pose.position.x),
            float(pose.position.y),
            yaw,
        )
        linear = msg.twist.twist.linear
        actual_speed = math.hypot(float(linear.x), float(linear.y))
        current_stamp = self.stamp_seconds(msg.header.stamp)

        if self.previous_stamp is not None:
            delta_time = current_stamp - self.previous_stamp
            if 1e-3 < delta_time <= 1.0:
                self.acceleration = (
                    actual_speed - self.previous_speed
                ) / delta_time
            else:
                self.acceleration = 0.0
                delta_time = 0.0
        else:
            delta_time = 0.0

        self.previous_stamp = current_stamp
        self.previous_speed = actual_speed
        if delta_time > 0.0:
            self.wheel_position += actual_speed * delta_time / self.wheel_radius

        self.publish_vehicle_transform(msg)
        self.publish_odom_path(msg)
        self.publish_joint_states(msg, linear.x / self.wheel_radius)
        self.publish_vehicle_markers()

    def load_obstacle_map(self):
        if not os.path.isfile(self.obstacle_map_file_path):
            return

        try:
            with open(self.obstacle_map_file_path, encoding='utf-8') as map_file:
                saved_map = json.load(map_file)
            self.obstacle_map_frame = str(saved_map.get('frame_id') or 'odom')
            self.obstacles = [
                obstacle
                for obstacle in saved_map.get('obstacles', [])
                if all(key in obstacle for key in ('id', 'x', 'y'))
            ]
            if self.obstacles:
                self.next_obstacle_id = max(
                    int(obstacle['id']) for obstacle in self.obstacles
                ) + 1
            self.get_logger().info(
                'Loaded {} mapped obstacles from {}.'.format(
                    len(self.obstacles), self.obstacle_map_file_path
                )
            )
        except (OSError, ValueError, TypeError) as error:
            self.get_logger().warning(
                'Could not load obstacle map {}: {}'.format(
                    self.obstacle_map_file_path, error
                )
            )

    def save_obstacle_map(self):
        os.makedirs(os.path.dirname(self.obstacle_map_file_path), exist_ok=True)
        temporary_path = self.obstacle_map_file_path + '.tmp'
        saved_map = {
            'frame_id': self.obstacle_map_frame,
            'obstacles': self.obstacles,
        }
        with open(temporary_path, 'w', encoding='utf-8') as map_file:
            json.dump(saved_map, map_file, indent=2, sort_keys=True)
            map_file.write('\n')
        os.replace(temporary_path, self.obstacle_map_file_path)

    def record_obstacle_reading(self):
        distance = self.latest_distance
        if (
            self.obstacle_detected is not True
            or self.odom_pose is None
            or distance is None
            or not math.isfinite(distance)
            or distance <= 0.02
            or distance > self.obstacle_threshold
        ):
            if self.obstacle_detected is not True:
                self.obstacle_samples.clear()
            return

        if (
            self.obstacle_map_frame is not None
            and self.obstacle_frame_is_mismatched()
        ):
            return

        self.obstacle_samples.append(distance)
        if len(self.obstacle_samples) < self.obstacle_minimum_readings:
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_obstacle_map_update < 0.25:
            return
        self.last_obstacle_map_update = now
        filtered_distance = median(self.obstacle_samples)

        vehicle_x, vehicle_y, vehicle_yaw = self.odom_pose
        local_x = self.obstacle_sensor_forward + filtered_distance + self.obstacle_radius
        local_y = self.obstacle_sensor_lateral
        cosine = math.cos(vehicle_yaw)
        sine = math.sin(vehicle_yaw)
        obstacle_x = vehicle_x + cosine * local_x - sine * local_y
        obstacle_y = vehicle_y + sine * local_x + cosine * local_y

        nearest = None
        nearest_distance = self.obstacle_merge_radius
        for obstacle in self.obstacles:
            separation = math.hypot(
                obstacle_x - float(obstacle['x']),
                obstacle_y - float(obstacle['y']),
            )
            if separation <= nearest_distance:
                nearest = obstacle
                nearest_distance = separation

        if nearest is None:
            self.obstacles.append({
                'id': self.next_obstacle_id,
                'x': obstacle_x,
                'y': obstacle_y,
                'z': self.obstacle_ground_z + self.obstacle_height / 2.0,
                'radius': self.obstacle_radius,
                'height': self.obstacle_height,
                'observations': 1,
                'last_seen_utc': datetime.now(timezone.utc).isoformat(),
            })
            self.next_obstacle_id += 1
        else:
            observations = int(nearest.get('observations', 1))
            nearest['x'] = (
                float(nearest['x']) * observations + obstacle_x
            ) / (observations + 1)
            nearest['y'] = (
                float(nearest['y']) * observations + obstacle_y
            ) / (observations + 1)
            nearest['observations'] = observations + 1
            nearest['last_seen_utc'] = datetime.now(timezone.utc).isoformat()

        self.save_obstacle_map()
        self.publish_obstacle_map()

    def obstacle_frame_is_mismatched(self):
        if self.odom_frame_id == self.obstacle_map_frame:
            return False
        self.get_logger().warning(
            'Obstacle map frame {} does not match odometry frame {}; '
            'not adding range points.'.format(
                self.obstacle_map_frame, self.odom_frame_id
            ),
            throttle_duration_sec=5.0,
        )
        return True

    def publish_obstacle_map(self):
        marker_array = MarkerArray()
        if not self.obstacles:
            clear_marker = Marker()
            clear_marker.action = Marker.DELETEALL
            marker_array.markers.append(clear_marker)
            self.obstacle_map_pub.publish(marker_array)
            return

        for obstacle in self.obstacles:
            marker = Marker()
            marker.header.frame_id = self.obstacle_map_frame or 'odom'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'obstacle_map'
            marker.id = int(obstacle['id'])
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.pose.position.x = float(obstacle['x'])
            marker.pose.position.y = float(obstacle['y'])
            marker.pose.position.z = float(obstacle.get('z', 0.15))
            diameter = 2.0 * float(obstacle.get('radius', self.obstacle_radius))
            marker.scale.x = diameter
            marker.scale.y = diameter
            marker.scale.z = float(obstacle.get('height', self.obstacle_height))
            marker.color.r = 1.0
            marker.color.g = 0.24
            marker.color.b = 0.08
            marker.color.a = 0.82
            marker_array.markers.append(marker)

        self.obstacle_map_pub.publish(marker_array)

    def publish_vehicle_transform(self, msg):
        transform = TransformStamped()
        transform.header = msg.header
        if not transform.header.frame_id:
            transform.header.frame_id = 'odom'
        transform.child_frame_id = self.visualization_frame
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z
        transform.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

    def publish_odom_path(self, msg):
        position = msg.pose.pose.position
        point = (float(position.x), float(position.y), float(position.z))
        if not self.odom_trail:
            self.odom_trail.append(point)
        else:
            previous = self.odom_trail[-1]
            distance = math.hypot(
                point[0] - previous[0],
                point[1] - previous[1],
            )
            if distance >= 0.03:
                self.odom_trail.append(point)

        marker = Marker()
        marker.header.frame_id = msg.header.frame_id or 'odom'
        marker.header.stamp = msg.header.stamp
        marker.ns = 'odom_trail'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.01
        marker.color.r = 0.12
        marker.color.g = 0.88
        marker.color.b = 1.0
        marker.color.a = 0.95
        for x, y, z in self.odom_trail:
            trail_point = Point()
            trail_point.x = x
            trail_point.y = y
            trail_point.z = z + 0.01
            marker.points.append(trail_point)
        self.odom_trail_pub.publish(marker)

    def steering_joint_angles(self):
        angle = self.commanded_steering
        if abs(angle) < 1e-5:
            return 0.0, 0.0

        turning_radius = self.wheelbase / abs(math.tan(angle))
        inner = math.atan(
            self.wheelbase / max(turning_radius - self.track_width / 2.0, 1e-4)
        )
        outer = math.atan(
            self.wheelbase / (turning_radius + self.track_width / 2.0)
        )
        if angle > 0.0:
            return inner, outer
        return -outer, -inner

    def publish_joint_states(self, odometry, wheel_velocity):
        left_steer, right_steer = self.steering_joint_angles()
        msg = JointState()
        msg.header.stamp = odometry.header.stamp
        msg.name = [
            'viz_front_left_steer_joint',
            'viz_front_right_steer_joint',
            'viz_front_left_wheel_joint',
            'viz_front_right_wheel_joint',
            'viz_rear_left_wheel_joint',
            'viz_rear_right_wheel_joint',
        ]
        msg.position = [
            left_steer,
            right_steer,
            self.wheel_position,
            self.wheel_position,
            self.wheel_position,
            self.wheel_position,
        ]
        msg.velocity = [
            0.0,
            0.0,
            wheel_velocity,
            wheel_velocity,
            wheel_velocity,
            wheel_velocity,
        ]
        self.joint_pub.publish(msg)

    def make_text_marker(self, marker_id, text, z, color):
        marker = Marker()
        marker.header.frame_id = self.visualization_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'vehicle_telemetry'
        marker.id = marker_id
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.pose.position.z = z
        marker.scale.z = 0.045
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        marker.text = text
        return marker

    def publish_vehicle_markers(self):
        speed = 0.0
        velocity_x = 0.0
        velocity_y = 0.0
        angular_z = 0.0
        if self.latest_odometry is not None:
            twist = self.latest_odometry.twist.twist
            velocity_x = float(twist.linear.x)
            velocity_y = float(twist.linear.y)
            angular_z = float(twist.angular.z)
            speed = math.hypot(velocity_x, velocity_y)

        vehicle_text = (
            'Speed: {:.2f} m/s  Command: {:.2f} m/s\n'
            'Accel: {:+.2f} m/s^2  Steer: {:+.1f} deg\n'
            'Velocity: x {:+.2f} y {:+.2f} m/s  yaw {:+.2f} rad/s'
        ).format(
            speed,
            self.commanded_speed,
            self.acceleration,
            math.degrees(self.commanded_steering),
            velocity_x,
            velocity_y,
            angular_z,
        )
        obstacle_state = (
            'UNKNOWN'
            if self.obstacle_detected is None
            else 'DETECTED' if self.obstacle_detected else 'CLEAR'
        )
        distance_text = (
            'Obstacle: {}  range: --'.format(obstacle_state)
            if self.latest_distance is None
            else 'Obstacle: {}  range: {:.2f} m'.format(
                obstacle_state, self.latest_distance
            )
        )
        obstacle_color = (
            (1.0, 0.15, 0.12, 1.0)
            if self.obstacle_detected
            else (0.25, 0.9, 0.45, 1.0)
        )
        if self.obstacle_detected is None:
            obstacle_color = (0.95, 0.8, 0.2, 1.0)

        marker_array = MarkerArray()
        marker_array.markers = [
            self.make_text_marker(
                0, vehicle_text, 0.20, (0.95, 0.98, 1.0, 1.0)
            ),
            self.make_text_marker(
                1, distance_text, 0.32, obstacle_color
            ),
        ]
        self.vehicle_marker_pub.publish(marker_array)

    def make_path_marker(self, marker_id, name, path, color):
        marker = Marker()
        marker.header.frame_id = self.visualization_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.frame_locked = True
        marker.ns = 'planner_paths'
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD if path is not None and path.poses else Marker.DELETE
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.05 if marker_id == 2 else 0.028
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        marker.text = name
        if path is not None:
            for pose in path.poses:
                point = pose.pose.position
                converted = type(marker.pose.position)()
                converted.x = point.x
                converted.y = point.y
                converted.z = point.z + 0.012
                marker.points.append(converted)
        return marker

    def publish_planner_markers(self):
        markers = MarkerArray()
        markers.markers = [
            self.make_path_marker(
                0, 'Left lane center', self.left_path, (0.1, 0.85, 1.0, 1.0)
            ),
            self.make_path_marker(
                1, 'Right lane center', self.right_path, (1.0, 0.3, 0.85, 1.0)
            ),
            self.make_path_marker(
                2, 'Selected path', self.selected_path, (1.0, 0.85, 0.08, 1.0)
            ),
        ]
        self.planner_marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = VehicleVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
