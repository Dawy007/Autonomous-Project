#!/usr/bin/env python3
"""
Pure Pursuit steering controller for the Leatherback vehicle.

Coordinate assumptions:
  - Incoming Path points are expressed relative to the geometric center
    of the vehicle, halfway between the front and rear axles.
  - +X is forward, +Y is left.
    - Wheelbase = 0.23 m.
    - Rear axle is 0.115 m behind the vehicle-center origin.
    - Track width = 0.18824 m.

Input:
  /lane_planning/selected_path (nav_msgs/Path)
  <odom_topic> (nav_msgs/Odometry) - measured speed, used only to adapt the
      lookahead distance. The topic name is the shared `odom_topic`
      parameter in the YAML file.

Outputs:
  /control/steering_angle (std_msgs/Float32), radians
  /control/pure_pursuit_target (geometry_msgs/PointStamped), target in
      the incoming path's vehicle-center frame
  /control/pure_pursuit_status (std_msgs/String)

This node calculates STEERING ONLY. It does not publish /ackermann_cmd
or control vehicle speed. A separate speed controller should later combine
the steering command with the commanded speed into one AckermannDriveStamped
message, avoiding competing publishers on /ackermann_cmd.
"""

import collections
import math
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Path
from geometry_msgs.msg import Point, PointStamped
from std_msgs.msg import Float32, String
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker


Point2D = Tuple[float, float]


class PurePursuit(Node):
    def __init__(self):
        super().__init__("pure_pursuit")

        # Topics
        self.declare_parameter(
            "path_topic", "/lane_planning/selected_path"
        )
        self.declare_parameter(
            "steering_topic", "/control/steering_angle"
        )
        self.declare_parameter(
            "target_topic", "/control/pure_pursuit_target"
        )
        self.declare_parameter(
            "status_topic", "/control/pure_pursuit_status"
        )
        self.declare_parameter(
            "lookahead_marker_topic", "/visualization/lookahead"
        )
        self.declare_parameter(
            "visualization_frame_id", "viz_base_link"
        )

        # Vehicle geometry and controller settings
        self.declare_parameter("wheelbase_m", 0.23)
        self.declare_parameter("rear_axle_offset_m", 0.115)
        self.declare_parameter("track_width_m", 0.18824)
        self.declare_parameter("lookahead_distance_m", 0.8)
        # Speed-adaptive lookahead:
        #   Ld = clamp(min + gain * |speed|, min, max)
        # |speed| is the MEASURED vehicle speed from odometry (slow in
        # turns -> short lookahead, fast on straights -> long lookahead).
        self.declare_parameter("adaptive_lookahead_enabled", True)
        # Shared across nodes through the "/**" section of the YAML file.
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("odom_timeout_s", 0.5)
        self.declare_parameter("lookahead_min_m", 0.5)
        self.declare_parameter("lookahead_max_m", 1.2)
        self.declare_parameter("lookahead_speed_gain_s", 0.5)
        self.declare_parameter("max_steering_angle_rad", 0.5235987756)
        self.declare_parameter("max_steering_rate_rad_s", 1.0)
        self.declare_parameter("max_control_dt_s", 0.2)
        self.declare_parameter("minimum_distance_squared_m2", 1e-9)
        self.declare_parameter("minimum_segment_length_squared_m2", 1e-12)
        self.declare_parameter("minimum_forward_distance_m", 0.0)
        self.declare_parameter("control_rate_hz", 20.0)
        self.declare_parameter("expected_frame", "base_link")
        self.declare_parameter("minimum_path_poses", 2)
        self.declare_parameter("path_timeout_s", 0.5)
        self.declare_parameter("path_hold_timeout_s", 1.0)
        # Motion compensation: the lane path describes the road where the car
        # was when the camera frame was taken. With this on, each path is
        # moved into the car's current pose (from odometry) before steering,
        # which removes the perception delay and the gap between frames.
        # path_latency_s = time from the camera frame to the path's stamp.
        self.declare_parameter("motion_compensation", False)
        self.declare_parameter("path_latency_s", 0.1)

        get = lambda name: self.get_parameter(name).value

        self.path_topic = str(get("path_topic"))
        self.steering_topic = str(get("steering_topic"))
        self.target_topic = str(get("target_topic"))
        self.status_topic = str(get("status_topic"))
        self.lookahead_marker_topic = str(get("lookahead_marker_topic"))
        self.visualization_frame_id = str(get("visualization_frame_id"))

        self.wheelbase = float(get("wheelbase_m"))
        self.rear_axle_offset = float(get("rear_axle_offset_m"))
        self.track_width = float(get("track_width_m"))
        self.lookahead_distance = float(get("lookahead_distance_m"))
        self.adaptive_lookahead = bool(get("adaptive_lookahead_enabled"))
        self.odom_topic = str(get("odom_topic"))
        self.lookahead_min = float(get("lookahead_min_m"))
        self.lookahead_max = float(get("lookahead_max_m"))
        self.lookahead_speed_gain = max(
            0.0, float(get("lookahead_speed_gain_s"))
        )
        self.odom_timeout = max(0.0, float(get("odom_timeout_s")))
        self.current_speed = 0.0
        self.last_speed_time: Optional[float] = None
        self.odom_frame_id = "odom"
        self.odom_pose: Optional[Tuple[float, float, float, float]] = None
        self.motion_compensation = bool(get("motion_compensation"))
        self.path_latency = max(0.0, float(get("path_latency_s")))
        self.pose_history = collections.deque(maxlen=300)   # (t, x, y, yaw)
        self.path_key = None
        self.path_ref_pose: Optional[Tuple[float, float, float]] = None
        self.active_lookahead = self.lookahead_distance
        self.max_steering_angle = abs(
            float(get("max_steering_angle_rad"))
        )
        self.max_steering_rate = abs(
            float(get("max_steering_rate_rad_s"))
        )
        self.max_control_dt = max(0.0, float(get("max_control_dt_s")))
        self.minimum_distance_squared = max(
            0.0, float(get("minimum_distance_squared_m2"))
        )
        self.minimum_segment_length_squared = max(
            0.0, float(get("minimum_segment_length_squared_m2"))
        )
        self.minimum_forward_distance = float(
            get("minimum_forward_distance_m")
        )
        self.expected_frame = str(get("expected_frame"))
        self.minimum_path_poses = max(
            2, int(get("minimum_path_poses"))
        )
        self.path_timeout = max(0.0, float(get("path_timeout_s")))
        self.path_hold_timeout = max(
            0.0, float(get("path_hold_timeout_s"))
        )

        if self.wheelbase <= 0.0:
            raise ValueError("wheelbase_m must be greater than zero")
        if self.track_width <= 0.0:
            raise ValueError("track_width_m must be greater than zero")
        if self.lookahead_distance <= 0.0:
            raise ValueError("lookahead_distance_m must be greater than zero")
        if self.lookahead_min <= 0.0 or self.lookahead_max < self.lookahead_min:
            raise ValueError(
                "Need 0 < lookahead_min_m <= lookahead_max_m"
            )
        if self.max_steering_angle <= 0.0:
            raise ValueError("max_steering_angle_rad must be greater than zero")
        if self.max_steering_rate <= 0.0:
            raise ValueError("max_steering_rate_rad_s must be greater than zero")

        self.path: Optional[Path] = None
        self.last_path_time: Optional[float] = None
        self.last_tracking_time: Optional[float] = None
        self.current_steering = 0.0
        self.last_control_time = self.get_clock().now()

        self.path_sub = self.create_subscription(
            Path,
            self.path_topic,
            self.path_callback,
            10,
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            qos_profile_sensor_data,
        )

        self.steering_pub = self.create_publisher(
            Float32, self.steering_topic, 10
        )
        self.target_pub = self.create_publisher(
            PointStamped, self.target_topic, 10
        )
        self.status_pub = self.create_publisher(
            String, self.status_topic, 10
        )
        self.lookahead_marker_pub = self.create_publisher(
            Marker, self.lookahead_marker_topic, 10
        )

        rate_hz = max(1.0, float(get("control_rate_hz")))
        self.timer = self.create_timer(1.0 / rate_hz, self.control_loop)

        self.get_logger().info(
            "Pure Pursuit started: "
            f"wheelbase={self.wheelbase:.3f} m, "
            f"rear axle offset={self.rear_axle_offset:.3f} m, "
            f"track width={self.track_width:.5f} m, "
            f"lookahead={self.lookahead_distance:.3f} m, "
            f"max steering={self.max_steering_angle:.4f} rad, "
            f"max steering rate={self.max_steering_rate:.3f} rad/s."
        )
        self.get_logger().info(
            f"Subscribing to {self.path_topic}; "
            f"publishing steering to {self.steering_topic}."
        )
        self.get_logger().info(
            f"Adaptive lookahead={self.adaptive_lookahead}; "
            f"speed from odometry topic {self.odom_topic}."
        )

    def path_callback(self, msg: Path):
        self.path = msg
        self.last_path_time = self.get_clock().now().nanoseconds * 1e-9
        if self.motion_compensation:
            # lane_manager republishes the same path: keep its reference pose.
            key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            if key != self.path_key:
                self.path_key = key
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                self.path_ref_pose = self.pose_at(stamp - self.path_latency)

    def pose_at(self, t: float) -> Optional[Tuple[float, float, float]]:
        """Odometry pose (x, y, yaw) at time t, interpolated from history."""
        if not self.pose_history:
            return None
        history = self.pose_history
        if t <= history[0][0]:
            return history[0][1:]
        if t >= history[-1][0]:
            return history[-1][1:]
        # Newest first: the wanted moment is only a few samples back.
        later = history[-1]
        for earlier in reversed(history):
            if earlier[0] <= t:
                (t0, x0, y0, a0), (t1, x1, y1, a1) = earlier, later
                f = (t - t0) / max(t1 - t0, 1e-9)
                da = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
                return (x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * da)
            later = earlier
        return history[0][1:]

    def compensation(self) -> Optional[Tuple[float, float, float, float]]:
        """Reference pose seen from the current pose: (x, y, cos, sin) or None."""
        if (not self.motion_compensation or self.path_ref_pose is None
                or self.odom_pose is None):
            return None
        rx, ry, ra = self.path_ref_pose
        cx, cy, _, ca = self.odom_pose
        dx, dy, c, s = rx - cx, ry - cy, math.cos(ca), math.sin(ca)
        return (dx * c + dy * s, -dx * s + dy * c,
                math.cos(ra - ca), math.sin(ra - ca))

    def odom_callback(self, msg: Odometry):
        linear = msg.twist.twist.linear
        speed = math.hypot(linear.x, linear.y)
        if not math.isfinite(speed):
            return
        self.current_speed = speed
        self.last_speed_time = self.get_clock().now().nanoseconds * 1e-9

        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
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
        self.odom_frame_id = msg.header.frame_id or "odom"
        self.odom_pose = (
            float(position.x),
            float(position.y),
            float(position.z),
            yaw,
        )
        if self.motion_compensation:
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if t <= 0.0:
                t = self.last_speed_time
            self.pose_history.append((t, float(position.x), float(position.y), yaw))

    def update_lookahead(self):
        """Set the lookahead distance from the measured (odometry) speed."""
        if not self.adaptive_lookahead:
            self.active_lookahead = self.lookahead_distance
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        speed_fresh = (
            self.last_speed_time is not None
            and (now - self.last_speed_time) <= self.odom_timeout
        )
        # Without fresh odometry fall back to the shortest (safest) value.
        speed = self.current_speed if speed_fresh else 0.0

        self.active_lookahead = max(
            self.lookahead_min,
            min(
                self.lookahead_max,
                self.lookahead_min + self.lookahead_speed_gain * speed,
            ),
        )

    def path_is_fresh(self) -> bool:
        if self.path is None or self.last_path_time is None:
            return False
        now = self.get_clock().now().nanoseconds * 1e-9
        return (now - self.last_path_time) <= self.path_timeout

    def get_rear_axle_path_points(self) -> List[Point2D]:
        """Convert center-origin path points to rear-axle coordinates.

        The rear-axle origin is (-rear_axle_offset, 0) in center coordinates.
        Therefore a target point transforms to rear-axle coordinates as:
            x_rear = x_center + rear_axle_offset
            y_rear = y_center
        """
        points: List[Point2D] = []

        if self.path is None:
            return points

        move = self.compensation()            # same for every point of the path
        for pose_stamped in self.path.poses:
            x_center = float(pose_stamped.pose.position.x)
            y_center = float(pose_stamped.pose.position.y)

            if not math.isfinite(x_center) or not math.isfinite(y_center):
                continue
            if move is not None:
                mx, my, mc, ms = move
                x_center, y_center = (mx + x_center * mc - y_center * ms,
                                      my + x_center * ms + y_center * mc)

            x_rear = x_center + self.rear_axle_offset
            y_rear = y_center

            # Pure Pursuit needs points in front of the rear axle.
            if x_rear > self.minimum_forward_distance:
                points.append((x_rear, y_rear))

        return points

    def circle_segment_intersection(
        self,
        p0: Point2D,
        p1: Point2D,
        radius: float,
    ) -> Optional[Point2D]:
        """Return the first segment/circle intersection, if one exists."""
        x0, y0 = p0
        x1, y1 = p1

        dx = x1 - x0
        dy = y1 - y0

        a = dx * dx + dy * dy
        if a <= self.minimum_segment_length_squared:
            return None

        b = 2.0 * (x0 * dx + y0 * dy)
        c = x0 * x0 + y0 * y0 - radius * radius

        discriminant = b * b - 4.0 * a * c
        if discriminant < 0.0:
            return None

        sqrt_discriminant = math.sqrt(max(0.0, discriminant))
        roots = (
            (-b - sqrt_discriminant) / (2.0 * a),
            (-b + sqrt_discriminant) / (2.0 * a),
        )

        valid_roots = [t for t in roots if 0.0 <= t <= 1.0]
        if not valid_roots:
            return None

        t = min(valid_roots)
        return (x0 + t * dx, y0 + t * dy)

    def find_lookahead_target(
        self,
        points: List[Point2D],
    ) -> Optional[Point2D]:
        """Find the first path point where it intersects the lookahead circle."""
        if len(points) < 2:
            return None

        # The path is expected to be ordered from near to far by the
        # Path Converter and Lane Manager.
        for p0, p1 in zip(points, points[1:]):
            target = self.circle_segment_intersection(
                p0,
                p1,
                self.active_lookahead,
            )
            if (
                target is not None
                and target[0] > self.minimum_forward_distance
            ):
                return target

        # If the path does not reach the lookahead circle, use its farthest
        # forward point. This is preferable to inventing a target.
        forward_points = [
            point
            for point in points
            if point[0] > self.minimum_forward_distance
        ]
        if not forward_points:
            return None

        return max(forward_points, key=lambda point: point[0])

    def calculate_steering(self, target: Point2D) -> float:
        """Pure Pursuit curvature and steering from rear-axle coordinates."""
        x_target, y_target = target
        distance_squared = x_target * x_target + y_target * y_target

        if distance_squared <= self.minimum_distance_squared:
            return 0.0

        curvature = 2.0 * y_target / distance_squared
        steering = math.atan(self.wheelbase * curvature)

        return max(
            -self.max_steering_angle,
            min(self.max_steering_angle, steering),
        )

    def rate_limit_steering(self, requested_steering: float) -> float:
        now = self.get_clock().now()
        dt = (now - self.last_control_time).nanoseconds * 1e-9
        self.last_control_time = now

        # Protect against clock jumps or unusually long scheduling gaps.
        dt = max(0.0, min(dt, self.max_control_dt))
        max_step = self.max_steering_rate * dt

        difference = requested_steering - self.current_steering
        difference = max(-max_step, min(max_step, difference))

        self.current_steering += difference
        self.current_steering = max(
            -self.max_steering_angle,
            min(self.max_steering_angle, self.current_steering),
        )
        return self.current_steering

    def publish_status(self, value: str):
        msg = String()
        msg.data = value
        self.status_pub.publish(msg)

    def publish_steering(self, requested_steering: float):
        steering = self.rate_limit_steering(requested_steering)

        msg = Float32()
        msg.data = float(steering)
        self.steering_pub.publish(msg)

    def handle_invalid_path(self, status: str):
        now = self.get_clock().now().nanoseconds * 1e-9
        can_hold_last_command = (
            self.last_tracking_time is not None
            and now - self.last_tracking_time <= self.path_hold_timeout
        )
        if can_hold_last_command:
            self.publish_steering(self.current_steering)
            self.publish_status("TRACKING")
            return

        self.publish_steering(0.0)
        self.publish_status(status)

    def publish_target(self, target: Point2D):
        """Publish target in the original center-origin path frame for RViz."""
        msg = PointStamped()

        if self.path is not None:
            msg.header = self.path.header
        else:
            msg.header.frame_id = self.expected_frame

        # Convert target back from rear-axle coordinates to center coordinates.
        msg.point.x = target[0] - self.rear_axle_offset
        msg.point.y = target[1]
        msg.point.z = 0.0

        self.target_pub.publish(msg)

    def publish_lookahead_circle(self):
        # Only RViz uses it: skip 97 points at 20 Hz when nobody is watching.
        if self.lookahead_marker_pub.get_subscription_count() == 0:
            return
        marker = Marker()
        marker.header.frame_id = (
            self.odom_frame_id
            if self.odom_pose is not None
            else self.visualization_frame_id
        )
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.frame_locked = self.odom_pose is None
        marker.ns = "pure_pursuit"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.035
        marker.color.r = 1.0
        marker.color.g = 0.62
        marker.color.b = 0.05
        marker.color.a = 1.0

        if self.odom_pose is None:
            base_x = 0.0
            base_y = 0.0
            base_z = 0.0
            base_yaw = 0.0
        else:
            base_x, base_y, base_z, base_yaw = self.odom_pose

        yaw_cosine = math.cos(base_yaw)
        yaw_sine = math.sin(base_yaw)

        segments = 96
        for index in range(segments + 1):
            angle = 2.0 * math.pi * index / segments
            local_x = (
                -self.rear_axle_offset
                + self.active_lookahead * math.cos(angle)
            )
            local_y = self.active_lookahead * math.sin(angle)
            point = Point()
            point.x = base_x + yaw_cosine * local_x - yaw_sine * local_y
            point.y = base_y + yaw_sine * local_x + yaw_cosine * local_y
            point.z = base_z + 0.025
            marker.points.append(point)

        self.lookahead_marker_pub.publish(marker)

    def control_loop(self):
        self.update_lookahead()
        self.publish_lookahead_circle()

        if not self.path_is_fresh():
            self.handle_invalid_path("NO_FRESH_PATH")
            return

        if self.path.header.frame_id != self.expected_frame:
            self.handle_invalid_path(
                f"INVALID_FRAME:{self.path.header.frame_id}"
            )
            return

        if len(self.path.poses) < self.minimum_path_poses:
            self.handle_invalid_path("EMPTY_OR_TOO_SHORT_PATH")
            return

        points = self.get_rear_axle_path_points()
        if len(points) < self.minimum_path_poses:
            self.handle_invalid_path("NO_VALID_FORWARD_POINTS")
            return

        target = self.find_lookahead_target(points)
        if target is None:
            self.handle_invalid_path("NO_LOOKAHEAD_TARGET")
            return

        requested_steering = self.calculate_steering(target)
        self.last_tracking_time = self.get_clock().now().nanoseconds * 1e-9
        self.publish_steering(requested_steering)
        self.publish_target(target)
        self.publish_status("TRACKING")


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuit()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Request zero steering before shutting down. The speed controller
        # remains responsible for stopping the vehicle when the path is invalid.
        node.publish_steering(0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()