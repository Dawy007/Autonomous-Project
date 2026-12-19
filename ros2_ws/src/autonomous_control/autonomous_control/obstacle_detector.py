#!/usr/bin/env python3
"""Obstacle detector for the Leatherback autonomous vehicle.

Publishes /obstacle_detected only after receiving a valid distance measurement.
If measurements stop, it deliberately stops publishing so Lane Manager can
detect stale sensor data and enter EMERGENCY_STOP instead of interpreting
startup/no-data as a real obstacle and initiating a lane change.
"""

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__("obstacle_detector")

        self.declare_parameter("obstacle_threshold", 1.5)
        self.declare_parameter("sensor_timeout", 0.5)
        self.declare_parameter("distance_topic", "/obstacle_distance")
        self.declare_parameter("obstacle_topic", "/obstacle_detected")
        self.declare_parameter("check_period_s", 0.02)
        self.declare_parameter("no_return_distance_m", 0.02)
        # Readings in a row below the threshold before an obstacle is reported
        # (1 = every single reading counts, the previous behaviour). A real
        # ultrasonic sensor gives occasional short false echoes.
        self.declare_parameter("confirm_readings", 1)
        self.confirm_readings = max(
            1, int(self.get_parameter("confirm_readings").value)
        )
        self.below_count = 0
        # Approach filter (0 = off): an obstacle ahead in the lane is first
        # seen near the threshold and then gets closer. Accept a detection
        # only if it starts within approach_window_m below the threshold, and
        # keep it until no reading below the threshold for approach_hold_s.
        # Objects that appear suddenly much closer (a box beside the car seen
        # by the wide ultrasonic cone, people's legs) are ignored.
        self.declare_parameter("approach_window_m", 0.0)
        self.declare_parameter("approach_hold_s", 1.5)
        self.approach_window = float(
            self.get_parameter("approach_window_m").value
        )
        self.approach_hold = float(self.get_parameter("approach_hold_s").value)
        self.tracking = False
        self.last_below_time = None
        self.no_return_distance = float(
            self.get_parameter("no_return_distance_m").value
        )

        self.obstacle_threshold = float(
            self.get_parameter("obstacle_threshold").value
        )
        self.sensor_timeout = float(self.get_parameter("sensor_timeout").value)
        self.distance_topic = str(self.get_parameter("distance_topic").value)
        self.obstacle_topic = str(self.get_parameter("obstacle_topic").value)
        self.check_period = max(
            0.01, float(self.get_parameter("check_period_s").value)
        )

        self.last_sensor_time = None
        self.has_valid_measurement = False
        self.last_published_state = None
        self.timeout_reported = False

        self.distance_sub = self.create_subscription(
            Float32, self.distance_topic, self.distance_callback, 10
        )
        self.obstacle_pub = self.create_publisher(
            Bool, self.obstacle_topic, 10
        )
        self.timer = self.create_timer(
            self.check_period, self.check_sensor_timeout
        )

        self.get_logger().info(
            f"Obstacle Detector started: threshold={self.obstacle_threshold:.2f} m, "
            f"sensor timeout={self.sensor_timeout:.2f} s. "
            "Waiting for the first valid sensor measurement."
        )

    def publish_state(self, detected: bool):
        msg = Bool()
        msg.data = bool(detected)
        self.obstacle_pub.publish(msg)

        if detected != self.last_published_state:
            if detected:
                self.get_logger().warning("OBSTACLE DETECTED.")
            else:
                self.get_logger().info("Obstacle cleared; path is clear.")
            self.last_published_state = detected

    def distance_callback(self, msg: Float32):
        distance = float(msg.data)

        # +inf means "nothing in range" for most range sensors: that is a
        # valid reading and the road is clear (do not drop it as stale).
        if math.isinf(distance) and distance > 0.0:
            distance = float("inf")
        # A reading of ~0 is almost always "no return", not an obstacle
        # touching the sensor.
        elif math.isfinite(distance) and 0.0 <= distance <= self.no_return_distance:
            self.get_logger().warning(
                f"Distance {distance:.3f} m treated as 'no return' (clear).",
                throttle_duration_sec=2.0,
            )
            distance = float("inf")

        if math.isnan(distance) or distance < 0.0 or (
            math.isinf(distance) and distance < 0.0
        ):
            self.get_logger().warning(
                f"Ignoring invalid obstacle distance: {distance}"
            )
            return

        self.last_sensor_time = self.get_clock().now()
        self.has_valid_measurement = True
        self.timeout_reported = False

        below = distance <= self.obstacle_threshold
        if self.approach_window > 0.0:
            below = self.approach_filter(distance, below)
        self.below_count = self.below_count + 1 if below else 0
        detected = self.below_count >= self.confirm_readings
        if below and not detected:
            self.get_logger().info(
                f"Reading {distance:.3f} m below the threshold "
                f"({self.below_count}/{self.confirm_readings}).",
                throttle_duration_sec=0.5,
            )
        if detected:
            self.get_logger().info(
                f"Obstacle at {distance:.3f} m "
                f"(threshold {self.obstacle_threshold:.2f} m).",
                throttle_duration_sec=1.0,
            )
        self.publish_state(detected)

        self.get_logger().debug(
            f"Distance={distance:.3f} m, obstacle={detected}"
        )

    def approach_filter(self, distance: float, below: bool) -> bool:
        now = self.get_clock().now().nanoseconds * 1e-9
        if below:
            if not self.tracking:
                if distance < self.obstacle_threshold - self.approach_window:
                    self.get_logger().info(
                        f"Ignored {distance:.3f} m: appeared inside the "
                        "approach window (side object or person).",
                        throttle_duration_sec=0.5,
                    )
                    return False
                self.tracking = True
            self.last_below_time = now
            return True
        # Reading above the threshold / no echo: keep a tracked obstacle for
        # approach_hold_s (the echo from a box comes and goes).
        if self.tracking and self.last_below_time is not None \
                and now - self.last_below_time <= self.approach_hold:
            return True
        self.tracking = False
        return False

    def check_sensor_timeout(self):
        # Do not manufacture an obstacle at startup. No Bool is published
        # until a real, valid sensor sample arrives.
        if not self.has_valid_measurement or self.last_sensor_time is None:
            return

        elapsed = (
            self.get_clock().now() - self.last_sensor_time
        ).nanoseconds / 1e9

        if elapsed > self.sensor_timeout and not self.timeout_reported:
            self.get_logger().error(
                f"Obstacle sensor timeout ({elapsed:.2f} s). "
                "Stopping Bool publications; Lane Manager should detect "
                "stale obstacle data and enter EMERGENCY_STOP."
            )
            self.timeout_reported = True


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


if __name__ == "__main__":
    main()