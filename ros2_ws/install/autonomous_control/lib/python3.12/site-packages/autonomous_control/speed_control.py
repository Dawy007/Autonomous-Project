#!/usr/bin/env python3
"""
Speed controller and Ackermann command publisher for the Leatherback.

This node is the ONLY autonomous publisher to /ackermann_cmd.

Inputs:
  /control/steering_angle       (std_msgs/Float32) - from Pure Pursuit
  /control/pure_pursuit_status  (std_msgs/String)  - from Pure Pursuit
  /lane_planning/behavior_state (std_msgs/String)  - from Lane Manager
  <odom_topic>                  (nav_msgs/Odometry) - vehicle odometry from
                                Isaac Sim. The topic name is the shared
                                `odom_topic` parameter in the YAML file.

Output:
  /ackermann_cmd                (ackermann_msgs/AckermannDriveStamped)

Speed control:
  1. A target speed is chosen from the steering demand (slower in turns,
     slower during lane changes).
  2. The target is ramped with separate acceleration / deceleration limits
     to give a smooth speed setpoint.
  3. The MEASURED speed from odometry closes the loop: a PI correction is
     added to the setpoint so the car actually reaches the setpoint
     (battery, friction, slopes, wheel slip ...).

The controller reduces speed as steering demand increases and stops if:
  - Pure Pursuit is not reporting TRACKING,
  - steering data becomes stale,
  - odometry becomes stale (only when odom_required is true),
  - Lane Manager reports EMERGENCY_STOP.

During CHANGE_TO_LEFT / CHANGE_TO_RIGHT it continues moving at a reduced
lane-change speed. An obstacle Boolean is deliberately not used as an
immediate stop input: in this architecture the Lane Manager uses obstacle
detection to initiate a lane change. The Lane Manager's EMERGENCY_STOP state
is the stop command.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Float32, String
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped


class SpeedController(Node):
    def __init__(self):
        super().__init__("speed_controller")

        # Topic parameters
        self.declare_parameter(
            "steering_topic", Parameter.Type.STRING
        )
        self.declare_parameter(
            "pure_pursuit_status_topic",
            Parameter.Type.STRING,
        )
        self.declare_parameter(
            "lane_manager_state_topic",
            Parameter.Type.STRING,
        )
        self.declare_parameter("ackermann_topic", Parameter.Type.STRING)
        # Shared across nodes through the "/**" section of the YAML file.
        self.declare_parameter("odom_topic", "/odom")

        # Odometry feedback parameters (all have safe defaults)
        self.declare_parameter("odom_required", True)
        self.declare_parameter("odom_timeout_s", 0.5)
        # "forward"   -> twist.linear.x (signed, body frame)
        # "magnitude" -> sqrt(linear.x^2 + linear.y^2)
        self.declare_parameter("odom_speed_mode", "forward")
        self.declare_parameter("speed_kp", 0.5)
        self.declare_parameter("speed_ki", 0.3)
        self.declare_parameter("speed_integral_limit_mps", 0.3)
        # Extra command the feedback may add above max_speed_mps so the car
        # can still reach the setpoint when it runs slower than commanded.
        self.declare_parameter("speed_command_headroom_mps", 0.2)

        # Speed profile parameters
        self.declare_parameter("max_speed_mps", Parameter.Type.DOUBLE)
        self.declare_parameter("min_turn_speed_mps", Parameter.Type.DOUBLE)
        self.declare_parameter("lane_change_speed_mps", Parameter.Type.DOUBLE)
        self.declare_parameter(
            "max_steering_angle_rad", Parameter.Type.DOUBLE
        )
        self.declare_parameter(
            "steering_slowdown_gain", Parameter.Type.DOUBLE
        )
        self.declare_parameter("control_rate_hz", Parameter.Type.DOUBLE)
        self.declare_parameter("steering_timeout_s", Parameter.Type.DOUBLE)
        self.declare_parameter("status_timeout_s", Parameter.Type.DOUBLE)
        self.declare_parameter("state_timeout_s", Parameter.Type.DOUBLE)
        # Speeding up and slowing down use different rates.
        self.declare_parameter(
            "acceleration_rate_mps2", Parameter.Type.DOUBLE
        )
        self.declare_parameter(
            "deceleration_rate_mps2", Parameter.Type.DOUBLE
        )
        self.declare_parameter(
            "steering_ramp_rate_rad_s", Parameter.Type.DOUBLE
        )

        get = lambda name: self.get_parameter(name).value

        self.steering_topic = str(get("steering_topic"))
        self.pp_status_topic = str(get("pure_pursuit_status_topic"))
        self.lane_state_topic = str(get("lane_manager_state_topic"))
        self.ackermann_topic = str(get("ackermann_topic"))
        self.odom_topic = str(get("odom_topic"))

        self.odom_required = bool(get("odom_required"))
        self.odom_timeout = float(get("odom_timeout_s"))
        self.odom_speed_mode = str(get("odom_speed_mode")).strip().lower()
        self.speed_kp = max(0.0, float(get("speed_kp")))
        self.speed_ki = max(0.0, float(get("speed_ki")))
        self.speed_integral_limit = max(
            0.0, float(get("speed_integral_limit_mps"))
        )
        self.speed_command_headroom = max(
            0.0, float(get("speed_command_headroom_mps"))
        )

        self.max_speed = float(get("max_speed_mps"))
        self.min_turn_speed = float(get("min_turn_speed_mps"))
        self.lane_change_speed = float(get("lane_change_speed_mps"))
        self.max_steering_angle = abs(
            float(get("max_steering_angle_rad"))
        )
        self.steering_slowdown_gain = max(
            0.0, float(get("steering_slowdown_gain"))
        )

        self.steering_timeout = float(get("steering_timeout_s"))
        self.status_timeout = float(get("status_timeout_s"))
        self.state_timeout = float(get("state_timeout_s"))
        self.acceleration_rate = float(get("acceleration_rate_mps2"))
        self.deceleration_rate = float(get("deceleration_rate_mps2"))
        self.steering_ramp_rate = float(get("steering_ramp_rate_rad_s"))

        if self.max_speed < 0.0:
            raise ValueError("max_speed_mps cannot be negative")
        if self.min_turn_speed < 0.0:
            raise ValueError("min_turn_speed_mps cannot be negative")
        if self.lane_change_speed < 0.0:
            raise ValueError("lane_change_speed_mps cannot be negative")
        if self.max_steering_angle <= 0.0:
            raise ValueError("max_steering_angle_rad must be positive")
        if self.acceleration_rate <= 0.0:
            raise ValueError("acceleration_rate_mps2 must be positive")
        if self.deceleration_rate <= 0.0:
            raise ValueError("deceleration_rate_mps2 must be positive")
        if self.steering_ramp_rate <= 0.0:
            raise ValueError("steering_ramp_rate_rad_s must be positive")
        if self.odom_speed_mode not in ("forward", "magnitude"):
            raise ValueError(
                "odom_speed_mode must be 'forward' or 'magnitude'"
            )

        self.steering_angle = 0.0
        self.last_steering_time = None

        self.pp_status = ""
        self.last_pp_status_time = None

        self.lane_state = ""
        self.last_lane_state_time = None

        # Measured vehicle speed from odometry.
        self.measured_speed = 0.0
        self.last_odom_time = None
        self.odom_was_fresh = False

        # current_speed is the ramped speed SETPOINT (before PI feedback).
        self.current_speed = 0.0
        self.speed_integral = 0.0
        self.current_steering = 0.0
        self.last_update_time = self.get_clock().now()

        self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Float32,
            self.steering_topic,
            self.steering_callback,
            10,
        )
        self.create_subscription(
            String,
            self.pp_status_topic,
            self.pp_status_callback,
            10,
        )
        self.create_subscription(
            String,
            self.lane_state_topic,
            self.lane_state_callback,
            10,
        )

        self.ackermann_pub = self.create_publisher(
            AckermannDriveStamped,
            self.ackermann_topic,
            10,
        )

        rate_hz = max(1.0, float(get("control_rate_hz")))
        self.timer = self.create_timer(1.0 / rate_hz, self.control_loop)

        self.get_logger().info(
            "Speed Controller started. "
            f"Max speed={self.max_speed:.2f} m/s, "
            f"turn minimum={self.min_turn_speed:.2f} m/s, "
            f"lane-change speed={self.lane_change_speed:.2f} m/s."
        )
        self.get_logger().info(
            f"Subscribing to {self.steering_topic}, "
            f"{self.pp_status_topic}, {self.lane_state_topic}; "
            f"publishing to {self.ackermann_topic}."
        )
        self.get_logger().info(
            f"Speed feedback from odometry topic {self.odom_topic} "
            f"(mode={self.odom_speed_mode}, required={self.odom_required}, "
            f"Kp={self.speed_kp:.2f}, Ki={self.speed_ki:.2f})."
        )

    def now_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_callback(self, msg: Odometry):
        linear = msg.twist.twist.linear

        if self.odom_speed_mode == "magnitude":
            speed = math.hypot(linear.x, linear.y)
        else:
            speed = float(linear.x)

        if not math.isfinite(speed):
            self.get_logger().warning(
                "Ignoring non-finite speed in odometry.",
                throttle_duration_sec=2.0,
            )
            return

        self.measured_speed = speed
        self.last_odom_time = self.now_seconds()

    def steering_callback(self, msg: Float32):
        value = float(msg.data)
        if not math.isfinite(value):
            self.get_logger().warning("Ignoring non-finite steering command.")
            return

        self.steering_angle = max(
            -self.max_steering_angle,
            min(self.max_steering_angle, value),
        )
        self.last_steering_time = self.now_seconds()

    def pp_status_callback(self, msg: String):
        self.pp_status = msg.data.strip()
        self.last_pp_status_time = self.now_seconds()

    def lane_state_callback(self, msg: String):
        self.lane_state = msg.data.strip().upper()
        self.last_lane_state_time = self.now_seconds()

    @staticmethod
    def is_fresh(last_time, timeout, now):
        return last_time is not None and (now - last_time) <= timeout

    def calculate_target_speed(self, now):
        steering_fresh = self.is_fresh(
            self.last_steering_time, self.steering_timeout, now
        )
        status_fresh = self.is_fresh(
            self.last_pp_status_time, self.status_timeout, now
        )
        state_fresh = self.is_fresh(
            self.last_lane_state_time, self.state_timeout, now
        )

        # Fail safe: do not drive without fresh steering and controller status.
        if not steering_fresh:
            return 0.0, "STOP_STALE_STEERING"

        if not status_fresh or self.pp_status != "TRACKING":
            return 0.0, "STOP_PURE_PURSUIT_NOT_TRACKING"

        # The Lane Manager must be alive. Otherwise the vehicle cannot rely
        # on its obstacle/lane-change decisions.
        if not state_fresh:
            return 0.0, "STOP_STALE_LANE_MANAGER"

        if "EMERGENCY_STOP" in self.lane_state:
            return 0.0, "EMERGENCY_STOP"

        # Closed-loop speed control needs a live odometry stream. With
        # odom_required=false the controller falls back to open loop.
        odom_fresh = self.is_fresh(
            self.last_odom_time, self.odom_timeout, now
        )
        if self.odom_required and not odom_fresh:
            return 0.0, "STOP_STALE_ODOM"

        # Base speed is reduced smoothly with steering demand.
        steering_ratio = min(
            1.0,
            abs(self.steering_angle) / self.max_steering_angle,
        )
        turn_factor = 1.0 - self.steering_slowdown_gain * steering_ratio
        turn_factor = max(0.0, min(1.0, turn_factor))

        target_speed = self.max_speed * turn_factor

        # Keep a nonzero minimum speed while tracking, except when max_speed
        # itself is configured to zero.
        if self.max_speed > 0.0:
            target_speed = max(
                min(self.min_turn_speed, self.max_speed),
                target_speed,
            )

        # Slow down during either direction of lane change.
        if (
            "CHANGE_TO_LEFT" in self.lane_state
            or "CHANGE_TO_RIGHT" in self.lane_state
        ):
            target_speed = min(target_speed, self.lane_change_speed)
            reason = "LANE_CHANGE"
        else:
            reason = "TRACKING"

        return target_speed, reason

    def approach(self, current, target, max_delta):
        difference = target - current
        return current + max(-max_delta, min(max_delta, difference))

    def approach_speed(self, current, target, dt):
        """Ramp speed with separate acceleration and deceleration limits."""
        if target > current:
            max_delta = self.acceleration_rate * dt
        else:
            max_delta = self.deceleration_rate * dt
        return self.approach(current, target, max_delta)

    def apply_speed_feedback(self, setpoint, now, dt):
        """PI correction of the speed setpoint using measured odometry speed.

        command = setpoint + Kp * error + integral,   error = setpoint - v
        The integral is clamped (anti-windup) and cleared near standstill.
        The result is limited to 0 .. max_speed + headroom (no reverse).
        """
        odom_fresh = self.is_fresh(
            self.last_odom_time, self.odom_timeout, now
        )

        if odom_fresh != self.odom_was_fresh:
            self.odom_was_fresh = odom_fresh
            if odom_fresh:
                self.get_logger().info(
                    f"Odometry received on {self.odom_topic}; "
                    "closed-loop speed control active."
                )
            else:
                self.get_logger().warning(
                    f"Odometry on {self.odom_topic} is missing or stale."
                )

        if not odom_fresh:
            # Only reachable when odom_required is false (open loop).
            self.speed_integral = 0.0
            return setpoint

        error = setpoint - self.measured_speed

        if setpoint < 0.01:
            self.speed_integral = 0.0
        else:
            self.speed_integral += self.speed_ki * error * dt
            self.speed_integral = max(
                -self.speed_integral_limit,
                min(self.speed_integral_limit, self.speed_integral),
            )

        command = setpoint + self.speed_kp * error + self.speed_integral
        upper = self.max_speed + self.speed_command_headroom
        return max(0.0, min(upper, command))

    def publish_command(self, speed, steering):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering)
        self.ackermann_pub.publish(msg)

    def control_loop(self):
        now = self.now_seconds()

        now_ros = self.get_clock().now()
        dt = (now_ros - self.last_update_time).nanoseconds * 1e-9
        self.last_update_time = now_ros
        dt = max(0.0, min(dt, 0.2))

        target_speed, reason = self.calculate_target_speed(now)

        # Ramp speed changes to avoid abrupt acceleration/deceleration.
        # A safety stop bypasses the ramp and commands zero speed immediately.
        if reason.startswith("STOP") or reason == "EMERGENCY_STOP":
            if reason == "STOP_STALE_ODOM":
                self.get_logger().warning(
                    f"Stopped: no odometry on {self.odom_topic} "
                    f"for more than {self.odom_timeout:.2f} s. Check the "
                    "odom_topic setting, or set odom_required: false.",
                    throttle_duration_sec=2.0,
                )
            else:
                self.get_logger().warning(
                    f"Stopped: {reason}", throttle_duration_sec=2.0
                )
            self.current_speed = 0.0
            self.speed_integral = 0.0
            self.current_steering = 0.0
            self.publish_command(0.0, 0.0)
            return

        self.current_speed = self.approach_speed(
            self.current_speed,
            target_speed,
            dt,
        )
        self.current_steering = self.approach(
            self.current_steering,
            self.steering_angle,
            self.steering_ramp_rate * dt,
        )

        command_speed = self.apply_speed_feedback(
            self.current_speed,
            now,
            dt,
        )

        self.publish_command(
            command_speed,
            self.current_steering,
        )

    def publish_shutdown_stop(self):
        self.current_speed = 0.0
        self.speed_integral = 0.0
        self.current_steering = 0.0
        for _ in range(3):
            self.publish_command(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = SpeedController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_shutdown_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()