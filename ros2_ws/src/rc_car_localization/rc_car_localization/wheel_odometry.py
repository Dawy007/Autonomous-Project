"""Wheel-encoder odometry for the Ackermann RC car (bicycle model).

Inputs:  /joint_states  rear wheel velocities (rad/s) and front steering angles (rad).
         In simulation they come from Gazebo; on the car the encoder/servo driver node
         publishes the same message (encoder counts -> wheel angle and rate, 374 counts/rev).
Output:  /wheel/odometry (nav_msgs/Odometry, odom -> base_footprint): pose by dead reckoning,
         twist = forward speed and yaw rate, with covariances for the EKF.

    v     = r * (w_rear_left + w_rear_right) / 2          r = 0.0325 m
    delta = equivalent bicycle steering angle:  cot(delta) = (cot(dL) + cot(dR)) / 2
    yaw_rate = v * tan(delta) / L                          L = 0.230 m
"""
import math

import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState


def yaw_to_quaternion(yaw):
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        p = self.declare_parameter
        p('wheel_radius_m', 0.0325)
        p('wheelbase_m', 0.230)
        p('left_wheel_joint', 'rear_left_wheel_joint')
        p('right_wheel_joint', 'rear_right_wheel_joint')
        p('left_steer_joint', 'front_left_steer_joint')
        p('right_steer_joint', 'front_right_steer_joint')
        p('wheel_velocity_sign', 1.0)     # -1 if the wheel joint axes make forward motion negative
        p('steering_bias_deg', 0.0)       # experiment: a mis-trimmed servo the IMU must correct
        p('odom_frame', 'odom')
        p('base_frame', 'base_footprint')
        p('speed_variance', 0.0025)       # (0.05 m/s)^2
        p('yaw_rate_variance', 0.01)      # (0.1 rad/s)^2: steering geometry is the weak part
        g = lambda n: self.get_parameter(n).value
        self.r, self.L = float(g('wheel_radius_m')), float(g('wheelbase_m'))
        self.jl, self.jr = g('left_wheel_joint'), g('right_wheel_joint')
        self.sl, self.sr = g('left_steer_joint'), g('right_steer_joint')
        self.wsign = float(g('wheel_velocity_sign'))
        self.bias = math.radians(float(g('steering_bias_deg')))
        self.odom_frame, self.base_frame = g('odom_frame'), g('base_frame')
        self.var_v, self.var_w = float(g('speed_variance')), float(g('yaw_rate_variance'))
        self.x = self.y = self.yaw = 0.0
        self.last_t = None
        self.pub = self.create_publisher(Odometry, '/wheel/odometry', 20)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)
        self.get_logger().info(
            f'wheel odometry: r={self.r} m, L={self.L} m, steering bias {math.degrees(self.bias):.1f} deg')

    @staticmethod
    def equivalent_steer(dl, dr):
        """Bicycle-model angle from the two Ackermann wheel angles (cot average)."""
        if abs(dl) < 1e-4 or abs(dr) < 1e-4 or dl * dr < 0:
            return 0.5 * (dl + dr)
        return math.atan(1.0 / (0.5 * (1.0 / math.tan(dl) + 1.0 / math.tan(dr))))

    def on_joints(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if not all(k in idx for k in (self.jl, self.jr, self.sl, self.sr)) or not msg.velocity:
            return
        wl, wr = msg.velocity[idx[self.jl]], msg.velocity[idx[self.jr]]
        dl, dr = msg.position[idx[self.sl]], msg.position[idx[self.sr]]
        v = self.wsign * self.r * 0.5 * (wl + wr)
        delta = self.equivalent_steer(dl, dr) + self.bias
        w = v * math.tan(delta) / self.L

        t = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.last_t is not None:
            dt = t - self.last_t
            if 0.0 < dt < 0.5:
                mid = self.yaw + 0.5 * w * dt              # midpoint integration
                self.x += v * math.cos(mid) * dt
                self.y += v * math.sin(mid) * dt
                self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))
        self.last_t = t

        o = Odometry()
        o.header.stamp = msg.header.stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation = yaw_to_quaternion(self.yaw)
        o.twist.twist.linear.x = v
        o.twist.twist.angular.z = w
        cov = [0.0] * 36
        cov[0] = self.var_v           # vx
        cov[7] = 1e-4                 # vy: Ackermann car does not slide sideways
        cov[35] = self.var_w          # yaw rate
        o.twist.covariance = cov
        pc = [0.0] * 36
        pc[0] = pc[7] = 0.01
        pc[35] = 0.05
        o.pose.covariance = pc
        self.pub.publish(o)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
