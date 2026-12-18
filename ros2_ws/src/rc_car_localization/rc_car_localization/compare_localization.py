"""Score localization estimates against Gazebo ground truth.

Subscribes to /ground_truth/odom (true pose, world frame) and to the estimates
/wheel/odometry, /odometry/filtered and /odom (Gazebo plugin). Each estimate starts at 0 in its
own odom frame, so the truth is expressed relative to its first pose before comparing.
Prints RMS and final position / heading error every few seconds and a table on exit
(or after `duration_s` of sim time, then it shuts down).

    ros2 run rc_car_localization compare_localization --ros-args -p use_sim_time:=true -p duration_s:=40.0
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Compare(Node):
    ESTIMATES = {'/wheel/odometry': 'wheel odometry',
                 '/odometry/filtered': 'EKF (wheel + IMU)',
                 '/odom': 'Gazebo plugin odom'}

    def __init__(self):
        super().__init__('compare_localization')
        self.declare_parameter('duration_s', 0.0)
        self.duration = float(self.get_parameter('duration_s').value)
        self.truth0 = None
        self.truth = None          # (t, x, y, yaw) relative to start
        self.dist = 0.0
        self.stats = {k: {'n': 0, 'se': 0.0, 'sy': 0.0, 'max': 0.0, 'last': None} for k in self.ESTIMATES}
        self.start_t = None
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 50)
        for topic in self.ESTIMATES:
            self.create_subscription(Odometry, topic, lambda m, t=topic: self.on_est(t, m), 50)
        self.create_timer(5.0, self.report)
        self.done = False

    def on_truth(self, m):
        p, yaw = m.pose.pose.position, yaw_of(m.pose.pose.orientation)
        if self.truth0 is None:
            self.truth0 = (p.x, p.y, yaw)
        x0, y0, th0 = self.truth0
        dx, dy = p.x - x0, p.y - y0
        rel = (math.cos(th0) * dx + math.sin(th0) * dy,
               -math.sin(th0) * dx + math.cos(th0) * dy,
               wrap(yaw - th0))
        if self.truth is not None:
            self.dist += math.hypot(rel[0] - self.truth[1], rel[1] - self.truth[2])
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.truth = (t,) + rel
        if self.start_t is None:
            self.start_t = t
        if self.duration > 0 and t - self.start_t >= self.duration and not self.done:
            self.done = True
            self.report(final=True)
            raise SystemExit

    def on_est(self, topic, m):
        if self.truth is None:
            return
        _, tx, ty, tyaw = self.truth
        p = m.pose.pose.position
        e = math.hypot(p.x - tx, p.y - ty)
        ey = abs(wrap(yaw_of(m.pose.pose.orientation) - tyaw))
        s = self.stats[topic]
        s['n'] += 1
        s['se'] += e * e
        s['sy'] += ey * ey
        s['max'] = max(s['max'], e)
        s['last'] = (e, ey)

    def report(self, final=False):
        if self.truth is None:
            self.get_logger().info('waiting for /ground_truth/odom ...')
            return
        lines = [f'{"final" if final else "so far"}: travelled {self.dist:.2f} m, '
                 f'true pose x={self.truth[1]:.2f} y={self.truth[2]:.2f} yaw={math.degrees(self.truth[3]):.1f} deg']
        lines.append(f'  {"estimate":22s} {"pos RMS":>9s} {"pos max":>9s} {"pos now":>9s} {"yaw RMS":>9s} {"yaw now":>9s}')
        for topic, name in self.ESTIMATES.items():
            s = self.stats[topic]
            if s['n'] == 0:
                lines.append(f'  {name:22s} (no messages on {topic})')
                continue
            lines.append(f'  {name:22s} {100*math.sqrt(s["se"]/s["n"]):7.1f}cm {100*s["max"]:7.1f}cm '
                         f'{100*s["last"][0]:7.1f}cm {math.degrees(math.sqrt(s["sy"]/s["n"])):7.2f}d '
                         f'{math.degrees(s["last"][1]):7.2f}d')
        self.get_logger().info('\n'.join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = Compare()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        if not node.done:
            node.report(final=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
