#!/usr/bin/env python3
"""Do the camera, sensors and localization really arrive at a new program? Exit code 0 = all of them."""
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Imu, JointState
from std_msgs.msg import Float32

WANT = {'/camera/camera_info': (CameraInfo, 10), '/imu': (Imu, 35), '/joint_states': (JointState, 18),
        '/obstacle_distance': (Float32, 10), '/odometry/filtered': (Odometry, 20)}
rclpy.init()
node = rclpy.create_node('data_check')
got = {t: [] for t in WANT}
for topic, (kind, _) in WANT.items():
    node.create_subscription(kind, topic, lambda m, t=topic: got[t].append(time.monotonic()), 10)
end = time.monotonic() + 4
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.05)
bad = []
for topic, (_, least) in WANT.items():
    n = got[topic]
    rate = (len(n) - 1) / (n[-1] - n[0]) if len(n) > 2 else 0.0
    if rate < least:
        bad.append(topic)
    print('%-22s %5.1f a second %s' % (topic, rate, '' if rate >= least else '<-- MISSING' if not n else '<-- too slow'))
print('DATA ok' if not bad else 'DATA PROBLEM: ' + ', '.join(bad))
sys.exit(bool(bad))
