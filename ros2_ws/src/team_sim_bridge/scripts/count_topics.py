"""Count messages on the topics the autonomy RViz view uses (15 s of wall time)."""
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from visualization_msgs.msg import MarkerArray

TOPICS = {'/odometry/filtered': Odometry, '/ground_truth/odom': Odometry, '/visualization/overlay': MarkerArray,
          '/lane_perception/debug_image': Image, '/lane_planning/left_path': Path, '/lane_planning/right_path': Path,
          '/lane_planning/selected_path': Path, '/control/pure_pursuit_target': PointStamped}
rclpy.init()
n = rclpy.create_node('count_topics')
count = {t: 0 for t in TOPICS}
text = {}
for t, typ in TOPICS.items():
    def cb(m, t=t):
        count[t] += 1
        if t == '/visualization/overlay':
            text['s'] = [mk.text for mk in m.markers if mk.text]
    n.create_subscription(typ, t, cb, qos_profile_sensor_data)
end = time.time() + 15
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
for t, c in count.items():
    print(f'{t:34s} {c:4d} msgs in 15 s')
print('status label:', text.get('s'))
