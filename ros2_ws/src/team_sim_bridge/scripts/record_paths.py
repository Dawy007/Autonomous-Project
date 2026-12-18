"""Record which lane paths are published during a run (counts per 2 s window)."""
import sys, time, rclpy
from nav_msgs.msg import Path
from std_msgs.msg import String
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60
rclpy.init(); n = rclpy.create_node('record_paths')
c = {'left': 0, 'left_empty': 0, 'right': 0, 'right_empty': 0, 'selected': 0, 'r_bad': 0}
bad_examples = []
st = {'behavior': '-', 'path_state': '-', 'lane': '-'}
def cnt(k):
    return lambda m: c.__setitem__(k if len(m.poses) else k + '_empty', c[k if len(m.poses) else k + '_empty'] + 1)
n.create_subscription(Path, '/lane_planning/left_path', cnt('left'), 10)
import math
def on_right(m):
    cnt('right')(m)
    fin = sum(1 for p in m.poses if math.isfinite(p.pose.position.x) and math.isfinite(p.pose.position.y))
    if len(m.poses) < 3 or fin < 3 or m.header.frame_id != 'base_link':
        c['r_bad'] += 1
        if len(bad_examples) < 3: bad_examples.append((len(m.poses), fin, m.header.frame_id))
n.create_subscription(Path, '/lane_planning/right_path', on_right, 10)
n.create_subscription(Path, '/lane_planning/selected_path', lambda m: c.__setitem__('selected', c['selected'] + 1), 10)
n.create_subscription(String, '/lane_planning/behavior_state', lambda m: st.__setitem__('behavior', m.data), 10)
n.create_subscription(String, '/lane_planning/path_state', lambda m: st.__setitem__('path_state', m.data), 10)
n.create_subscription(String, '/lane_planning/current_lane', lambda m: st.__setitem__('lane', m.data), 10)
print(' t   left(empty)  right(empty) right-INVALID  selected  behavior / current_lane / path_state', flush=True)
t0 = time.monotonic(); nxt = t0 + 2
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.02)
    if time.monotonic() >= nxt:
        nxt += 2
        print('%3.0f  %3d (%3d)    %3d (%3d)     %3d          %3d     %s / %s / %s' % (time.monotonic() - t0, c['left'], c['left_empty'], c['right'], c['right_empty'], c['r_bad'], c['selected'], st['behavior'], st['lane'], st['path_state'][:60]), flush=True)
        for k in c: c[k] = 0

print('invalid right-path examples (poses, finite, frame):', bad_examples)
