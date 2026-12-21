# lane_manager: after a lane change the car must end in the TARGET lane, also when the change is declared
# finished half-way. A simulated car drives along two lanes; only the lane it is more inside of is reported.
# Swept: steering strength, position noise; 0.3 s delay. Usage: python3 test_lane_change.py <lane_manager.py>
import sys, math, random, collections, rclpy, importlib.util
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
sp = importlib.util.spec_from_file_location("lm", sys.argv[1]); lm = importlib.util.module_from_spec(sp); sp.loader.exec_module(lm)
rclpy.init(args=["--ros-args", "--log-level", "fatal"]); O = Node.__init__; W = 0.43
P = dict(left_path_topic="/l", right_path_topic="/r", obstacle_topic="/o", virtual_adjacent_lane=True, lane_width_m=W, initial_lane="RIGHT",
         lost_lane_stop_s=1.0, lane_change_length_m=1.8, lane_change_hold_s=3.0, lane_change_cooldown_s=0.0, obstacle_rearm_after_change=True)
def init(s, n, **k): O(s, n, parameter_overrides=[Parameter(a, value=v) for a, v in P.items()], **k)
def run(gain, noise, seed):
    rnd = random.Random(seed); Node.__init__ = init; n = lm.LaneManager(); Node.__init__ = O
    n.obstacle_is_fresh = lambda: True; sel = [None]; n.selected_path_pub.publish = lambda m: sel.__setitem__(0, m)
    y = a = 0.0; late = collections.deque([0.0] * 5, 5); res = []
    for k in range(560):                       # 2 cm a step = 0.067 s at 0.3 m/s
        n.obstacle_detected = 30 <= k < 100 or 300 <= k < 370
        c = (0.0 if abs(y) < abs(y - W) else W) + rnd.gauss(0, noise)
        p = Path(); p.header.frame_id = "base_link"
        for i in range(24):
            q = PoseStamped(); d = -0.2 + .08 * i; q.pose.position.x = d; q.pose.position.y = (c - y) / math.cos(a) - math.tan(a) * d; p.poses.append(q)
        n.left_path_callback(p); n.right_path_callback(Path()); n.update()
        pts = [(q.pose.position.x + .115, q.pose.position.y) for q in sel[0].poses] if sel[0] else []
        t = next(((u, v) for u, v in pts if u > .115 and math.hypot(u, v) >= 1.15), pts[-1] if pts else (1, 0))
        late.append(math.atan(.46 * t[1] / (t[0] ** 2 + t[1] ** 2)))
        a += .02 * math.tan(gain * late[0]) / .23; y += .02 * math.sin(a)
        if k in (290, 550): res.append((y, n.state))
    n.destroy_node()
    return abs(res[0][0] - W) < .10 and res[0][1] == "FOLLOW_LEFT" and abs(res[1][0]) < .10 and res[1][1] == "FOLLOW_RIGHT", res
bad = tot = 0
for gain in (.6, .8, 1.0, 1.2):
    for noise in (0.0, .03, .05):
        r = [run(gain, noise, s) for s in range(3)]; f = [x for x in r if not x[0]]; bad += len(f); tot += len(r)
        print("steering x%.1f noise %d cm: %d/%d ok %s" % (gain, 100 * noise, len(r) - len(f), len(r), "" if not f else "e.g. at box 1 %+.0f cm %s, at box 2 %+.0f cm %s" % (100 * f[0][1][0][0], f[0][1][0][1], 100 * f[0][1][1][0], f[0][1][1][1])), flush=True)
print("RESULT: %d of %d runs ended in the wrong lane" % (bad, tot))
