# lane_manager start-up: does one wrong first picture block the lane for good?
import sys, rclpy, importlib.util
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
sp = importlib.util.spec_from_file_location("lm", sys.argv[1]); lm = importlib.util.module_from_spec(sp); sp.loader.exec_module(lm)
rclpy.init(); O = Node.__init__
def init(s, n, **k):
    P = dict(left_path_topic="/l", right_path_topic="/r", obstacle_topic="/o", virtual_adjacent_lane=True, lane_width_m=0.43, initial_lane="RIGHT", lost_lane_stop_s=1.0)
    O(s, n, parameter_overrides=[Parameter(a, value=v) for a, v in P.items()], **k)
def path(y):
    p = Path(); p.header.frame_id = "base_link"
    for i in range(20): q = PoseStamped(); q.pose.position.x = .1 * i; q.pose.position.y = float(y); p.poses.append(q)
    return p
for first in (None, 0.0, 0.10, 0.25, -0.30, 0.60):
    Node.__init__ = init; n = lm.LaneManager(); Node.__init__ = O
    n.obstacle_is_fresh = lambda: True
    if first is not None: n.left_path_callback(path(first)); n.update()
    for _ in range(12): n.left_path_callback(path(0.0)); n.update()
    print("first picture shows the lane %s -> after 12 good pictures: %s, path %s" % ("correctly" if first in (None, 0.0) else "%+.2f m off" % first, n.state, "ok" if n.left_path or n.right_path else "NONE"))
    n.destroy_node()
