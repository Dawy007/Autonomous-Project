import types
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
import sys, importlib.util      # usage: test_virtual_lanes.py <lane_manager.py>
sp = importlib.util.spec_from_file_location('lm', sys.argv[1]); lm = importlib.util.module_from_spec(sp); sp.loader.exec_module(lm)
M = lm.LaneManager if hasattr(lm, "LaneManager") else [getattr(lm, n) for n in dir(lm) if n.endswith("Manager")][0]
def path(y):
    p = Path(); p.header.frame_id = "base_link"
    for i in range(20):
        ps = PoseStamped(); ps.pose.position.x = 0.1 * i; ps.pose.position.y = y; p.poses.append(ps)
    return p
o = types.SimpleNamespace(FOLLOW_LEFT="FOLLOW_LEFT", FOLLOW_RIGHT="FOLLOW_RIGHT", lane_width=0.40, virtual_ref_x=0.6,
                          initial_lane="RIGHT", minimum_path_poses=3, expected_frame="base_link")
for n in ("path_valid", "finite_xy_points", "path_y_at", "sorted_points", "interpolate_yz", "shifted_path",
          "assign_by_continuity", "apply_virtual_lanes"):
    import inspect
    raw = inspect.getattr_static(M, n)
    setattr(o, n, raw.__func__ if isinstance(raw, staticmethod) else getattr(M, n).__get__(o))
def run(state, lane_y, raw):
    o.virtual_done = None; o.follow_settled = True; o.INITIALIZING = 'INITIALIZING'; o.state = state; o.lane_y = dict(lane_y); o.raw_left_path, o.raw_right_path = raw
    o.apply_virtual_lanes()
    return round(o.path_y_at(o.left_path, 0.6), 2), round(o.path_y_at(o.right_path, 0.6), 2)
print("follow RIGHT, own lane y=0 + junk lane y=-0.40 ->", run("FOLLOW_RIGHT", {"LEFT": 0.4, "RIGHT": 0.0}, (path(0.0), path(-0.40))), "(want L 0.40, R 0.00)")
print("follow RIGHT, own lane mislabelled near LEFT memory ->", run("FOLLOW_RIGHT", {"LEFT": 0.05, "RIGHT": -0.35}, (path(0.02), None)), "(want L 0.42, R 0.02)")
print("change, junk 0.6 m away ignored ->", run("CHANGE_TO_RIGHT", {"LEFT": 0.2, "RIGHT": -0.2}, (path(-0.85), path(-0.18))), "(want R -0.18, L 0.22)")
print("start, both lanes visible ->", run("INITIALIZING", {"LEFT": None, "RIGHT": None}, (path(0.30), path(-0.10))), "(want R -0.10, L 0.30)")
