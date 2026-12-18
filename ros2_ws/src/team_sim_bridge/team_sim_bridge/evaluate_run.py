"""Score one autonomous run on the Task 1 or Task 2 track (parameter track): wheel/tape touches, lane error, completion.

    ros2 run team_sim_bridge evaluate_run            (start it together with autonomy.launch.py)

Track (worlds/task2_track.sdf): tapes 2 cm wide at y = -0.20 (right edge), 0.20 (centre), 0.60
(left edge); lane centres y = 0.00 (right) and 0.40 (left); finish line x = 10 m.
A wheel touches a tape when its 26 mm tread overlaps the tape stripe. Outer tapes must never be
touched. Crossing the centre tape is allowed during a lane change, which lasts from the lane
manager's CHANGE_TO_* state until the car has settled within 5 cm of the new lane's centre (the
lane manager may report FOLLOW_* before the car has finished crossing).
Ground truth comes from /odom (the Gazebo drive plugin: no wheel slip on this flat track).
"""
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

TRACKS = {   # tape centre lines (y) and boxes (x0, x1, y0, y1), matching worlds/task*_track.sdf
    'task2': ({'right edge': -0.20, 'centre': 0.20, 'left edge': 0.60},
              {'box 1': (4.0, 4.3, -0.15, 0.15), 'box 2': (8.0, 8.3, 0.25, 0.55)}),
    'task1': ({'right edge': -0.20, 'left edge': 0.20}, {}),
}
TAPE_HALF, WHEEL_HALF = 0.010, 0.013
WHEELS = [(0.115, 0.094), (0.115, -0.094), (-0.115, 0.094), (-0.115, -0.094)]   # base_link
FINISH_X = 10.0
# car outline in base_link: front of the camera head 0.21 m, rear wheels' back edge -0.15 m, half-width 0.107 m
OUTLINE = [(x, y) for x in (-0.15, 0.0, 0.11, 0.21) for y in (-0.107, 0.0, 0.107)]


class Evaluator(Node):
    def __init__(self):
        super().__init__('evaluate_run')
        self.declare_parameter('timeout_s', 150.0)
        self.declare_parameter('track', 'task2')
        self.tapes, self.boxes = TRACKS[self.get_parameter('track').value]
        self.timeout = float(self.get_parameter('timeout_s').value)
        self.state = 'UNKNOWN'
        self.states = []
        self.samples = 0
        self.touch = {k: 0 for k in self.tapes}
        self.touch_in_change = 0
        self.worst = {k: 9.9 for k in self.tapes}         # smallest wheel-edge distance to each tape
        self.max_err = 0.0
        self.max_yaw = 0.0
        self.box_gap = {k: 9.9 for k in self.boxes}
        self.x = 0.0
        self.y = 0.0
        self.t0 = time.time()
        self.stop_since = None
        self.done = None
        self.target_y = 0.0          # centre of the lane the car should end up in
        self.settled = True          # False from a lane-change start until within 5 cm of target_y
        self.lane_changes = []       # (start x, settled x)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(String, '/lane_planning/behavior_state', self.on_state, 10)

    def on_state(self, msg):
        if not self.states or self.states[-1][1] != msg.data:
            self.states.append((round(self.x, 2), msg.data))
            if 'CHANGE_TO_LEFT' in msg.data or 'CHANGE_TO_RIGHT' in msg.data:
                self.target_y = 0.40 if 'LEFT' in msg.data else 0.0
                self.settled = False
                self.lane_changes.append([round(self.x, 2), None])
        self.state = msg.data

    def on_odom(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.x, self.y = p.position.x, p.position.y
        if not (0.0 <= self.x <= FINISH_X) or self.state in ('UNKNOWN', 'INITIALIZING'):
            return
        self.samples += 1
        self.max_yaw = max(self.max_yaw, abs(math.degrees(yaw)))
        if not self.settled and abs(self.y - self.target_y) < 0.05:
            self.settled = True
            self.lane_changes[-1][1] = round(self.x, 2)
        changing = not self.settled
        for name, (x0, x1, y0, y1) in self.boxes.items():
            for ox, oy in OUTLINE:
                px = self.x + ox * math.cos(yaw) - oy * math.sin(yaw)
                py = self.y + ox * math.sin(yaw) + oy * math.cos(yaw)
                dx = max(x0 - px, 0.0, px - x1)
                dy = max(y0 - py, 0.0, py - y1)
                self.box_gap[name] = min(self.box_gap[name], math.hypot(dx, dy))
        for name, ty in self.tapes.items():
            hit = False
            for wx, wy in WHEELS:
                y_w = self.y + wx * math.sin(yaw) + wy * math.cos(yaw)
                gap = abs(y_w - ty) - TAPE_HALF - WHEEL_HALF     # < 0: tread overlaps tape
                self.worst[name] = min(self.worst[name], gap)
                hit = hit or gap < 0.0
            if hit:
                if name == 'centre' and changing:
                    self.touch_in_change += 1
                else:
                    self.touch[name] += 1
        if self.settled and 'FOLLOW' in self.state:
            self.max_err = max(self.max_err, abs(self.y - self.target_y))

    def check_end(self):
        if self.x >= FINISH_X + 0.2:
            self.done = 'FINISHED'
        elif self.state == 'EMERGENCY_STOP':
            self.stop_since = self.stop_since or time.time()
            if time.time() - self.stop_since > 4.0:
                self.done = f'STOPPED at x = {self.x:.2f} m'
        else:
            self.stop_since = None
        if time.time() - self.t0 > self.timeout:
            self.done = f'TIMEOUT at x = {self.x:.2f} m'
        return self.done

    def report(self):
        bad = sum(self.touch.values())
        print('=' * 64)
        print(f'result            : {self.done}')
        print(f'states            : ' + ' -> '.join(f'{s}@{x}' for x, s in self.states))
        centre = f', centre outside a lane change {self.touch["centre"]}' if 'centre' in self.touch else ''
        print(f'tape touches      : outer right {self.touch["right edge"]}, outer left {self.touch["left edge"]}'
              f'{centre}  (samples with contact)')
        print(f'centre crossings during lane changes: {self.touch_in_change} samples (allowed)')
        print('lane changes (start x -> settled x): ' + ', '.join(f'{a} -> {b}' for a, b in self.lane_changes))
        print('closest wheel-to-tape gap (negative = touching): ' +
              ', '.join(f'{k} {v * 100:+.1f} cm' for k, v in self.worst.items()))
        print(f'max lane-centre error once settled: {self.max_err * 100:.1f} cm   max |yaw|: {self.max_yaw:.1f} deg')
        if self.boxes:
            print('closest approach to the boxes: ' + ', '.join(f'{k} {v * 100:.1f} cm' for k, v in self.box_gap.items()))
        hit_box = any(v < 0.005 for v in self.box_gap.values())
        verdict = 'PASS' if self.done == 'FINISHED' and bad == 0 and not hit_box else 'FAIL'
        print(f'VERDICT           : {verdict}')
        print('=' * 64)


def main(args=None):
    rclpy.init(args=args)
    node = Evaluator()
    try:
        while rclpy.ok() and not node.check_end():
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        node.done = node.done or 'INTERRUPTED'
    node.report()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
