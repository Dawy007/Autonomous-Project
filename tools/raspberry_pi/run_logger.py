#!/usr/bin/env python3
"""Log a real-car run to CSV, or summarise a logged run.

    python3 run_logger.py <out.csv> <seconds>
    python3 run_logger.py --summary <run.csv>

Columns: t, x, y, yaw_deg (EKF /odometry/filtered), cmd_speed, cmd_steer_deg (/ackermann_cmd),
lane_offset_m (sideways position of the lane centre 0.5 m ahead, from /lane_planning/selected_path;
+ = lane centre left of the car), obstacle_m (/obstacle_distance), boundaries (valid tape lines in the
latest /lane_perception/boundaries message, 0-3).
"""
import csv
import math
import sys
import time


def summary(path):
    rows = list(csv.DictReader(open(path)))
    if not rows:
        print('no data')
        return
    moving = [r for r in rows if r['cmd_speed'] and float(r['cmd_speed']) > 0.01]
    first = next((i for i, r in enumerate(rows) if r in moving), None)
    if first is not None:
        rows = rows[first:]                  # distance from where the car started moving
    xs = [float(r['x']) for r in rows if r['x']]
    ys = [float(r['y']) for r in rows if r['y']]
    offs = [float(r['lane_offset_m']) for r in moving if r['lane_offset_m']]
    print('samples %d, commanded moving %.1f s' % (len(rows), len(moving) * 0.05))
    if xs:
        print('EKF start (%.2f, %.2f)  end (%.2f, %.2f)  distance %.2f m'
              % (xs[0], ys[0], xs[-1], ys[-1], math.hypot(xs[-1] - xs[0], ys[-1] - ys[0])))
    if offs:
        print('lane offset while moving: mean %+.3f m, max |offset| %.3f m (tape at +/-0.20 m)'
              % (sum(offs) / len(offs), max(abs(o) for o in offs)))
    lost = sum(1 for r in moving if not r['lane_offset_m'])
    print('samples moving without a lane path: %d' % lost)
    nb = [r.get('boundaries') for r in moving if r.get('boundaries') not in (None, '')]
    if nb:
        print('valid tape lines while moving: ' + ', '.join(
            '%s: %d%%' % (k, 100 * nb.count(k) // len(nb)) for k in sorted(set(nb))))


def log(path, duration):
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry, Path
    from std_msgs.msg import Float32, Float32MultiArray

    rclpy.init()
    node = rclpy.create_node('run_logger')
    state = {'x': '', 'y': '', 'yaw': '', 'v': '', 'steer': '', 'lane': '', 'lane_t': 0.0, 'obst': '', 'nb': '', 'dir': ''}

    def on_odom(m):
        q = m.pose.pose.orientation
        state['x'], state['y'] = m.pose.pose.position.x, m.pose.pose.position.y
        state['yaw'] = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                               1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_cmd(m):
        state['v'], state['steer'] = m.drive.speed, math.degrees(m.drive.steering_angle)
        state['cmd_t'] = time.monotonic()
        if m.drive.speed > 0.01:
            state['last_go'] = time.monotonic()
        if m.drive.speed > 0.01 and not state.get('moving'):
            state['moving'] = True
            open(path + '.moving', 'w').close()      # task_run.sh starts its drive timer on this

    def on_path(m):
        best = None
        for p in m.poses:
            d = abs(p.pose.position.x - 0.5)
            if best is None or d < best[0]:
                best = (d, p.pose.position.y)
        pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses if 0.35 <= p.pose.position.x <= 1.2]
        if len(pts) >= 5:                    # lane direction seen by the camera, + = lane runs to the left
            mx, my = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
            state['dir'] = math.degrees(math.atan2(sum((p[0] - mx) * (p[1] - my) for p in pts),
                                                   sum((p[0] - mx) ** 2 for p in pts)))
        if best is not None and best[0] < 0.15:
            state['lane'], state['lane_t'] = best[1], time.monotonic()

    def on_obst(m):
        state['obst'] = m.data

    def on_bounds(m):
        state['nb'] = sum(1 for v in m.data[:3] if v >= 0.5)

    node.create_subscription(Odometry, '/odometry/filtered', on_odom, 10)
    node.create_subscription(AckermannDriveStamped, '/ackermann_cmd', on_cmd, 10)
    node.create_subscription(Path, '/lane_planning/selected_path', on_path, 10)
    node.create_subscription(Float32, '/obstacle_distance', on_obst, 10)
    node.create_subscription(Float32MultiArray, '/lane_perception/boundaries', on_bounds, 10)

    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'x', 'y', 'yaw_deg', 'cmd_speed', 'cmd_steer_deg', 'lane_offset_m', 'obstacle_m', 'boundaries', 'lane_dir_deg'])
        t0 = time.monotonic()
        next_t = t0
        import os
        while time.monotonic() - t0 < duration and not os.path.exists(path + '.stop'):
            rclpy.spin_once(node, timeout_sec=0.01)
            now = time.monotonic()
            # Once the car has moved: run over when zero-speed commands are still arriving (one within
            # 0.3 s) but none non-zero for 1.5 s. Checking that commands arrive keeps a stalled logger
            # (Pi overloaded) from ending the run while the car is still driving.
            if state.get('moving') and now - state.get('cmd_t', 0.0) < 0.3 \
                    and now - state.get('last_go', now) > 1.5 \
                    and not os.path.exists(path + '.stopped'):
                open(path + '.stopped', 'w').close()
            if now >= next_t:
                next_t += 0.05
                lane = state['lane'] if now - state['lane_t'] < 0.5 else ''
                fresh = now - state.get('cmd_t', -1e9) < 0.3     # no command for 0.3 s = stopped
                w.writerow([round(now - t0, 2), state['x'], state['y'], state['yaw'],
                            state['v'] if fresh else '', state['steer'] if fresh else '',
                            lane, state['obst'], state['nb'], state['dir'] if lane != '' else ''])
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    if sys.argv[1] == '--summary':
        summary(sys.argv[2])
    else:
        log(sys.argv[1], float(sys.argv[2]))
