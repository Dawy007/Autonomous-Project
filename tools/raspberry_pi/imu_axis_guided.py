"""Guided IMU axis test, at your own pace. Needs the IMU node running (it publishes /imu).

Run:  source ~/ros2_ws/install/setup.bash && python3 ~/hw_tests/imu_axis_guided.py [turns]
      (add 'turns' to run only the two turning steps)

Sensor mounting on the car: +x backward, +y right, +z up. A healthy, correctly mounted IMU gives:
  car flat            accel z about +9.8
  nose up             accel x NEGATIVE (x points backward, so it tilts towards the ground)
  right side down     accel y NEGATIVE
  turn left (CCW)     gyro z POSITIVE (about +90 deg for a quarter turn)
  turn right (CW)     gyro z NEGATIVE
"""
import math
import sys
import threading
import time

import rclpy
from sensor_msgs.msg import Imu

rclpy.init()
node = rclpy.create_node('imu_axis_guided')
lock = threading.Lock()
rec = []
node.create_subscription(Imu, '/imu', lambda m: rec.append(
    (time.monotonic(), m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z,
     m.angular_velocity.z)), 50)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()


def window(t0, t1):
    return [r for r in list(rec) if t0 <= r[0] <= t1]


def hold(seconds=1.0):
    t0 = time.monotonic()
    time.sleep(seconds)
    s = window(t0, time.monotonic())
    return [sum(r[i] for r in s) / len(s) for i in (1, 2, 3)] if s else None


def turn(seconds=5.0):
    t0 = time.monotonic()
    time.sleep(seconds)
    s = window(t0, time.monotonic())
    return math.degrees(sum(s[i][4] * (s[i][0] - s[i - 1][0]) for i in range(1, len(s)))) if s else None


time.sleep(1.0)
if not rec:
    print('No /imu messages: start the IMU node first (ros2 run rc_car_hardware imu_node).')
    raise SystemExit(1)
results = []


def check(name, ok, detail):
    results.append((name, ok))
    print('  %s  %s  (%s)\n' % ('PASS' if ok else 'FAIL', name, detail))


print(__doc__)
ONLY_TURNS = len(sys.argv) > 1 and sys.argv[1] == 'turns'
if not ONLY_TURNS:
    run_tilts = True
else:
    run_tilts = False
    print('Running only the turning steps (4 and 5).\n')
if run_tilts:
  input('1/5  Put the car FLAT and still. Press Enter... ')
  a = hold()
  check('flat: z up', a[2] > 8.5, 'ax %+.2f  ay %+.2f  az %+.2f m/s2' % tuple(a))

  input('2/5  Lift the FRONT of the car about 30 deg (nose up) and HOLD it, then press Enter... ')
  a = hold()
  check('nose up: accel x negative', a[0] < -2.0, 'ax %+.2f m/s2, expected about -4.9' % a[0])

  input('3/5  Put it down, then tilt the car onto its RIGHT side about 30 deg and HOLD, then press Enter... ')
  a = hold()
  check('right side down: accel y negative', a[1] < -2.0, 'ay %+.2f m/s2, expected about -4.9' % a[1])

input('4/5  Car flat on the floor. Press Enter, then SLOWLY rotate it LEFT (anticlockwise seen from above) a quarter turn, staying flat, within 5 s... ')
y = turn()
check('turn left: gyro z positive', y > 45, 'turned %+.0f deg, expected about +90' % y)

input('5/5  Press Enter, then SLOWLY rotate it RIGHT (clockwise seen from above) back a quarter turn, staying flat, within 5 s... ')
y = turn()
check('turn right: gyro z negative', y < -45, 'turned %+.0f deg, expected about -90' % y)

print('RESULT: %d of %d passed' % (sum(ok for _, ok in results), len(results)))
for name, ok in results:
    print('  %s  %s' % ('PASS' if ok else 'FAIL', name))
node.destroy_node()
rclpy.shutdown()
