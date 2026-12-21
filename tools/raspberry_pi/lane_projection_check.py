"""Projection check for the real camera: where do the detected tape lines lie on the floor?

Subscribes to /lane_perception/boundaries (from the team's lane_preprocessing) for a few seconds,
averages each valid boundary curve, and projects it onto the floor with the same pinhole model as
path_converter, including the camera pitch. Prints each boundary's sideways position at several distances ahead
of the camera, and the gap between neighbouring boundaries: on a 40 cm lane it should be 0.40 m
everywhere. A gap that grows or shrinks with distance means the camera is tilted; a gap that is
too large or small everywhere means the camera height is off.

Run (lane_preprocessing must be running); without arguments: the values of the CSI camera:
  python3 lane_projection_check.py [height_m] [seconds] [roi_top] [pitch_deg_down] [focal_px]
"""
import math
import sys
import time

import numpy as np
import rclpy
from std_msgs.msg import Float32MultiArray

H = float(sys.argv[1]) if len(sys.argv) > 1 else 0.183      # lens height above the floor
DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
W, HT = 640, 360                                            # published image size
ROI_TOP, ROI_BOTTOM = float(sys.argv[3]) if len(sys.argv) > 3 else 0.33, 0.98   # must match lane_preprocessing
PITCH = math.radians(float(sys.argv[4]) if len(sys.argv) > 4 else 20.0)  # + = tilted down
F_MM, AW_MM, AH_MM = 2.8, 6.8923, 3.8769                    # car_team_overrides.yaml
FX, FY = F_MM / AW_MM * W, F_MM / AH_MM * HT
if len(sys.argv) > 5:
    FX = FY = float(sys.argv[5])                            # measured focal length in pixels
CX, CY = W / 2.0, HT / 2.0
roi_top, roi_bottom = int(HT * ROI_TOP), int(HT * ROI_BOTTOM)
roi_h = roi_bottom - roi_top

rclpy.init()
node = rclpy.create_node('lane_projection_check')
samples = []
node.create_subscription(Float32MultiArray, '/lane_perception/boundaries', lambda m: samples.append(list(m.data)), 10)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(node, timeout_sec=0.05)
if not samples:
    print('no /lane_perception/boundaries received: is lane_preprocessing running?')
    raise SystemExit(1)

names = ['B1 (left)', 'B2 (centre)', 'B3 (right)']
curves = {}
for i in range(3):
    valid = [s for s in samples if s[i] >= 0.5]
    print('%-12s valid in %3d of %d messages' % (names[i], len(valid), len(samples)))
    if len(valid) >= max(3, len(samples) // 3):
        curves[i] = np.mean([s[6 + 3 * i: 9 + 3 * i] for s in valid], axis=0)

print('\ncamera height %.3f m, pitch %.1f deg down, fx %.1f, fy %.1f; sideways: + = left of the camera'
      % (H, math.degrees(PITCH), FX, FY))
header = 'dist ahead  ' + '  '.join('%12s' % names[i] for i in sorted(curves)) + '   gap(s)'
print(header)
for d in (0.40, 0.50, 0.60, 0.80, 1.00, 1.20, 1.50, 2.00):
    depth = d * math.cos(PITCH) + H * math.sin(PITCH)       # floor point at distance d, camera axis
    v = CY + FY * (H * math.cos(PITCH) - d * math.sin(PITCH)) / depth
    y = (v - roi_top) / roi_h
    if not 0.0 <= y <= 1.0:
        continue
    lat = {}
    for i, c in curves.items():
        u = float(np.polyval(c, y))
        lat[i] = -(u - CX) * depth / FX
    keys = sorted(lat)
    gaps = ['%.3f' % (lat[a] - lat[b]) for a, b in zip(keys, keys[1:])]
    print('%6.2f m    ' % d + '  '.join('%+11.3f ' % lat[i] for i in keys) + '   ' + ', '.join(gaps))
print('\nExpected on the 40 cm test lane: gap 0.400 m at every distance.')
