"""Run an unchanged Python ROS node with one OpenCV thread (less CPU on the Raspberry Pi).

    python3 -m rc_car_hardware.run_node <node script> [ros args...]        used as `prefix` in the launch files

The pictures are small: starting four OpenCV threads for each tiny operation costs more than it saves.

Further saving not used: rclpy.experimental's EventsExecutor (about 15 % of a core, rclpy 7.1.13). It showed no
fault of its own in 28 starts on 2026-12-21, but it is marked experimental.
"""
import runpy
import sys

import cv2

if __name__ == '__main__':
    sys.argv = sys.argv[1:]
    cv2.setNumThreads(1)
    runpy.run_path(sys.argv[0], run_name='__main__')
