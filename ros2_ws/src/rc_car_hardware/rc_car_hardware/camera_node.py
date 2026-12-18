"""USB camera driver for the RC car (Kisonli PC-2, 1080p30, 90 deg diagonal).

Publishes  /camera/image_raw   (sensor_msgs/Image, bgr8, 640x360 by default)
           /camera/camera_info (sensor_msgs/CameraInfo, pinhole model from the field of view)

Bench results (2026-12-16): /dev/video0, MJPEG 30 fps at 1920x1080 and 1280x720; there is no 640x360
mode, so frames are captured at 1280x720 and resized (1.3 ms). Raw YUYV is only 5-10 fps at HD.
The camera has continuous autofocus, which is switched off here: refocusing mid-run blurs frames
and changes the image scale the lane projection relies on.

A capture thread publishes each frame as soon as it arrives (a separate publish timer at the same
rate would beat against the camera clock and drop about half the frames). `publish_every` = N
publishes every N-th frame, e.g. 2 for 15 Hz.
"""
import math
import subprocess
import threading
import time

import cv2
import rclpy
import rclpy.executors
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        p = self.declare_parameter
        p('device', '/dev/video0')
        p('capture_width', 1280)
        p('capture_height', 720)
        p('width', 640)                  # published size
        p('height', 360)
        p('fps', 30.0)
        p('publish_every', 1)            # 1 = every frame (30 Hz), 2 = 15 Hz, ...
        p('hfov_deg', 82.15)             # horizontal field of view of the published image
        p('frame_id', 'camera_optical_frame')
        p('autofocus', False)
        p('focus_absolute', 0)           # used when autofocus is off (0 = far)
        p('auto_exposure', True)
        p('exposure_time', 332)          # used when auto_exposure is off (100 us units)
        g = lambda n: self.get_parameter(n).value
        self.dev, self.w, self.h = g('device'), g('width'), g('height')
        self.frame_id = g('frame_id')
        self.set_controls(g('autofocus'), g('focus_absolute'), g('auto_exposure'), g('exposure_time'))

        self.cap = cv2.VideoCapture(self.dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, g('capture_width'))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, g('capture_height'))
        self.cap.set(cv2.CAP_PROP_FPS, g('fps'))
        # keep the driver's default buffers: CAP_PROP_BUFFERSIZE=1 halves the rate to 15 fps (measured)
        # Decode the MJPEG ourselves: OpenCV's JPEG decoder can produce a 1/2 or 1/4 size image directly,
        # 2.2x faster than a full decode + resize on the Pi 4 (7.7 vs 17.3 ms/frame, mean pixel
        # difference 0.5/255). Needs the raw bytes: CONVERT_RGB = 0.
        cw, ch = g('capture_width'), g('capture_height')
        scale = {1: cv2.IMREAD_COLOR, 2: cv2.IMREAD_REDUCED_COLOR_2, 4: cv2.IMREAD_REDUCED_COLOR_4}
        ratio = cw // self.w if (cw % self.w == 0 and ch % self.h == 0 and cw // self.w == ch // self.h) else 0
        self.decode_flag = scale.get(ratio)
        if self.decode_flag is not None:
            self.cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
        if not self.cap.isOpened():
            raise RuntimeError('cannot open camera %s' % self.dev)

        self.bridge = CvBridge()
        self.info = self.make_info(g('hfov_deg'))
        self.img_pub = self.create_publisher(Image, '/camera/image_raw', 5)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', 5)

        self.every = max(1, int(g('publish_every')))
        self.count = 0
        self.running = True
        self.thread = threading.Thread(target=self.capture_loop, daemon=True)
        self.thread.start()
        self.get_logger().info('camera %s: capture %dx%d MJPEG, publish %dx%d at %.0f Hz, fx %.1f px, %s'
                               % (self.dev, g('capture_width'), g('capture_height'), self.w, self.h,
                                  g('fps') / self.every, self.info.k[0],
                                  'reduced JPEG decode 1/%d' % ratio if self.decode_flag is not None else 'decode + resize'))

    def set_controls(self, autofocus, focus, auto_exp, exposure):
        ctrls = ['focus_automatic_continuous=%d' % int(autofocus)]
        if not autofocus:
            ctrls.append('focus_absolute=%d' % focus)
        ctrls.append('auto_exposure=%d' % (3 if auto_exp else 1))
        if not auto_exp:
            ctrls.append('exposure_time_absolute=%d' % exposure)
        for c in ctrls:                  # one at a time: an unsupported control must not block the rest
            r = subprocess.run(['v4l2-ctl', '-d', self.dev, '-c', c], capture_output=True, text=True)
            if r.returncode != 0:
                self.get_logger().warn('could not set %s: %s' % (c, r.stderr.strip()))

    def make_info(self, hfov_deg):
        fx = (self.w / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
        ci = CameraInfo()
        ci.header.frame_id = self.frame_id
        ci.width, ci.height = self.w, self.h
        ci.distortion_model = 'plumb_bob'
        ci.d = [0.0] * 5
        cx, cy = self.w / 2.0, self.h / 2.0
        ci.k = [fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.p = [fx, 0.0, cx, 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return ci

    def capture_loop(self):
        fails = 0
        while self.running:
            self.count += 1
            if self.count % self.every:
                # frame not published: grab() takes it from the camera without decoding the JPEG,
                # which is most of the cost (keeps the camera's own rate and the newest frame fresh)
                self.cap.grab()
                continue
            ok, f = self.cap.read()
            if not ok:
                fails += 1
                if fails % 30 == 1:
                    self.get_logger().warn('camera read failed (%d)' % fails)
                time.sleep(0.05)
                continue
            fails = 0
            if f.ndim == 2 or (f.ndim == 3 and f.shape[0] == 1):     # raw MJPEG bytes: decode at reduced size
                f = cv2.imdecode(f.reshape(-1), self.decode_flag)
                if f is None:
                    continue                                         # corrupt frame: skip it
            if f.shape[1] != self.w or f.shape[0] != self.h:
                f = cv2.resize(f, (self.w, self.h), interpolation=cv2.INTER_AREA)
            self.publish(f)

    def publish(self, f):
        stamp = self.get_clock().now().to_msg()
        msg = self.bridge.cv2_to_imgmsg(f, encoding='bgr8')
        msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
        self.info.header.stamp = stamp
        self.img_pub.publish(msg)
        self.info_pub.publish(self.info)

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
