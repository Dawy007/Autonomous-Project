"""ROS node for the CSI camera (OV5647, wide lens, fitted 2026-12-21).

Publishes  /camera/image_raw    straightened (pinhole) bgr8 image, 640x360 by default
           /camera/camera_info  matching intrinsics, no distortion

Same topics as camera_node (the USB webcam), so the team pipeline does not change; only path_converter's
lens numbers do: aperture_mm = focal_length_mm * image size / focal_px, camera_pitch_deg = virtual_tilt_deg.
Needs config/csi_camera.yaml, written by hardware_tests/calibrate_floor.py. It refuses to start without it:
an uncorrected wide-lens image would give wrong distances.
"""
import os
import threading

import rclpy
import rclpy.executors
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from rc_car_hardware.csi_capture import CsiCamera, Rectifier


class CsiCameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        p = lambda n, v: self.declare_parameter(n, v).value
        share = get_package_share_directory('rc_car_hardware')
        calib_file = p('calibration_file', os.path.join(share, 'config', 'csi_camera.yaml'))
        self.w, self.h = p('width', 640), p('height', 360)
        focal, tilt = p('focal_px', 260.0), p('virtual_tilt_deg', 20.0)
        self.every = max(1, p('publish_every', 1))
        self.frame_id = p('frame_id', 'camera_optical_frame')
        cam_args = dict(fps=p('fps', 15.0), max_exposure_ms=p('max_exposure_ms', 30.0),
                        max_gain=p('max_gain', 16.0), target=p('brightness_target', 105.0))
        if not os.path.exists(calib_file):
            raise RuntimeError('no lens calibration at %s: run calibrate_floor.py first' % calib_file)
        with open(calib_file) as f:
            self.rectify = Rectifier(yaml.safe_load(f), self.w, self.h, focal, tilt)
        self.cam = CsiCamera(**cam_args)
        self.bridge = CvBridge()
        ci = CameraInfo(width=self.w, height=self.h, distortion_model='plumb_bob', d=[0.0] * 5)
        cx, cy = self.w / 2.0, self.h / 2.0
        ci.k = [focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.p = [focal, 0.0, cx, 0.0, 0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        ci.header.frame_id = self.frame_id
        self.info = ci
        self.img_pub = self.create_publisher(Image, '/camera/image_raw', 5)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', 5)
        self.running, self.failed = True, None
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        self.create_timer(10.0, lambda: self.get_logger().info(self.cam.status()))
        self.create_timer(0.5, self.check)
        self.get_logger().info('CSI camera: %.1f fps, publishing %dx%d every %d, focal %.0f px, lens covers %.0f %% of it'
                               % (self.cam.fps, self.w, self.h, self.every, focal, 100 * self.rectify.coverage))

    def check(self):
        if self.failed:
            raise RuntimeError(self.failed)          # let the launch report it instead of staying silent

    def loop(self):
        n = 0
        try:
            while self.running:
                buf = self.cam.read()
                stamp = (self.get_clock().now() - Duration(seconds=self.cam.stream.age)).to_msg()   # capture time
                n += 1
                if n % self.every:
                    continue
                msg = self.bridge.cv2_to_imgmsg(self.rectify(self.cam.to_bgr(buf)), encoding='bgr8')
                msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
                self.info.header.stamp = stamp
                self.img_pub.publish(msg)
                self.info_pub.publish(self.info)
        except Exception as e:
            if self.running:
                self.failed = str(e)

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=2.5)
        self.cam.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CsiCameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
