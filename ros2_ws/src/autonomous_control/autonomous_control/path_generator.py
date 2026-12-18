#!/usr/bin/env python3

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge

from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray


class PathGenerator(Node):
    """
    Generates image-space centerline paths for the left and right lanes.

    Input:
      /lane_perception/boundaries : Float32MultiArray (21 values)
      /lane_perception/debug_image: sensor_msgs/Image

    Outputs:
      /lane_planning/path_image   : sensor_msgs/Image
      /lane_planning/image_paths  : Float32MultiArray

    Boundary message layout:
      0-2   : B1, B2, B3 validity flags
      3-5   : B1, B2, B3 confidence
      6-14  : B1, B2, B3 polynomial coefficients (a, b, c)
      15-17 : left lane center coefficients (a, b, c)
      18-20 : right lane center coefficients (a, b, c)

    Polynomial convention:
      x = a*y_normalized^2 + b*y_normalized + c

    x is measured in pixels relative to the ROI image.
    y_normalized ranges from 0 (top of ROI) to 1 (bottom of ROI).
    """

    def __init__(self):
        super().__init__('path_generator')

        # Match the ROI used in lane_preprocessing.py.
        self.declare_parameter('roi_top_ratio', 0.52)
        self.declare_parameter('roi_bottom_ratio', 0.98)
        self.declare_parameter('number_of_path_points', 50)
        # False: do not subscribe to the debug image or draw the path image (saves CPU on the
        # car's Raspberry Pi); the lane paths are then published from boundary_callback instead.
        self.declare_parameter('draw_path_image', True)
        self.declare_parameter(
            'boundaries_topic', '/lane_perception/boundaries'
        )
        self.declare_parameter(
            'debug_image_topic', '/lane_perception/debug_image'
        )
        self.declare_parameter('path_image_topic', '/lane_planning/path_image')
        self.declare_parameter('image_paths_topic', '/lane_planning/image_paths')

        self.boundaries_topic = str(
            self.get_parameter('boundaries_topic').value
        )
        self.debug_image_topic = str(
            self.get_parameter('debug_image_topic').value
        )
        self.path_image_topic = str(
            self.get_parameter('path_image_topic').value
        )
        self.image_paths_topic = str(
            self.get_parameter('image_paths_topic').value
        )

        self.roi_top_ratio = float(
            self.get_parameter('roi_top_ratio').value
        )
        self.roi_bottom_ratio = float(
            self.get_parameter('roi_bottom_ratio').value
        )
        self.number_of_path_points = int(
            self.get_parameter('number_of_path_points').value
        )

        if self.number_of_path_points < 2:
            raise ValueError('number_of_path_points must be at least 2')

        self.bridge = CvBridge()
        self.latest_boundary_data = None

        self.boundary_sub = self.create_subscription(
            Float32MultiArray,
            self.boundaries_topic,
            self.boundary_callback,
            10
        )

        self.debug_image_sub = None
        self.draw_path_image = bool(self.get_parameter('draw_path_image').value)
        if self.draw_path_image:
            self.debug_image_sub = self.create_subscription(
                Image,
                self.debug_image_topic,
                self.image_callback,
                10
            )

        self.path_image_pub = self.create_publisher(
            Image,
            self.path_image_topic,
            10
        )

        self.image_paths_pub = self.create_publisher(
            Float32MultiArray,
            self.image_paths_topic,
            10
        )

        self.get_logger().info('Path Generator initialized.')
        self.get_logger().info(
            'Waiting for /lane_perception/boundaries and '
            '/lane_perception/debug_image.'
        )

    def boundary_callback(self, msg):
        if len(msg.data) != 21:
            self.get_logger().warning(
                f'Expected 21 boundary values, received {len(msg.data)}.'
            )
            self.latest_boundary_data = None
            return

        self.latest_boundary_data = np.asarray(
            msg.data,
            dtype=np.float64
        )

        # Normally the paths are published from image_callback, driven by the debug image.
        # Without the path image (draw_path_image: false) publish them here, on every new
        # boundary message.
        if not self.draw_path_image:
            left_path, right_path, left_valid, right_valid = self.extract_paths()
            self.publish_path_data(left_path, right_path, left_valid, right_valid)

    def extract_paths(self):
        """
        Return left and right paths as arrays of (x_pixel, y_normalized).
        A path is only valid when both of its physical boundaries are valid.
        """
        data = self.latest_boundary_data

        if data is None:
            return None, None, False, False

        b1_valid = data[0] >= 0.5
        b2_valid = data[1] >= 0.5
        b3_valid = data[2] >= 0.5

        left_valid = b1_valid and b2_valid
        right_valid = b2_valid and b3_valid

        y_values = np.linspace(
            0.0,
            1.0,
            self.number_of_path_points,
            dtype=np.float64
        )

        left_path = None
        right_path = None

        if left_valid:
            left_coefficients = data[15:18]

            if np.all(np.isfinite(left_coefficients)):
                left_x = np.polyval(left_coefficients, y_values)
                left_path = np.column_stack((left_x, y_values))
            else:
                left_valid = False

        if right_valid:
            right_coefficients = data[18:21]

            if np.all(np.isfinite(right_coefficients)):
                right_x = np.polyval(right_coefficients, y_values)
                right_path = np.column_stack((right_x, y_values))
            else:
                right_valid = False

        return left_path, right_path, left_valid, right_valid

    def publish_path_data(
        self,
        left_path,
        right_path,
        left_valid,
        right_valid
    ):
        """
        Publish a fixed-size Float32MultiArray.

        Layout:
          [0]       left path validity (0 or 1)
          [1]       right path validity (0 or 1)
          [2:102]   50 left path points: x_pixel, y_normalized
          [102:202] 50 right path points: x_pixel, y_normalized

        Invalid paths are represented by zero-filled point slots.
        """
        msg = Float32MultiArray()

        data = [
            1.0 if left_valid else 0.0,
            1.0 if right_valid else 0.0
        ]

        for path, valid in (
            (left_path, left_valid),
            (right_path, right_valid)
        ):
            if valid and path is not None:
                for x_pixel, y_normalized in path:
                    data.extend([
                        float(x_pixel),
                        float(y_normalized)
                    ])
            else:
                data.extend([0.0] * (self.number_of_path_points * 2))

        msg.data = data
        self.image_paths_pub.publish(msg)

    def draw_path(
        self,
        image,
        path,
        roi_top,
        roi_height,
        color,
        label
    ):
        if path is None or len(path) < 2:
            return

        height, width = image.shape[:2]
        points = []

        for x_pixel, y_normalized in path:
            x = int(round(x_pixel))
            y = int(round(
                roi_top + y_normalized * (roi_height - 1)
            ))

            if 0 <= x < width and 0 <= y < height:
                points.append([x, y])

        if len(points) < 2:
            return

        points = np.asarray(points, dtype=np.int32)

        cv2.polylines(
            image,
            [points],
            isClosed=False,
            color=color,
            thickness=3,
            lineType=cv2.LINE_AA
        )

        # Mark the look-ahead end of the path (toward the top of the ROI).
        cv2.circle(
            image,
            tuple(points[0]),
            6,
            color,
            -1,
            lineType=cv2.LINE_AA
        )

        # Mark the near-vehicle end of the path (bottom of the ROI).
        cv2.circle(
            image,
            tuple(points[-1]),
            6,
            color,
            -1,
            lineType=cv2.LINE_AA
        )

        label_position = tuple(points[-1])
        cv2.putText(
            image,
            label,
            (label_position[0] + 8, label_position[1] - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            color,
            2,
            cv2.LINE_AA
        )

    def image_callback(self, msg):
        try:
            image = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )
        except Exception as error:
            self.get_logger().error(
                f'Could not convert debug image: {error}'
            )
            return

        output = image.copy()
        height, width = output.shape[:2]

        roi_top = int(height * self.roi_top_ratio)
        roi_bottom = int(height * self.roi_bottom_ratio)
        roi_height = roi_bottom - roi_top

        if roi_height < 2:
            self.get_logger().error('Configured ROI height is too small.')
            return

        left_path, right_path, left_valid, right_valid = (
            self.extract_paths()
        )

        if self.latest_boundary_data is None:
            status = 'Waiting for boundary data'
        elif left_valid != right_valid:
            status = 'Center line: VALID'
        else:
            status = (
                f'Left path: {"VALID" if left_valid else "INVALID"} | '
                f'Right path: {"VALID" if right_valid else "INVALID"}'
            )

        if left_valid != right_valid:
            center_path = left_path if left_valid else right_path
            self.draw_path(
                output,
                center_path,
                roi_top,
                roi_height,
                (0, 255, 0),
                'CENTER LINE'
            )
        else:
            # BGR colors: cyan for left path, magenta for right path.
            self.draw_path(
                output,
                left_path,
                roi_top,
                roi_height,
                (255, 255, 0),
                'LEFT PATH'
            )

            self.draw_path(
                output,
                right_path,
                roi_top,
                roi_height,
                (255, 0, 255),
                'RIGHT PATH'
            )

        cv2.putText(
            output,
            status,
            (15, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            2,
            cv2.LINE_AA
        )

        # Publish image-space path coordinates for later planning stages.
        self.publish_path_data(
            left_path,
            right_path,
            left_valid,
            right_valid
        )

        try:
            output_msg = self.bridge.cv2_to_imgmsg(
                output,
                encoding='bgr8'
            )
            output_msg.header = msg.header
            self.path_image_pub.publish(output_msg)
        except Exception as error:
            self.get_logger().error(
                f'Could not publish path image: {error}'
            )
            return

    def destroy_node(self):
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PathGenerator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
