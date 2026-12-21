#!/usr/bin/env python3
import math

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge

from std_msgs.msg import Float32MultiArray
from sensor_msgs.msg import CameraInfo, Image
from nav_msgs.msg import Path
from geometry_msgs.msg import Point, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray


class PathConverter(Node):
    """
    Convert image-space lane centerlines into ground-plane paths in base_link
    and visualize points every fixed distance along each path.

    Inputs:
      /lane_planning/image_paths : Float32MultiArray
      /camera/image_raw          : sensor_msgs/Image

    Outputs:
      /lane_planning/left_path  : nav_msgs/Path
      /lane_planning/right_path : nav_msgs/Path
      /lane_planning/path_distance_image : sensor_msgs/Image

    The visualization can also be shown in a local OpenCV window.

    Input array:
      [0] left validity, [1] right validity
      then N (u_pixel, y_normalized) left points
      then N (u_pixel, y_normalized) right points

    Assumptions:
      base_link +X forward, +Y left, +Z up
      camera optical axis points forward (+X)
      image right corresponds to vehicle right (-Y)
      camera has zero roll; pitch is set by camera_pitch_deg
      (0 = level, positive = optical axis tilted down)
    """

    def __init__(self):
        super().__init__('path_converter')

        # Must match path_generator.py.
        self.declare_parameter('number_of_path_points', 50)
        self.declare_parameter('roi_top_ratio', 0.52)
        self.declare_parameter('roi_bottom_ratio', 0.98)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('visualization_frame_id', 'viz_base_link')

        # Reference render-product dimensions used to calculate intrinsics.
        self.declare_parameter('calibration_image_width', 1920)
        self.declare_parameter('calibration_image_height', 1080)

        self.declare_parameter('focal_length_mm', 2.8)
        self.declare_parameter('horizontal_aperture_mm', 4.8)
        self.declare_parameter('vertical_aperture_mm', 2.7)

        # Camera position relative to base_link, in meters.
        self.declare_parameter('camera_forward_offset', 0.20752)
        self.declare_parameter('camera_lateral_offset', 0.0)
        self.declare_parameter('camera_height', 0.2)
        # Downward tilt of the optical axis, degrees (0 = level).
        self.declare_parameter('camera_pitch_deg', 0.0)

        self.declare_parameter('minimum_forward_distance', 0.05)
        self.declare_parameter('maximum_forward_distance', 15.0)
        self.declare_parameter('path_backward_extension_m', 0.45)
        self.declare_parameter('path_extension_point_spacing_m', 0.05)

        # Visualization.
        self.declare_parameter('sample_spacing_m', 0.20)
        self.declare_parameter('show_window', True)
        self.declare_parameter('window_name', 'Lane Paths - 20 cm Distance Markers')
        self.declare_parameter('publish_visualization', True)
        self.declare_parameter(
            'image_paths_topic', '/lane_planning/image_paths'
        )
        self.declare_parameter('camera_image_topic', '/camera/image_raw')
        # Without visualization: read the picture size here instead ('' = from the pictures).
        self.declare_parameter('camera_info_topic', '')
        self.camera_info_topic = str(self.get_parameter('camera_info_topic').value)
        self.declare_parameter('left_path_topic', '/lane_planning/left_path')
        self.declare_parameter('right_path_topic', '/lane_planning/right_path')
        self.declare_parameter(
            'path_distance_image_topic',
            '/lane_planning/path_distance_image',
        )
        self.declare_parameter(
            'boundaries_topic', '/lane_perception/boundaries'
        )
        self.declare_parameter(
            'lane_markers_topic', '/visualization/camera_lanes'
        )

        self.image_paths_topic = str(
            self.get_parameter('image_paths_topic').value
        )
        self.camera_image_topic = str(
            self.get_parameter('camera_image_topic').value
        )
        self.left_path_topic = str(
            self.get_parameter('left_path_topic').value
        )
        self.right_path_topic = str(
            self.get_parameter('right_path_topic').value
        )
        self.path_distance_image_topic = str(
            self.get_parameter('path_distance_image_topic').value
        )

        self.n = int(self.get_parameter('number_of_path_points').value)
        self.roi_top_ratio = float(self.get_parameter('roi_top_ratio').value)
        self.roi_bottom_ratio = float(
            self.get_parameter('roi_bottom_ratio').value
        )
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.visualization_frame_id = str(
            self.get_parameter('visualization_frame_id').value
        )
        self.boundaries_topic = str(
            self.get_parameter('boundaries_topic').value
        )
        self.lane_markers_topic = str(
            self.get_parameter('lane_markers_topic').value
        )

        self.calibration_width = int(
            self.get_parameter('calibration_image_width').value
        )
        self.calibration_height = int(
            self.get_parameter('calibration_image_height').value
        )

        focal = float(self.get_parameter('focal_length_mm').value)
        aperture_x = float(
            self.get_parameter('horizontal_aperture_mm').value
        )
        aperture_y = float(
            self.get_parameter('vertical_aperture_mm').value
        )

        self.camera_x = float(
            self.get_parameter('camera_forward_offset').value
        )
        self.camera_y = float(
            self.get_parameter('camera_lateral_offset').value
        )
        self.camera_height = float(
            self.get_parameter('camera_height').value
        )
        self.camera_pitch = math.radians(float(
            self.get_parameter('camera_pitch_deg').value
        ))
        self.cos_pitch = math.cos(self.camera_pitch)
        self.sin_pitch = math.sin(self.camera_pitch)
        self.min_forward = float(
            self.get_parameter('minimum_forward_distance').value
        )
        self.max_forward = float(
            self.get_parameter('maximum_forward_distance').value
        )
        self.path_backward_extension = max(
            0.0,
            float(self.get_parameter('path_backward_extension_m').value),
        )
        self.path_extension_point_spacing = max(
            0.01,
            float(
                self.get_parameter('path_extension_point_spacing_m').value
            ),
        )

        self.sample_spacing = float(
            self.get_parameter('sample_spacing_m').value
        )
        self.show_window = bool(self.get_parameter('show_window').value)
        self.window_name = str(self.get_parameter('window_name').value)
        self.publish_visualization = bool(
            self.get_parameter('publish_visualization').value
        )

        if self.n < 2:
            raise ValueError('number_of_path_points must be at least 2')
        if self.calibration_width <= 0 or self.calibration_height <= 0:
            raise ValueError('Calibration image dimensions must be positive')
        if not (0.0 <= self.roi_top_ratio < self.roi_bottom_ratio <= 1.0):
            raise ValueError('Invalid ROI ratios')
        if focal <= 0.0 or aperture_x <= 0.0 or aperture_y <= 0.0:
            raise ValueError('Camera focal length and apertures must be positive')
        if self.camera_height <= 0.0:
            raise ValueError('Camera height must be positive')
        if self.max_forward <= self.min_forward:
            raise ValueError('Maximum forward distance must exceed minimum')
        if self.sample_spacing <= 0.0:
            raise ValueError('sample_spacing_m must be positive')

        # Intrinsics in the calibration image resolution.
        fx_cal = focal / aperture_x * self.calibration_width
        fy_cal = focal / aperture_y * self.calibration_height
        cx_cal = (self.calibration_width - 1.0) / 2.0
        cy_cal = (self.calibration_height - 1.0) / 2.0

        # These are scaled to the actual incoming camera image dimensions
        # in camera_callback(), in case the stream resolution differs.
        self.fx_cal = fx_cal
        self.fy_cal = fy_cal
        self.cx_cal = cx_cal
        self.cy_cal = cy_cal
        self.image_width = self.calibration_width
        self.image_height = self.calibration_height
        self.fx = fx_cal
        self.fy = fy_cal
        self.cx = cx_cal
        self.cy = cy_cal

        self.roi_top = int(self.image_height * self.roi_top_ratio)
        self.roi_bottom = int(self.image_height * self.roi_bottom_ratio)
        self.roi_height = self.roi_bottom - self.roi_top

        self.bridge = CvBridge()
        self.latest_camera_image = None
        self.latest_boundary_data = None
        self.latest_left_path = None
        self.latest_right_path = None
        self.left_valid = False
        self.right_valid = False
        self.window_created = False

        self.path_sub = self.create_subscription(
            Float32MultiArray,
            self.image_paths_topic,
            self.image_paths_callback,
            10
        )
        if self.camera_info_topic and not (self.publish_visualization or self.show_window):
            # Only the picture size is needed: take it from the small CameraInfo message, not from
            # every full picture (0.7 MB each). camera_callback reads just width and height then.
            self.camera_sub = self.create_subscription(
                CameraInfo, self.camera_info_topic, self.camera_callback, 10
            )
        else:
            self.camera_sub = self.create_subscription(
                Image,
                self.camera_image_topic,
                self.camera_callback,
                5
            )

        self.left_pub = self.create_publisher(
            Path, self.left_path_topic, 10
        )
        self.right_pub = self.create_publisher(
            Path, self.right_path_topic, 10
        )
        self.visualization_pub = self.create_publisher(
            Image, self.path_distance_image_topic, 5
        )
        self.lane_markers_pub = self.create_publisher(
            MarkerArray, self.lane_markers_topic, 10
        )
        self.boundaries_sub = self.create_subscription(
            Float32MultiArray,
            self.boundaries_topic,
            self.boundaries_callback,
            10,
        )

        self.get_logger().info('Path Converter initialized.')
        self.get_logger().info(
            f'Camera offset: X={self.camera_x:.3f}m, '
            f'Y={self.camera_y:.3f}m, height={self.camera_height:.3f}m, '
            f'pitch={math.degrees(self.camera_pitch):.1f} deg down'
        )
        self.get_logger().info(
            f'Distance markers every {self.sample_spacing:.2f} m.'
        )
        self.get_logger().info(
            'Waiting for /lane_planning/image_paths and /camera/image_raw.'
        )

        if self.show_window:
            try:
                cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
                self.window_created = True
            except cv2.error as error:
                self.get_logger().error(
                    f'Could not create OpenCV window: {error}. '
                    'Set show_window:=false and use rqt_image_view.'
                )
                self.show_window = False

    def update_intrinsics_for_image(self, width, height):
        """Scale calibrated intrinsics to the actual camera image size."""
        sx = width / float(self.calibration_width)
        sy = height / float(self.calibration_height)

        self.fx = self.fx_cal * sx
        self.fy = self.fy_cal * sy
        self.cx = self.cx_cal * sx
        self.cy = self.cy_cal * sy

        self.image_width = width
        self.image_height = height
        self.roi_top = int(height * self.roi_top_ratio)
        self.roi_bottom = int(height * self.roi_bottom_ratio)
        self.roi_height = self.roi_bottom - self.roi_top

    def boundaries_callback(self, msg):
        if len(msg.data) != 21:
            return
        self.latest_boundary_data = np.asarray(msg.data, dtype=np.float64)
        if self.publish_visualization:          # RViz markers only (saves CPU on the car when off)
            self.publish_lane_markers()

    def publish_lane_markers(self):
        data = self.latest_boundary_data
        if data is None:
            return

        marker_specs = []
        boundary_colors = (
            (1.0, 0.25, 0.18),
            (1.0, 0.78, 0.12),
            (0.18, 0.62, 1.0),
        )
        for index, name in enumerate(('B1', 'B2', 'B3')):
            marker_specs.append((
                index,
                'camera_boundaries',
                name,
                data[index] >= 0.5,
                data[6 + 3 * index:9 + 3 * index],
                0.012,
                boundary_colors[index],
            ))

        marker_specs.extend((
            (
                0,
                'camera_lane_centers',
                'left center',
                data[0] >= 0.5 and data[1] >= 0.5,
                data[15:18],
                0.03,
                (0.15, 1.0, 0.35),
            ),
            (
                1,
                'camera_lane_centers',
                'right center',
                data[1] >= 0.5 and data[2] >= 0.5,
                data[18:21],
                0.03,
                (1.0, 0.22, 0.82),
            ),
        ))

        marker_array = MarkerArray()
        for marker_id, namespace, label, valid, coefficients, line_width, color in marker_specs:
            marker = Marker()
            marker.header.frame_id = self.visualization_frame_id
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = namespace
            marker.id = marker_id
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD if valid else Marker.DELETE
            marker.pose.orientation.w = 1.0
            marker.scale.x = line_width
            marker.color.r, marker.color.g, marker.color.b = color
            marker.color.a = 1.0
            marker.text = label

            if valid and np.all(np.isfinite(coefficients)):
                for y_normalized in np.linspace(0.0, 1.0, self.n):
                    u = float(np.polyval(coefficients, y_normalized))
                    point_xy = self.image_point_to_vehicle(u, y_normalized)
                    if point_xy is None:
                        continue
                    point = Point()
                    point.x, point.y = point_xy
                    point.z = 0.015
                    marker.points.append(point)

            if len(marker.points) < 2:
                marker.action = Marker.DELETE
            marker_array.markers.append(marker)

        self.lane_markers_pub.publish(marker_array)

    def image_point_to_vehicle(self, u, y_normalized):
        """Project a ground pixel into the vehicle frame."""
        v = self.roi_top + y_normalized * (self.roi_height - 1)

        # Normalised ray (x right, y down, z along the optical axis),
        # rotated into a level frame by the camera pitch.
        ray_x = (u - self.cx) / self.fx
        ray_y = (v - self.cy) / self.fy
        ray_down = ray_y * self.cos_pitch + self.sin_pitch
        # The ray must point below the horizon to hit the ground.
        if ray_down <= 1e-6:
            return None

        scale = self.camera_height / ray_down
        forward_from_camera = scale * (
            self.cos_pitch - ray_y * self.sin_pitch
        )
        forward_vehicle = self.camera_x + forward_from_camera

        if not math.isfinite(forward_vehicle):
            return None
        if not (self.min_forward <= forward_vehicle <= self.max_forward):
            return None

        # Image right maps to vehicle -Y.
        lateral_from_camera = -ray_x * scale
        lateral_vehicle = self.camera_y + lateral_from_camera

        if not math.isfinite(lateral_vehicle):
            return None

        return forward_vehicle, lateral_vehicle

    def vehicle_point_to_image(self, forward, lateral):
        """Project a base_link ground point back into the camera image."""
        forward_from_camera = forward - self.camera_x
        lateral_from_camera = lateral - self.camera_y

        # Ground point in camera coordinates (z along the tilted axis).
        depth = (
            forward_from_camera * self.cos_pitch
            + self.camera_height * self.sin_pitch
        )
        if depth <= 0.001:
            return None
        down = (
            self.camera_height * self.cos_pitch
            - forward_from_camera * self.sin_pitch
        )

        u = self.cx - self.fx * lateral_from_camera / depth
        v = self.cy + self.fy * down / depth

        if not (math.isfinite(u) and math.isfinite(v)):
            return None

        if not (0 <= u < self.image_width and 0 <= v < self.image_height):
            return None

        return int(round(u)), int(round(v))

    def convert_path(self, values, valid, stamp):
        result = Path()
        result.header.stamp = stamp
        result.header.frame_id = self.frame_id

        if not valid or len(values) != 2 * self.n:
            return result

        # The generator publishes far-to-near. Reverse for near-to-far.
        for point_index in range(self.n - 1, -1, -1):
            i = 2 * point_index
            u = float(values[i])
            y_normalized = float(values[i + 1])

            if not math.isfinite(u) or not math.isfinite(y_normalized):
                continue
            if not (0.0 <= u < self.image_width):
                continue
            if not (0.0 <= y_normalized <= 1.0):
                continue

            point = self.image_point_to_vehicle(u, y_normalized)
            if point is None:
                continue

            forward, lateral = point
            pose = PoseStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = self.frame_id
            pose.pose.position.x = forward
            pose.pose.position.y = lateral
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            result.poses.append(pose)

        if len(result.poses) < 2:
            result.poses.clear()
        elif self.path_backward_extension > 0.0:
            result.poses = self.extend_path_backwards(result.poses)

        return result

    def extend_path_backwards(self, poses):
        """Extrapolate the near path tangent behind the closest camera point."""
        nearest = poses[0].pose.position
        next_point = poses[1].pose.position
        tangent_x = float(next_point.x - nearest.x)
        tangent_y = float(next_point.y - nearest.y)
        tangent_length = math.hypot(tangent_x, tangent_y)
        if tangent_length <= 1e-6:
            return poses

        tangent_x /= tangent_length
        tangent_y /= tangent_length
        sample_count = int(math.ceil(
            self.path_backward_extension
            / self.path_extension_point_spacing
        ))
        extended_poses = []

        for sample_index in range(sample_count, 0, -1):
            distance = min(
                sample_index * self.path_extension_point_spacing,
                self.path_backward_extension,
            )
            pose = PoseStamped()
            pose.header = poses[0].header
            pose.pose.position.x = nearest.x - tangent_x * distance
            pose.pose.position.y = nearest.y - tangent_y * distance
            pose.pose.position.z = nearest.z
            pose.pose.orientation = poses[0].pose.orientation
            extended_poses.append(pose)

        return extended_poses + poses

    def sample_path_every_distance(self, path_msg):
        """
        Interpolate path points at 0, spacing, 2*spacing, ... meters
        measured along the polyline from its nearest point.
        """
        if path_msg is None or len(path_msg.poses) < 2:
            return []

        points = [
            (pose.pose.position.x, pose.pose.position.y)
            for pose in path_msg.poses
        ]

        cumulative = [0.0]
        for i in range(1, len(points)):
            dx = points[i][0] - points[i - 1][0]
            dy = points[i][1] - points[i - 1][1]
            cumulative.append(cumulative[-1] + math.hypot(dx, dy))

        total_length = cumulative[-1]
        if total_length <= 0.0:
            return []

        samples = []
        distances = [0.0]
        next_distance = self.sample_spacing
        while next_distance <= total_length + 1e-9:
            distances.append(next_distance)
            next_distance += self.sample_spacing

        segment_index = 0
        for distance in distances:
            while (
                segment_index < len(cumulative) - 2
                and cumulative[segment_index + 1] < distance
            ):
                segment_index += 1

            segment_start = cumulative[segment_index]
            segment_end = cumulative[segment_index + 1]
            segment_length = segment_end - segment_start

            if segment_length <= 1e-9:
                ratio = 0.0
            else:
                ratio = (distance - segment_start) / segment_length

            x0, y0 = points[segment_index]
            x1, y1 = points[segment_index + 1]

            x = x0 + ratio * (x1 - x0)
            y = y0 + ratio * (y1 - y0)
            samples.append((distance, x, y))

        return samples

    def draw_sampled_path(self, image, path_msg, color, label):
        samples = self.sample_path_every_distance(path_msg)
        if not samples:
            cv2.putText(
                image,
                f'{label}: no valid path',
                (20, 70 if label == 'LEFT' else 105),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                color,
                2,
                cv2.LINE_AA
            )
            return

        visible_count = 0

        for distance, forward, lateral in samples:
            pixel = self.vehicle_point_to_image(forward, lateral)
            if pixel is None:
                continue

            u, v = pixel
            visible_count += 1

            cv2.circle(
                image, (u, v), 7, color, -1, lineType=cv2.LINE_AA
            )
            cv2.circle(
                image, (u, v), 9, (255, 255, 255), 1,
                lineType=cv2.LINE_AA
            )

            text = f'{distance:.1f} m'
            text_x = min(max(u + 10, 5), self.image_width - 110)
            text_y = min(max(v - 10, 22), self.image_height - 5)

            cv2.putText(
                image,
                text,
                (text_x, text_y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 0, 0),
                3,
                cv2.LINE_AA
            )
            cv2.putText(
                image,
                text,
                (text_x, text_y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                color,
                1,
                cv2.LINE_AA
            )

        total_length = samples[-1][0]
        status_y = 70 if label == 'LEFT' else 105
        cv2.putText(
            image,
            f'{label}: {total_length:.2f} m | '
            f'{visible_count}/{len(samples)} markers visible',
            (20, status_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            color,
            2,
            cv2.LINE_AA
        )

    def render_visualization(self):
        if self.latest_camera_image is None:
            return

        output = self.latest_camera_image.copy()

        if self.latest_left_path is not None:
            self.draw_sampled_path(
                output,
                self.latest_left_path,
                (0, 255, 0),
                'LEFT'
            )

        if self.latest_right_path is not None:
            self.draw_sampled_path(
                output,
                self.latest_right_path,
                (255, 0, 255),
                'RIGHT'
            )

        cv2.putText(
            output,
            'Markers are spaced every 0.20 m along each path',
            (20, 35),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            2,
            cv2.LINE_AA
        )

        if self.publish_visualization:
            try:
                image_msg = self.bridge.cv2_to_imgmsg(
                    output, encoding='bgr8'
                )
                image_msg.header.stamp = self.get_clock().now().to_msg()
                image_msg.header.frame_id = 'camera_center_render_frame'
                self.visualization_pub.publish(image_msg)
            except Exception as error:
                self.get_logger().error(
                    f'Could not publish visualization image: {error}'
                )

        if self.show_window:
            try:
                cv2.imshow(self.window_name, output)
                cv2.waitKey(1)
            except cv2.error as error:
                self.get_logger().error(
                    f'OpenCV display failed: {error}. '
                    'Use the ROS image topic with rqt_image_view instead.'
                )
                self.show_window = False

    def camera_callback(self, msg):
        # Without visualization only the image size is needed (for the intrinsics), and it is in
        # the message header: skip converting every frame (saves CPU on the car's Raspberry Pi).
        if not self.publish_visualization and not self.show_window:
            if msg.width != self.image_width or msg.height != self.image_height:
                self.update_intrinsics_for_image(msg.width, msg.height)
            return
        try:
            image = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            )
        except Exception as error:
            self.get_logger().error(
                f'Could not convert camera image: {error}'
            )
            return

        height, width = image.shape[:2]

        if width != self.image_width or height != self.image_height:
            self.update_intrinsics_for_image(width, height)

        self.latest_camera_image = image
        self.render_visualization()

    def image_paths_callback(self, msg):
        expected_length = 2 + 4 * self.n
        if len(msg.data) != expected_length:
            self.get_logger().warning(
                f'Expected {expected_length} values, got {len(msg.data)}. '
                'Check number_of_path_points in both nodes.'
            )
            return

        n = self.n
        self.left_valid = float(msg.data[0]) >= 0.5
        self.right_valid = float(msg.data[1]) >= 0.5

        left_values = msg.data[2:2 + 2 * n]
        right_values = msg.data[2 + 2 * n:2 + 4 * n]
        stamp = self.get_clock().now().to_msg()

        self.latest_left_path = self.convert_path(
            left_values, self.left_valid, stamp
        )
        self.latest_right_path = self.convert_path(
            right_values, self.right_valid, stamp
        )

        self.left_pub.publish(self.latest_left_path)
        self.right_pub.publish(self.latest_right_path)

        self.render_visualization()

    def destroy_node(self):
        if self.window_created:
            try:
                cv2.destroyWindow(self.window_name)
                cv2.waitKey(1)
            except cv2.error:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PathConverter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
