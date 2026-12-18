"""RViz overlay for the autonomy demo: the track and a live status label over the car.

Publishes /visualization/overlay (visualization_msgs/MarkerArray):
  - track: the black tapes, start/finish lines and boxes, in the odom frame (the car spawns at
    the world origin, so odom = world at the start). Same geometry as the Gazebo worlds.
  - status: text above the car: lane-manager state, speed, steering, range reading.
    Red while an obstacle is confirmed or a lane change is running.
"""
import math

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import Bool, ColorRGBA, Float32, String
from visualization_msgs.msg import Marker, MarkerArray

TRACKS = {
    'task2': {'tapes': [-0.20, 0.20, 0.60], 'boxes': [(4.15, 0.0), (8.15, 0.40)], 'lines_y': 0.20, 'lines_w': 0.80},
    'task1': {'tapes': [-0.20, 0.20], 'boxes': [], 'lines_y': 0.0, 'lines_w': 0.40},
}


def rgba(r, g, b, a=1.0):
    return ColorRGBA(r=r, g=g, b=b, a=a)


class Overlay(Node):
    def __init__(self):
        super().__init__('rviz_overlay')
        self.declare_parameter('track', 'task2')
        self.declare_parameter('frame', 'odom')
        self.track = TRACKS.get(self.get_parameter('track').value, TRACKS['task2'])
        self.frame = self.get_parameter('frame').value
        self.state, self.speed, self.steer, self.dist, self.obst = 'waiting', 0.0, 0.0, math.inf, False
        self.create_subscription(String, '/lane_planning/behavior_state', lambda m: setattr(self, 'state', m.data), 10)
        self.create_subscription(Bool, '/obstacle_detected', lambda m: setattr(self, 'obst', m.data), 10)
        self.create_subscription(Float32, '/obstacle_distance', lambda m: setattr(self, 'dist', m.data), 10)
        self.create_subscription(AckermannDriveStamped, '/ackermann_cmd', self.on_cmd, 10)
        self.pub = self.create_publisher(MarkerArray, '/visualization/overlay', 10)
        self.create_timer(0.2, self.publish)

    def on_cmd(self, m):
        self.speed, self.steer = m.drive.speed, m.drive.steering_angle

    def marker(self, ns, mid, mtype, frame=None):
        mk = Marker()
        mk.header.frame_id = frame or self.frame
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = ns, mid, mtype, Marker.ADD
        mk.pose.orientation.w = 1.0
        return mk

    def track_markers(self):
        out = []
        for i, y in enumerate(self.track['tapes']):
            mk = self.marker('track_tapes', i, Marker.CUBE)
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = 5.5, y, 0.001
            mk.scale.x, mk.scale.y, mk.scale.z = 11.0, 0.02, 0.002
            mk.color = rgba(0.02, 0.02, 0.02)
            out.append(mk)
        for i, x in enumerate((0.0, 10.0)):
            mk = self.marker('track_lines', i, Marker.CUBE)
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = x, self.track['lines_y'], 0.001
            mk.scale.x, mk.scale.y, mk.scale.z = 0.02, self.track['lines_w'], 0.002
            mk.color = rgba(0.95, 0.95, 0.95)
            out.append(mk)
        for i, (x, y) in enumerate(self.track['boxes']):
            mk = self.marker('track_boxes', i, Marker.CUBE)
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = x, y, 0.125
            mk.scale.x, mk.scale.y, mk.scale.z = 0.30, 0.30, 0.25
            mk.color = rgba(0.72, 0.52, 0.30, 0.85)
            out.append(mk)
        return out

    def publish(self):
        arr = MarkerArray()
        arr.markers.extend(self.track_markers())
        alert = self.obst or self.state.startswith('CHANGE') or self.state == 'EMERGENCY_STOP'
        mk = self.marker('status', 0, Marker.TEXT_VIEW_FACING, frame='base_footprint')
        mk.pose.position.z = 0.42
        mk.scale.z = 0.07
        mk.color = rgba(1.0, 0.25, 0.3) if alert else rgba(1.0, 1.0, 1.0)
        rng = 'clear' if not math.isfinite(self.dist) else f'{self.dist:.2f} m'
        mk.text = (f'{self.state}\n{self.speed:.2f} m/s   steer {math.degrees(self.steer):+.1f} deg\n'
                   f'range {rng}{"   OBSTACLE" if self.obst else ""}')
        arr.markers.append(mk)
        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = Overlay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
