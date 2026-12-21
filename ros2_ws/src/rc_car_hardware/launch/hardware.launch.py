"""Car hardware drivers on the Raspberry Pi, plus the robot model (TF frames).

    ros2 launch rc_car_hardware hardware.launch.py [camera:=csi|usb] [camera_tilt_deg:=28.5] [use_meshes:=false]

Starts: motor_servo_driver, ultrasonic_node, camera_node, imu_node, and robot_state_publisher with
rc_car_description's URDF, so base_footprint, base_link, camera_link, camera_optical_frame, imu_link,
ultrasonic_sensor_frame and the wheel frames exist exactly as in the simulation.
camera_tilt_deg: the real camera's downward tilt (the CAD value is 20 deg; measure it on the car).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory('rc_car_description'), 'urdf', 'rc_car.urdf.xacro')
    lc = LaunchConfiguration
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file,
                 ' camera_tilt_deg:=', lc('camera_tilt_deg'),
                 ' camera_height_offset:=', lc('camera_height_offset'),
                 ' use_meshes:=', lc('use_meshes'),
                 ' mesh_detail:=low']),
        value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='csi',
                              description='csi: OV5647 wide camera (since 2026-12-21); usb: the old Kisonli webcam'),
        DeclareLaunchArgument('camera_tilt_deg', default_value='28.5',
                              description='real camera tilt, degrees down (CSI camera, calibrate_floor.py 2026-12-21; only for the RViz model, the driver corrects the picture itself)'),
        DeclareLaunchArgument('camera_height_offset', default_value='-0.024',
                              description='m; real lens 18.3 cm above the floor vs 20.7 cm in the CAD'),
        DeclareLaunchArgument('use_meshes', default_value='true',
                              description='meshes only matter for drawing the car in RViz'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}]),
        # servo_center_deg: straight-ahead trim from 2 m drives at 0.2 m/s (2026-12-17). Without
        # backlash compensation 90.0 -> 14.7 deg left, 88.1 -> 14.5 deg right. With 5 deg compensation
        # at 89.0: approach from left -10.3 deg, from right -7.9 deg (backlash removed, common drift
        # -9.1 deg = about 1 deg wheel right) -> 89.8 gave -8.2 deg (only 2 deg per servo deg), 91.0 gave +3.5 deg; rear wheels equal within 0.25 % -> 90.6 (interpolated, run-to-run scatter about +-2 deg)
        Node(package='rc_car_hardware', executable='motor_servo_driver', output='screen',
             parameters=[{'servo_center_deg': 90.6, 'cmd_timeout_s': 0.5,
                          # play in the steering linkage (wheel degrees), user estimate 2026-12-17
                          'steer_backlash_deg': 5.0}]),
        Node(package='rc_car_hardware', executable='ultrasonic_node', output='screen'),
        # 15 Hz, as in the simulation: the Pi 4 cannot run the camera at 30 Hz AND the team pipeline
        # Fixed short exposure (5 ms) + automatic gain holding the floor near 150/255: auto exposure picks
        # ~20 ms in a dim corridor and the tape blurs at 0.8 m/s (2026-12-19: one tape lost 39 % of the
        # time, the car stopped at 4.7 m); a fixed gain saturates in the brighter parts of the corridor.
        Node(package='rc_car_hardware', executable='csi_camera_node', output='screen',
             prefix='python3 -m rc_car_hardware.run_node',
             condition=LaunchConfigurationEquals('camera', 'csi')),
        # Old USB webcam:
        Node(package='rc_car_hardware', executable='camera_node', output='screen',
             condition=LaunchConfigurationEquals('camera', 'usb'),
             parameters=[{'publish_every': 2, 'auto_exposure': False, 'exposure_time': 50, 'gain': 64,
                          'auto_gain_target': 150}]),
        # IMU at 50 Hz: the EKF updates at 30 Hz, so 100 Hz only cost CPU
        Node(package='rc_car_hardware', executable='imu_node', output='screen',
             parameters=[{'rate_hz': 50.0}]),
    ])
