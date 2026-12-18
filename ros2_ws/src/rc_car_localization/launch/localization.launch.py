"""Wheel odometry + EKF (wheel encoders and MPU6050 gyro) -> /odometry/filtered.

    ros2 launch rc_car_localization localization.launch.py
        [use_sim_time:=true] [base_frame:=base_footprint] [imu_static_tf:=false] [steering_bias_deg:=0.0]

On the real car:  use_sim_time:=false publish_tf:=true

Needs /joint_states (wheel rates, steering angles) and /imu.
For a URDF without imu_link (team Isaac Sim car, root link base_link) use
    base_frame:=base_link imu_static_tf:=true
which publishes base_link -> imu_link (0, 0, 0.025 m, yaw 180 deg) itself.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('rc_car_localization'), 'config', 'ekf.yaml')
    lc = LaunchConfiguration
    sim = ParameterValue(lc('use_sim_time'), value_type=bool)
    base = lc('base_frame')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('base_frame', default_value='base_footprint',
                              description='car frame: base_footprint (our URDF) or base_link (team URDF)'),
        DeclareLaunchArgument('imu_static_tf', default_value='false',
                              description='publish base_frame -> imu_link here (URDF without imu_link)'),
        DeclareLaunchArgument('wheel_velocity_sign', default_value='1.0',
                              description='-1.0 if driving forward makes the odometry go backward'),
        DeclareLaunchArgument('publish_tf', default_value='false',
                              description='true on the real car: the EKF publishes odom -> base frame'),
        DeclareLaunchArgument('steering_bias_deg', default_value='0.0',
                              description='experiment: add a steering calibration error to the wheel odometry'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='imu_static_tf',
             condition=IfCondition(lc('imu_static_tf')),
             arguments=['--x', '0', '--y', '0', '--z', '0.025', '--yaw', '3.14159265',
                        '--frame-id', base, '--child-frame-id', 'imu_link'],
             parameters=[{'use_sim_time': sim}]),
        Node(package='rc_car_localization', executable='wheel_odometry', output='screen',
             parameters=[{'use_sim_time': sim, 'base_frame': base,
                          'wheel_velocity_sign': ParameterValue(lc('wheel_velocity_sign'), value_type=float),
                          'steering_bias_deg': ParameterValue(lc('steering_bias_deg'), value_type=float)}]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
             parameters=[cfg, {'use_sim_time': sim, 'base_link_frame': base,
                                'publish_tf': ParameterValue(lc('publish_tf'), value_type=bool)}]),
    ])
