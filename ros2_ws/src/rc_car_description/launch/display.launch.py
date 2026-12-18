"""View the RC car model in RViz, with sliders for the wheel and steering joints."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('rc_car_description')
    xacro_file = os.path.join(share, 'urdf', 'rc_car.urdf.xacro')
    args = ['use_meshes', 'camera_tilt_deg', 'camera_height_offset', 'ultrasonic_height_offset',
            'camera_hfov_deg', 'max_speed', 'mesh_detail']
    defaults = ['true', '20.0', '0.0', '0.0', '82.15', '0.85', 'low']
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file] + sum(
            [[f' {a}:=', LaunchConfiguration(a)] for a in args], [])),
        value_type=str)

    return LaunchDescription(
        [DeclareLaunchArgument(a, default_value=d) for a, d in zip(args, defaults)] + [
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': robot_description}]),
            Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
            Node(package='rviz2', executable='rviz2',
                 arguments=['-d', os.path.join(share, 'config', 'display.rviz')]),
        ])
