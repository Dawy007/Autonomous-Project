"""Spawn the RC car in Gazebo Harmonic with its sensors bridged to ROS 2.

ros2 launch rc_car_description gazebo.launch.py [world:=<path.sdf>] [camera_tilt_deg:=20]
    [use_meshes:=true] [camera_hfov_deg:=82.15] [max_speed:=0.85] [rviz:=false] [x:=0 y:=0 yaw:=0]
Drive:  ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('rc_car_description')
    xacro_file = os.path.join(share, 'urdf', 'rc_car.urdf.xacro')
    lc = LaunchConfiguration

    xacro_args = ['use_meshes', 'camera_tilt_deg', 'camera_height_offset',
                  'ultrasonic_height_offset', 'camera_hfov_deg', 'max_speed', 'mesh_detail', 'camera_rate']
    defaults = {'use_meshes': 'true', 'camera_tilt_deg': '20.0',
                'camera_height_offset': '0.0', 'ultrasonic_height_offset': '0.0',
                'camera_hfov_deg': '82.15', 'max_speed': '0.85', 'mesh_detail': 'low', 'camera_rate': '30',
                'world': os.path.join(share, 'worlds', 'test_world.sdf'),
                'rviz': 'false', 'x': '0.0', 'y': '0.0', 'yaw': '0.0'}

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file] + sum(
            [[f' {a}:=', lc(a)] for a in xacro_args], [])),
        value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', lc('world')],
                          'on_exit_shutdown': 'true'}.items())

    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()] + [
            # lets Gazebo resolve package://rc_car_description/meshes/... when use_meshes:=true
            AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(share)),
            gazebo,
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'rc_car',
                            '-x', lc('x'), '-y', lc('y'), '-z', '0.02', '-Y', lc('yaw')]),
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'),
                              'use_sim_time': True}]),
            Node(package='rviz2', executable='rviz2', condition=IfCondition(lc('rviz')),
                 arguments=['-d', os.path.join(share, 'config', 'gazebo.rviz')],
                 parameters=[{'use_sim_time': True}]),
        ])
