"""Demo: the team's RC car on the Task 2 track in Gazebo, with RViz and a live IMU plot.

    ros2 launch rc_car_description demo.launch.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard     # second terminal: drive

Opens: Gazebo (track: 10 m, two 0.40 m lanes, boxes at 4 m right and 8 m left),
RViz (car, camera image, ultrasonic beam hits, IMU axes and acceleration, odometry trail)
and rqt_plot (IMU yaw rate and forward acceleration).
Rendering is software (Mesa llvmpipe): in WSL the D3D12 GPU path crashes Gazebo's GUI.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rc_car_description')
    lc = LaunchConfiguration

    return LaunchDescription([
        DeclareLaunchArgument('track', default_value='task2', description='task1 (single lane) or task2 (two lanes, boxes)'),
        DeclareLaunchArgument('camera_tilt_deg', default_value='20.0'),
        DeclareLaunchArgument('camera_hfov_deg', default_value='82.15'),
        DeclareLaunchArgument('camera_height_offset', default_value='0.0',
                              description='m added to the CAD camera height (real car: -0.052)'),
        DeclareLaunchArgument('use_meshes', default_value='true'),
        DeclareLaunchArgument('mesh_detail', default_value='low', description='low (fast) or full CAD meshes'),
        DeclareLaunchArgument('plot', default_value='false', description='true: open rqt_plot of the IMU (costs about one CPU core)'),
        DeclareLaunchArgument('camera_rate', default_value='15', description='camera Hz (15 keeps the demo smooth on CPU rendering)'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(share, 'config', 'demo.rviz'),
                              description='RViz layout file'),
        DeclareLaunchArgument('gazebo_gui', default_value='true', description='false: run Gazebo without its window (faster)'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'gazebo.launch.py')),
            launch_arguments={
                'world': [PythonExpression(["'' if '", lc('gazebo_gui'), "' == 'true' else '-s --headless-rendering '"]),
                          os.path.join(share, 'worlds', ''), lc('track'), '_track.sdf'],
                'camera_tilt_deg': lc('camera_tilt_deg'),
                'camera_hfov_deg': lc('camera_hfov_deg'),
                'camera_height_offset': lc('camera_height_offset'),
                'use_meshes': lc('use_meshes'),
                'mesh_detail': lc('mesh_detail'),
                'camera_rate': lc('camera_rate'),
                'rviz': 'false',
                'x': '0.0', 'y': '0.0', 'yaw': '0.0',
            }.items()),

        Node(package='rviz2', executable='rviz2', name='rviz_demo',
             arguments=['-d', lc('rviz_config')],
             parameters=[{'use_sim_time': True}]),

        Node(package='rqt_plot', executable='rqt_plot', name='imu_plot',
             condition=IfCondition(lc('plot')),
             arguments=['/imu/angular_velocity/z', '/imu/linear_acceleration/x']),
    ])
