"""The team's autonomous pipeline driving the rc_car model on the Task 2 track in Gazebo.

    ros2 launch team_sim_bridge autonomy.launch.py

Starts rc_car_description/demo.launch.py with a level camera (the team's path_converter assumes
pitch 0) and an 81.2 deg field of view (2.8 mm lens on a 4.8 mm sensor, as in the team YAML),
the team's eight nodes with their own autonomous_params.yaml plus config/gazebo_overrides.yaml,
and two adapters: /ackermann_cmd -> /cmd_vel and /ultrasonic/scan -> /obstacle_distance.

Also starts the localization (wheel odometry + IMU EKF, rc_car_localization) and an RViz view with
the track, lane paths, the Pure Pursuit target, a status label and the EKF vs ground-truth trails.

    odom_source:=ekf      (default) the pipeline's speed feedback and look-ahead use /odometry/filtered
    odom_source:=gazebo   they use the Gazebo drive plugin's /odom, as in the earlier runs
    localization:=false   no EKF (forces odom_source gazebo)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    car = get_package_share_directory('rc_car_description')
    team_cfg = os.path.join(get_package_share_directory('autonomous_control'), 'config', 'autonomous_params.yaml')
    override = os.path.join(get_package_share_directory('team_sim_bridge'), 'config', 'gazebo_overrides.yaml')
    lc = LaunchConfiguration

    def team_nodes(context):
        params = [team_cfg, override]
        extra = lc('extra_params').perform(context)
        if extra:
            params.append(extra)          # tuning file layered on top (sweeps, experiments)
        use_ekf = (lc('odom_source').perform(context) == 'ekf'
                   and lc('localization').perform(context) == 'true')
        params.append({'odom_topic': '/odometry/filtered' if use_ekf else '/odom'})
        return [
        Node(package='autonomous_perception', executable='lane_preprocessing', parameters=params, output='screen'),
        Node(package='autonomous_control', executable='path_generator', parameters=params),
        Node(package='autonomous_control', executable='path_converter', parameters=params),
        Node(package='autonomous_control', executable='obstacle_detector', parameters=params, output='screen'),
        Node(package='autonomous_control', executable='lane_manager', parameters=params, output='screen'),
        Node(package='autonomous_control', executable='pure_pursuit', parameters=params),
        Node(package='autonomous_control', executable='speed_control', parameters=params),
        Node(package='team_sim_bridge', executable='ackermann_to_twist', parameters=[{'use_sim_time': True}]),
        Node(package='team_sim_bridge', executable='scan_to_distance', parameters=[{'use_sim_time': True}]),
        Node(package='team_sim_bridge', executable='rviz_overlay',
             parameters=[{'use_sim_time': True, 'track': lc('track').perform(context)}]),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('track', default_value='task2', description='task1 or task2'),
        DeclareLaunchArgument('localization', default_value='true', description='start wheel odometry + IMU EKF'),
        DeclareLaunchArgument('odom_source', default_value='ekf', description='ekf or gazebo: odometry the pipeline uses'),
        DeclareLaunchArgument('extra_params', default_value='', description='optional YAML layered on top of the team settings'),
        # Simulated camera; defaults = the team's level Isaac-like camera. The real car's camera:
        # camera_hfov_deg:=47.2 camera_tilt_deg:=8.9 camera_height_offset:=-0.052 (+ real_camera_sim.yaml)
        DeclareLaunchArgument('camera_hfov_deg', default_value='81.2'),
        DeclareLaunchArgument('camera_tilt_deg', default_value='0.0'),
        DeclareLaunchArgument('camera_height_offset', default_value='0.0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(car, 'launch', 'demo.launch.py')),
            launch_arguments={'camera_tilt_deg': lc('camera_tilt_deg'), 'camera_hfov_deg': lc('camera_hfov_deg'),
                              'camera_height_offset': lc('camera_height_offset'), 'gazebo_gui': lc('gazebo_gui'),
                              'track': lc('track'),
                              'rviz_config': os.path.join(get_package_share_directory('team_sim_bridge'),
                                                          'config', 'autonomy.rviz')}.items()),
        # localization: EKF fusing wheel odometry and the IMU gyro -> /odometry/filtered
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('rc_car_localization'),
                                                       'launch', 'localization.launch.py')),
            condition=IfCondition(lc('localization'))),
        # the car spawns at the world origin, so world = odom; lets RViz draw the ground truth
        Node(package='tf2_ros', executable='static_transform_publisher', name='world_to_odom',
             arguments=['--frame-id', 'world', '--child-frame-id', 'odom'],
             parameters=[{'use_sim_time': True}]),
        # start the pipeline once Gazebo and the car are up
        TimerAction(period=12.0, actions=[OpaqueFunction(function=team_nodes)]),
    ])
