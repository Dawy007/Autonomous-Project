"""The team's lane-following pipeline on the real car.

    ros2 launch rc_car_hardware autonomy.launch.py [dry_run:=true|false] [extra_params:=/path/more.yaml]

dry_run (default TRUE): speed_control publishes to /ackermann_cmd_dryrun, which the motor driver
ignores, so the pipeline can be tested without the car moving. dry_run:=false lets it drive.

Starts the team's seven pipeline nodes (autonomous_perception + autonomous_control) with their own
autonomous_params.yaml, plus config/car_team_overrides.yaml (real camera, our EKF odometry, low speed).
Not started: odom_pose_estimator (expects Isaac Sim's /odom), their visualization robot_state_publisher,
vehicle_visualizer and RViz (the car has its own model via hardware.launch.py and no screen).

Needs, already running: hardware.launch.py (drivers + robot model) and rc_car_localization's
localization.launch.py use_sim_time:=false publish_tf:=true.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    team = os.path.join(get_package_share_directory('autonomous_control'), 'config', 'autonomous_params.yaml')
    car = os.path.join(get_package_share_directory('rc_car_hardware'), 'config', 'car_team_overrides.yaml')
    params = [team, car]
    extra = LaunchConfiguration('extra_params').perform(context)
    if extra:
        params.append(extra)
    # Dry run by REMAPPING speed_control's output topic. (A parameter override does not work: the team
    # file sets ackermann_topic under 'speed_controller:', and a node-specific value beats a '/**' one.)
    dry = LaunchConfiguration('dry_run').perform(context).lower() != 'false'
    pipeline = [
        ('autonomous_perception', 'lane_preprocessing'),
        ('autonomous_control', 'path_generator'),
        ('autonomous_control', 'path_converter'),
        ('autonomous_control', 'obstacle_detector'),
        ('autonomous_control', 'lane_manager'),
        ('autonomous_control', 'pure_pursuit'),
        ('autonomous_control', 'speed_control'),
    ]
    one_thread = 'python3 -m rc_car_hardware.run_node'      # one OpenCV thread, see run_node.py
    out = []
    for p, e in pipeline:
        remap = [('/ackermann_cmd', '/ackermann_cmd_dryrun')] if (dry and e == 'speed_control') else []
        out.append(Node(package=p, executable=e, parameters=params, remappings=remap, output='screen',
                        prefix=one_thread if e == 'lane_preprocessing' else ''))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dry_run', default_value='true',
                              description='true: commands go to /ackermann_cmd_dryrun (car does not move)'),
        DeclareLaunchArgument('extra_params', default_value='',
                              description='optional YAML layered on top (tuning experiments)'),
        OpaqueFunction(function=nodes),
    ])
