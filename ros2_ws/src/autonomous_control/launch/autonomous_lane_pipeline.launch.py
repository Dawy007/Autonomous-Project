import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('autonomous_control')
    params_file = os.path.join(
        package_share,
        'config',
        'autonomous_params.yaml',
    )
    model_file = os.path.join(
        package_share, 'urdf', 'visualization_car.urdf'
    )
    rviz_file = os.path.join(
        package_share, 'rviz', 'autonomous_car.rviz'
    )

    with open(model_file, encoding='utf-8') as model_stream:
        robot_description = model_stream.read()

    odom_pose_estimator = Node(
        package='autonomous_control',
        executable='odom_pose_estimator',
        name='odom_pose_estimator',
        parameters=[params_file],
        output='log',
    )

    lane_preprocessing = Node(
        package='autonomous_perception',
        executable='lane_preprocessing',
        name='lane_preprocessing',
        parameters=[params_file],
        output='log',
    )

    path_generator = Node(
        package='autonomous_control',
        executable='path_generator',
        name='path_generator',
        parameters=[params_file],
        output='log',
    )

    path_converter = Node(
        package='autonomous_control',
        executable='path_converter',
        name='path_converter',
        parameters=[params_file],
        output='log',
    )

    obstacle_detector = Node(
        package='autonomous_control',
        executable='obstacle_detector',
        name='obstacle_detector',
        parameters=[params_file],
        output='log',
    )

    lane_manager = Node(
        package='autonomous_control',
        executable='lane_manager',
        name='lane_manager',
        parameters=[params_file],
        output='log',
    )

    pure_pursuit = Node(
        package='autonomous_control',
        executable='pure_pursuit',
        name='pure_pursuit',
        parameters=[params_file],
        output='log',
    )

    speed_control = Node(
        package='autonomous_control',
        executable='speed_control',
        name='speed_controller',
        parameters=[params_file],
        output='log',
    )

    topic_csv_logger = Node(
        package='autonomous_control',
        executable='topic_csv_logger',
        name='topic_csv_logger',
        parameters=[params_file],
        output='log',
    )

    vehicle_visualizer = Node(
        package='autonomous_control',
        executable='vehicle_visualizer',
        name='vehicle_visualizer',
        parameters=[params_file],
        output='log',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='visualization_robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        remappings=[('joint_states', '/visualization/joint_states')],
        output='log',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='autonomous_vehicle_rviz',
        arguments=['-d', rviz_file],
        output='log',
    )

    return LaunchDescription([
        odom_pose_estimator,
        robot_state_publisher,
        vehicle_visualizer,
        rviz,
        lane_preprocessing,
        RegisterEventHandler(
            OnProcessStart(
                target_action=lane_preprocessing,
                on_start=[path_generator],
            )
        ),
        RegisterEventHandler(
            OnProcessStart(
                target_action=path_generator,
                on_start=[path_converter],
            )
        ),
        RegisterEventHandler(
            OnProcessStart(
                target_action=path_converter,
                on_start=[obstacle_detector],
            )
        ),
        RegisterEventHandler(
            OnProcessStart(
                target_action=obstacle_detector,
                on_start=[lane_manager],
            )
        ),
        RegisterEventHandler(
            OnProcessStart(
                target_action=lane_manager,
                on_start=[pure_pursuit, speed_control, topic_csv_logger],
            )
        ),
    ])
