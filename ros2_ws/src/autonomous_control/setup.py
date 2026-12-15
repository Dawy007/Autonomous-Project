import os

from setuptools import find_packages, setup

package_name = 'autonomous_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            ['launch/autonomous_lane_pipeline.launch.py'],
        ),
        (
            os.path.join('share', package_name, 'config'),
            ['config/autonomous_params.yaml'],
        ),
        (
            os.path.join('share', package_name, 'urdf'),
            ['urdf/visualization_car.urdf'],
        ),
        (
            os.path.join('share', package_name, 'rviz'),
            ['rviz/autonomous_car.rviz'],
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ibrahim-el-dawy',
    maintainer_email='ibrahim-el-dawy@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'leatherback_teleop = autonomous_control.leatherback_teleop:main',
            'leatherback_teleop_pygame = autonomous_control.leatherback_teleop_pygame:main',
            'obstacle_detector = autonomous_control.obstacle_detector:main',
            'odom_pose_estimator = autonomous_control.odom_pose_estimator:main',
            'path_generator = autonomous_control.path_generator:main',
            'path_converter = autonomous_control.path_converter:main',
            'lane_manager = autonomous_control.lane_manager:main',
            'pure_pursuit = autonomous_control.pure_Pursuit:main',
            'speed_control = autonomous_control.speed_control:main',
            'topic_csv_logger = autonomous_control.topic_csv_logger:main',
            'vehicle_visualizer = autonomous_control.vehicle_visualizer:main',
        ],
    },
)
