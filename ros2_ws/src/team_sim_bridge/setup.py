from glob import glob
from setuptools import setup

package_name = 'team_sim_bridge'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Adapters to run the team pipeline on the rc_car Gazebo model.',
    license='MIT',
    entry_points={'console_scripts': [
        'ackermann_to_twist = team_sim_bridge.ackermann_to_twist:main',
        'scan_to_distance = team_sim_bridge.scan_to_distance:main',
        'evaluate_run = team_sim_bridge.evaluate_run:main',
        'rviz_overlay = team_sim_bridge.rviz_overlay:main',
    ]},
)
