from glob import glob
from setuptools import setup

package_name = 'rc_car_localization'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Wheel odometry + IMU EKF for the RC car.',
    license='MIT',
    entry_points={'console_scripts': [
        'wheel_odometry = rc_car_localization.wheel_odometry:main',
        'compare_localization = rc_car_localization.compare_localization:main',
    ]},
)
