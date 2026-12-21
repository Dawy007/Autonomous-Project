from glob import glob
from setuptools import setup

package_name = 'rc_car_hardware'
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
    description='Raspberry Pi drivers for the RC car.',
    license='MIT',
    entry_points={'console_scripts': [
        'motor_servo_driver = rc_car_hardware.motor_servo_driver:main',
        'ultrasonic_node = rc_car_hardware.ultrasonic_node:main',
        'camera_node = rc_car_hardware.camera_node:main',
        'csi_camera_node = rc_car_hardware.csi_camera_node:main',
        'imu_node = rc_car_hardware.imu_node:main',
    ]},
)
