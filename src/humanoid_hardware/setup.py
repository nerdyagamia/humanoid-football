from glob import glob

from setuptools import find_packages, setup

package_name = 'humanoid_hardware'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Person A',
    maintainer_email='person.a@example.com',
    description='Link between ROS joint states and the ESP32 + PCA9685 servo board, with calibration.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'servo_bridge = humanoid_hardware.servo_bridge_node:main',
            'control_window = humanoid_hardware.control_window:main',
            'calibrate = humanoid_hardware.calibrate:main',
        ],
    },
)
