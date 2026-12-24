from glob import glob

from setuptools import find_packages, setup

package_name = 'humanoid_behavior'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/models', glob('models/*.onnx')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Person A',
    maintainer_email='person.a@example.com',
    description='Perception, match state machine and dashboard.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'behavior_node = humanoid_behavior.behavior_node:main',
            'perception_node = humanoid_behavior.perception_node:main',
            'camera_stream = humanoid_behavior.camera_stream_node:main',
            'pick_colours = humanoid_behavior.pick_colours:main',
            'gazebo_eyes = humanoid_behavior.gazebo_eyes_node:main',
        ],
    },
)
