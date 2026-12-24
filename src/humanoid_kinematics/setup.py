from glob import glob

from setuptools import find_packages, setup

package_name = 'humanoid_kinematics'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Person A',
    maintainer_email='person.a@example.com',
    description='FK/IK, walk, turn and kick motions, motion server and fall detection.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motion_server = humanoid_kinematics.motion_server_node:main',
            'kinematics_node = humanoid_kinematics.kinematics_node:main',
            'fall_detector = humanoid_kinematics.fall_detector_node:main',
            'check_motions = humanoid_kinematics.check_motions:main',
            'kick_test = humanoid_kinematics.kick_test:main',
            'free_test = humanoid_kinematics.free_test:main',
        ],
    },
)
