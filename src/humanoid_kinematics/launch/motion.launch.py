"""Motion server, IK topics, IMU filter and fall detection.

ros2 launch humanoid_kinematics motion.launch.py                       # with mock.launch.py
ros2 launch humanoid_kinematics motion.launch.py use_sim_time:=true    # with sim.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('humanoid_kinematics'),
                          'config', 'motion.yaml')
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    fixed = {'fixed_base': ParameterValue(LaunchConfiguration('fixed_base'), value_type=bool)}
    ball = {'ball_radius': ParameterValue(LaunchConfiguration('ball_radius'), value_type=float)}
    robot = LaunchConfiguration('robot_config')           # read last, so it wins
    imu = IfCondition(LaunchConfiguration('imu'))

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('fixed_base', default_value='false',
                              description='true: torso held by a stand, kick without leaning'),
        DeclareLaunchArgument('robot_config', default_value=config,
                              description='motion values that differ on the real robot'),
        DeclareLaunchArgument('ball_radius', default_value='0.020'),
        DeclareLaunchArgument('imu', default_value='true'),
        Node(package='humanoid_kinematics', executable='motion_server', name='motion_server',
             parameters=[config, robot, sim_time, fixed, ball], output='screen'),
        Node(package='humanoid_kinematics', executable='kinematics_node', name='kinematics_node',
             parameters=[config, sim_time], output='screen'),
        Node(package='imu_filter_madgwick', executable='imu_filter_madgwick_node',
             name='imu_filter', condition=imu,
             parameters=[sim_time, {'use_mag': False, 'publish_tf': False, 'world_frame': 'enu'}],
             remappings=[('imu/data_raw', '/imu/data'), ('imu/data', '/imu/filtered')],
             output='screen'),
        Node(package='humanoid_kinematics', executable='fall_detector', name='fall_detector',
             parameters=[config, sim_time], condition=imu, output='screen'),
    ])
