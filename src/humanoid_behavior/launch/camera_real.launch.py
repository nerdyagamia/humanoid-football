"""Test the real camera on its own: no servos, no walking.

ros2 launch humanoid_behavior camera_real.launch.py
ros2 launch humanoid_behavior camera_real.launch.py source:=0 fov_deg:=60.0        # USB camera
Then look at camera_view.jpg, or  ros2 topic echo /ball_position
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    vision = os.path.join(get_package_share_directory('humanoid_behavior'),
                          'config', 'vision_real.yaml')
    urdf = os.path.join(get_package_share_directory('humanoid_description'),
                        'urdf', 'humanoid_walker_kicker.urdf')
    description = ParameterValue(Command(['xacro ', urdf, ' hardware:=mock']), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('source', default_value='auto'),
        DeclareLaunchArgument('fov_deg', default_value='65.0'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}], output='log'),
        Node(package='humanoid_behavior', executable='camera_stream', name='camera_stream',
             parameters=[vision, {
                 'source': ParameterValue(LaunchConfiguration('source'), value_type=str),
                 'fov_deg': ParameterValue(LaunchConfiguration('fov_deg'), value_type=float)}],
             output='screen'),
        Node(package='humanoid_behavior', executable='perception_node', name='perception',
             parameters=[vision], output='screen'),
    ])
