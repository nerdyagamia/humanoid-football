"""Bridge for the Foxglove dashboard (bonus 7.2). Needs: sudo apt install ros-jazzy-foxglove-bridge

ros2 launch humanoid_behavior dashboard.launch.py
Then open Foxglove, choose "Open connection" and enter ws://localhost:8765
Useful topics: /behavior/state, /camera/annotated/compressed, /joint_states,
/ball_position, /ik/error_mm, /perception/processing_ms, /imu/data
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
             parameters=[{'port': 8765}], output='screen'),
    ])
