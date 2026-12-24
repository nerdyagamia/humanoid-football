"""Robot on ros2_control mock hardware: no Gazebo, no real servos.

ros2 launch humanoid_bringup mock.launch.py
ros2 launch humanoid_bringup mock.launch.py rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_pkg = get_package_share_directory('humanoid_description')
    bringup_pkg = get_package_share_directory('humanoid_bringup')

    urdf_file = os.path.join(description_pkg, 'urdf', 'humanoid_walker_kicker.urdf')
    rviz_file = os.path.join(description_pkg, 'rviz', 'display.rviz')
    controllers_file = os.path.join(bringup_pkg, 'config', 'controllers.yaml')

    robot_description = ParameterValue(
        Command(['xacro ', urdf_file, ' hardware:=mock',
                 ' camera_x:=', LaunchConfiguration('camera_x'),
                 ' camera_z:=', LaunchConfiguration('camera_z'),
                 ' camera_tilt_deg:=', LaunchConfiguration('camera_tilt_deg')]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen')

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{'robot_description': robot_description}, controllers_file],
        output='screen')

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster',
                   '--controller-manager', '/controller_manager'])

    trajectory_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_trajectory_controller',
                   '--controller-manager', '/controller_manager'])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_file],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('camera_x', default_value='0.028'),
        DeclareLaunchArgument('camera_z', default_value='0.338'),
        DeclareLaunchArgument('camera_tilt_deg', default_value='35.0'),
        robot_state_publisher,
        control_node,
        joint_state_broadcaster_spawner,
        # Start the trajectory controller only after the broadcaster is up
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[trajectory_controller_spawner])),
        rviz,
    ])
