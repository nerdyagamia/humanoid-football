"""Gazebo: the robot finds the ball, walks to it and kicks it with the left foot.

ros2 launch humanoid_behavior match_sim.launch.py                            # easy start
ros2 launch humanoid_behavior match_sim.launch.py ball_x:=0.1 ball_y:=-0.15  # it must turn
ros2 launch humanoid_behavior match_sim.launch.py camera:=false              # faster: positions
                                                              # from Gazebo, no camera
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def include(package, name, **arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=arguments.items())


def generate_launch_description():
    sim_time = {'use_sim_time': True}
    vision = os.path.join(get_package_share_directory('humanoid_behavior'),
                          'config', 'vision_sim.yaml')
    behavior = os.path.join(get_package_share_directory('humanoid_behavior'),
                            'config', 'behavior.yaml')
    camera = LaunchConfiguration('camera')
    no_camera = PythonExpression(["'", camera, "' == 'false'"])
    return LaunchDescription([
        DeclareLaunchArgument('ball_x', default_value='-0.015', description='field x of the ball'),
        DeclareLaunchArgument('ball_y', default_value='0.035', description='field y of the ball'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('camera', default_value='true',
                              description='true: play with the head camera'),
        include('humanoid_gazebo', 'sim.launch.py', fixed='false', camera=camera,
                rviz=LaunchConfiguration('rviz')),
        include('humanoid_kinematics', 'motion.launch.py', use_sim_time='true',
                fixed_base='false', imu='false'),
        Node(package='humanoid_behavior', executable='gazebo_eyes', name='gazebo_eyes',
             parameters=[sim_time, {
                 'publish_positions': ParameterValue(no_camera, value_type=bool),
                 **{name: ParameterValue(LaunchConfiguration(name), value_type=float)
                 for name in ('ball_x', 'ball_y')}}],
             output='screen'),
        Node(package='humanoid_behavior', executable='perception_node', name='perception',
             parameters=[vision, sim_time], condition=IfCondition(camera), output='screen'),
        Node(package='humanoid_behavior', executable='behavior_node', name='behavior',
             parameters=[behavior, sim_time, {
                 # Gazebo's positions are exact but arrive about once a second
                 'samples': ParameterValue(PythonExpression(['2 if ', no_camera, ' else 4']),
                                           value_type=int),
                 'look_time': ParameterValue(PythonExpression(['5.0 if ', no_camera, ' else 1.5']),
                                             value_type=float)}],
             output='screen'),
    ])
