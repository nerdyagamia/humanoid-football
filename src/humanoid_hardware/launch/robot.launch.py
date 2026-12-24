"""The real robot. Everything measured on it is in config/robot.yaml.

ros2 launch humanoid_hardware robot.launch.py                    # play: camera, window, decisions
ros2 launch humanoid_hardware robot.launch.py fixed_base:=true   # torso held by a stand: it only
                                                                 # kicks a ball put at its foot
Options: play:=false (no camera, no decisions), window:=false, imu:=true (MPU6050 fitted: notices falls),
rviz:=true, port:=/dev/ttyUSB0, source:=http://192.168.1.50:81/stream

Nothing moves until you press s in the window. Without the window:
  ros2 service call /servos/enable std_srvs/srv/SetBool "{data: true}"
  ros2 service call /behavior/enable std_srvs/srv/SetBool "{data: true}"
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def share(package, *path):
    return os.path.join(get_package_share_directory(package), *path)


def include(package, name, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share(package, 'launch', name)),
        launch_arguments=arguments.items())


def config(name):
    """The file in src (with --symlink-install), which calibrate and /imu/level write."""
    return os.path.realpath(share('humanoid_hardware', 'config', name))


def generate_launch_description():
    value = LaunchConfiguration
    with open(config('robot.yaml')) as f:
        robot = yaml.safe_load(f)
    play = IfCondition(value('play'))
    vision = share('humanoid_behavior', 'config', 'vision_real.yaml')
    fixed_base = ParameterValue(value('fixed_base'), value_type=bool)
    imu = ParameterValue(value('imu'), value_type=bool)
    radius = float(robot['ball_radius'])
    with open(share('humanoid_kinematics', 'config', 'motion_real.yaml')) as f:
        hip_y = yaml.safe_load(f)['motion_server']['ros__parameters']['hip_y']
    bigger = radius - 0.020                      # the planner's distances are for a 0.020 m ball
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value=str(robot['servo_port'])),
        DeclareLaunchArgument('servo_file', default_value=config('servos.yaml')),
        DeclareLaunchArgument('imu_file', default_value=config('imu.yaml')),
        DeclareLaunchArgument('colour_file', default_value=vision),
        DeclareLaunchArgument('robot_file', default_value=config('robot.yaml'),
                              description='where the t key saves the camera angle'),
        DeclareLaunchArgument('play', default_value='true'),
        DeclareLaunchArgument('window', default_value='true'),
        DeclareLaunchArgument('source', default_value=str(robot['camera'])),
        DeclareLaunchArgument('fixed_base', default_value='false'),
        DeclareLaunchArgument('imu', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        include('humanoid_bringup', 'mock.launch.py', rviz=value('rviz'),
                camera_x=str(robot['camera_x']), camera_z=str(robot['camera_z']),
                camera_tilt_deg=str(robot['camera_tilt_deg'])),
        include('humanoid_kinematics', 'motion.launch.py', imu=value('imu'),
                fixed_base=value('fixed_base'), use_sim_time='false', ball_radius=str(radius),
                robot_config=share('humanoid_kinematics', 'config', 'motion_real.yaml')),
        Node(package='humanoid_hardware', executable='servo_bridge', name='servo_bridge',
             parameters=[{name: ParameterValue(value(name), value_type=str)
                          for name in ('port', 'servo_file', 'imu_file')}],
             output='screen'),
        Node(package='humanoid_behavior', executable='camera_stream', name='camera_stream',
             parameters=[vision, {
                 'source': ParameterValue(value('source'), value_type=str),
                 'fov_deg': float(robot['camera_fov_deg']),
                 'rotate': int(robot['camera_rotate'])}],
             condition=play, output='screen'),
        Node(package='humanoid_behavior', executable='perception_node', name='perception',
             parameters=[vision, {
                 'ball_radius': radius, 'robot_file': ParameterValue(value('robot_file'), value_type=str),
                 'model': share('humanoid_behavior', 'models', 'ballgoal_yolo11n.onnx'),
                 'colour_file': ParameterValue(value('colour_file'), value_type=str)}],
             condition=play, output='screen'),
        Node(package='humanoid_behavior', executable='behavior_node', name='behavior',
             parameters=[share('humanoid_behavior', 'config', 'behavior.yaml'),
                         {'autostart': False, 'fixed_base': fixed_base,
                          'need_camera': True, 'need_servos': True, 'need_imu': imu,
                          'settle': 1.0, 'walk_speed': 0.0027, 'turn_speed': 0.095, 'max_walk': 0.054,     # look again more often
                          'foot_y': hip_y - 0.006,
                          'kick_x_min': 0.093 + bigger, 'kick_x_max': 0.119 + bigger,
                          'turn_clearance': 0.140 + bigger, 'walk_clearance': 0.105 + bigger}],
             condition=play, output='screen'),
        Node(package='humanoid_hardware', executable='control_window', name='control_window',
             parameters=[{'ball_radius': radius, 'foot_y': hip_y,
                          'robot_file': ParameterValue(value('robot_file'), value_type=str)}],
             condition=IfCondition(value('window')), output='screen'),
    ])
