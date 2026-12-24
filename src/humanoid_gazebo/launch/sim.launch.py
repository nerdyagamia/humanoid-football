"""Humanoid in Gazebo Harmonic with ros2_control, on the football field.

ros2 launch humanoid_gazebo sim.launch.py               # base bolted to the world
ros2 launch humanoid_gazebo sim.launch.py fixed:=false  # free robot (it can fall)
ros2 launch humanoid_gazebo sim.launch.py rviz:=false
ros2 launch humanoid_gazebo sim.launch.py gui:=false    # no Gazebo window
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

START_CONTROLLERS = '''
is_active() {
  ros2 control list_controllers -c /controller_manager 2>/dev/null \\
    | grep "^$1" | grep -v inactive | grep -q active
}
for c in joint_state_broadcaster joint_trajectory_controller; do
  ok=no
  for try in 1 2 3 4 5 6 7 8; do
    if ros2 run controller_manager spawner "$c" --controller-manager /controller_manager \\
         --controller-manager-timeout 60 || is_active "$c"; then ok=yes; break; fi
    echo "$c did not start (try $try), trying again"
    sleep 3
  done
  if [ "$ok" = no ]; then echo "ERROR: $c could not be started"; exit 1; fi
done
echo "CONTROLLERS READY"
'''


def generate_launch_description():
    description_pkg = get_package_share_directory('humanoid_description')
    bringup_pkg = get_package_share_directory('humanoid_bringup')
    gazebo_pkg = get_package_share_directory('humanoid_gazebo')
    ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')

    urdf_file = os.path.join(description_pkg, 'urdf', 'humanoid_walker_kicker.urdf')
    rviz_file = os.path.join(description_pkg, 'rviz', 'display.rviz')
    controllers_file = os.path.join(bringup_pkg, 'config', 'controllers.yaml')
    default_world = os.path.join(gazebo_pkg, 'worlds', 'football_field.sdf')

    world = LaunchConfiguration('world')
    fixed = LaunchConfiguration('fixed')

    # Lets Gazebo resolve package://humanoid_description/meshes/...
    share_parent = os.path.dirname(description_pkg)
    resource_path = os.pathsep.join(
        p for p in [os.environ.get('GZ_SIM_RESOURCE_PATH', ''), share_parent] if p)

    # Full paths to the meshes. With package:// Gazebo's window must first ask the server
    # where the package is; if that answer gets lost the robot is there but invisible.
    robot_description = ParameterValue(
        Command(['bash -c "set -o pipefail; xacro ', urdf_file,
                 ' hardware:=gazebo',
                 ' fixed:=', fixed,
                 ' camera:=', LaunchConfiguration('camera'),
                 ' controllers_file:=', controllers_file,
                 ' | sed s#package://humanoid_description/#file://', description_pkg, '/#g"']),
        value_type=str)

    headless = PythonExpression([
        "'' if '", LaunchConfiguration('gui'), "' == 'true' else '-s --headless-rendering '"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -v 3 ', headless, world],
                          'on_exit_shutdown': 'true'}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
        output='screen')

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description',
                   '-name', 'humanoid',
                   '-x', LaunchConfiguration('x'),
                   '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z')],
        output='screen')

    # Gazebo -> ROS: simulation clock and torso IMU
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        # Format: topic@ROS_type[GZ_type   ('[' means Gazebo -> ROS; no closing bracket)
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU'],
        output='screen')

    # Head camera. Drawing its pictures is slow in a VM: camera:=false when not needed.
    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',
        condition=IfCondition(LaunchConfiguration('camera')),
        arguments=['/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                   '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
        output='screen')

    # While Gazebo is still loading its graphics (slow in a VM) the simulation stands
    # still and activating a controller times out. So try again until it works.
    start_controllers = ExecuteProcess(
        cmd=['bash', '-c', START_CONTROLLERS], name='start_controllers', output='screen')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('fixed', default_value='true',
                              description='true: base bolted to the world'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true', description='false: no Gazebo window'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('x', default_value='-0.30'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.002'),

        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        gazebo,
        gz_bridge,
        camera_bridge,
        robot_state_publisher,
        spawn_robot,
        # Controllers start only after the robot exists in Gazebo
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_robot,
            on_exit=[start_controllers])),
        rviz,
    ])
