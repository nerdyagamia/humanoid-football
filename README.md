# Humanoid Football Kicker – ROS 2 Workspace

ROS 2 Jazzy · Ubuntu 24.04 · Gazebo Harmonic

## Packages

| Package | Owner | Contents |
|---|---|---|
| `humanoid_description` | A | URDF + meshes (8 joints; the real robot has no shoulder servos) |
| `humanoid_bringup` | A | Launch files, ros2_control config |
| `humanoid_gazebo` | A | World with field, ball and goal |
| `humanoid_kinematics` | B | FK/IK, kick and walk keyframes, command server |
| `humanoid_behavior` | C | State machine, perception, dashboard |
| `humanoid_hardware` | B | ESP32 firmware, servo bridge |

**New here? Read `START_HERE.md`.**

## Get the code

Needs Ubuntu 24.04 with ROS 2 Jazzy. The repo is private: your GitHub account needs access.

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/nerdyagamia/humanoid-football
cd humanoid-football
bash setup.sh                       # installs what is missing and builds
source ~/ros2_ws/install/setup.bash
```

Wi-Fi names and passwords are not in the repo. For the real robot, run `bash flash.sh wifi`
in a fresh clone before flashing the boards (see `docs/HARDWARE.md`).

## Run

```bash
ros2 launch humanoid_description display.launch.py   # model + sliders only
ros2 launch humanoid_bringup mock.launch.py          # mock hardware + controllers + RViz
ros2 launch humanoid_gazebo sim.launch.py            # Gazebo field, base fixed
ros2 launch humanoid_gazebo sim.launch.py fixed:=false
ros2 launch humanoid_behavior match_sim.launch.py     # full match: find ball, walk, kick
                                                      # gui:=false runs without a window
```

Commands go to `/joint_trajectory_controller/follow_joint_trajectory`
(or the topic `/joint_trajectory_controller/joint_trajectory`), the same in mock and Gazebo.

## Joint names (do not rename: everyone depends on them)

```
left_hip_joint   left_knee_joint   left_ankle_joint
right_hip_joint  right_knee_joint  right_ankle_joint
left_shoulder_joint  right_shoulder_joint
```

Pitch joints (hip, knee, shoulder): axis (0,-1,0), +θ = limb swings forward.
Ankle roll: axis (1,0,0), limit ±22°.
Thigh L1 = 0.082 m, shin L2 = 0.080 m. Kicking leg: left.

## Topics and interfaces (ready in simulation)

| Name | Type | Who uses it |
|---|---|---|
| `/joint_trajectory_controller/follow_joint_trajectory` | action, control_msgs/FollowJointTrajectory | B sends kick/walk/stand motions |
| `/joint_states` | sensor_msgs/JointState | B, C, RViz |
| `/imu/data` | sensor_msgs/Imu, frame `imu_link`, 100 Hz (sim time) | B fall detection |
| `/camera/image_raw`, `/camera/camera_info` | sensor_msgs/Image, CameraInfo, frame `camera_optical_frame`, 320x240 @ 15 Hz | C perception |
| `/tf`, `/tf_static` | camera_link, imu_link, left/right_foot_ee, ... | B, C |

Partial goals are allowed: B can send only `right_hip_joint` + `right_knee_joint`.
Mock hardware does not enforce joint limits: keep the knee in -120..+30 deg.

## Real robot

A camera and six servos (hips, knees, ankles). No IMU, no calibration.
`docs/HARDWARE.md`: wiring, `flash.sh`, then `bash run_robot.sh`.

## Run tips

- One terminal for the launch, another for commands. Every new terminal:
  `source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash`
- Stop a launch with Ctrl+C and wait for the prompt. Never close the window,
  or an old Gazebo keeps running in the background. If that happened:
  `pkill -9 -f "gz sim"; pkill -9 -f rviz2; ros2 daemon stop`
- In a VirtualBox VM Gazebo runs slower than real time; topic rates in
  `ros2 topic hz` look lower, but sim-time behaviour is unchanged.

## Measured values

- Real camera place and tilt, ball size: `humanoid_hardware/config/robot.yaml`.
- `imu_link` pose: still a placeholder, only matters if an IMU is fitted.
- Field, ball and goal sizes in `humanoid_gazebo/worlds/football_field.sdf` (section 6).

## Docs

- `docs/diagrams/`: software block diagram, ROS node/topic graph, state machine, match flowchart (PNG).
  The first two are early plans: they still say Humble, Gazebo Fortress and micro-ROS.
- TF tree: `ros2 run tf2_tools view_frames` while `sim.launch.py` runs
