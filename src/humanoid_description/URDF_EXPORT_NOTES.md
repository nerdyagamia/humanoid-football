# Autonomous 8-DOF Walking & Kicking Humanoid — URDF Package (Rev 3.6)

Exported directly from the SolidWorks native assembly `HUMANOID_WALKER_KICKER_REV3.SLDASM` (Rev 3.6, 28 components) into **ROS 2 REP-103** convention (`+X` Forward, `+Y` Left, `+Z` Up, meters).

## Files Included

| File / Folder | Use Case |
| :--- | :--- |
| `humanoid_walker_kicker.urdf` | **Standalone URDF** (relative `meshes/*.stl` paths) — ready for **PyBullet**, **MuJoCo**, **MATLAB (`importrobot`)**, **Foxglove**, or **VS Code URDF Viewer**. |
| `humanoid_walker_kicker_ros2.urdf` | **ROS 2 / Gazebo (`gz sim`) URDF** (`package://humanoid_description/meshes/*.stl` paths) — includes `head_camera` sensor, `JointStatePublisher`, `JointPositionController` for all 8 joints, and high-friction foot sole surface tags (`mu1 = mu2 = 1.2`). |
| `meshes/` (`14` binary `.stl` files) | Exact meter-scaled, REP-103, closed binary STL meshes split into color-coded structural & servo/battery groups. |
| `urdf_verification_preview.png` | 4-view forward-kinematics verification render (Isometric, Front, Right, and Articulated 8-DOF Kick Pose). |

## Verified Envelope & Inertial Summary

- **Envelope (`q = 0` upright):** Height = `0.3580 m` (`358.0 mm`), Width = `0.1786 m` (`178.6 mm`), Depth = `0.1100 m` (`110.0 mm`).
- **Ground Reference:** Both flat foot soles sit flush at **`Z = 0.0000 m`** when `base_link` is spawned at `(0, 0, 0)`.
- **Total Mass:** **`1.3526 kg`** (`1,352.6 g`, Hybrid PETG legs + PLA+ upper + 6× MG995 + 2× SG90 + 2S LiPo + electronics + fasteners).
- **Global CoM (`q = 0`):** `X = -2.8 mm`, `Y = 0.0 mm` (exact symmetry), `Z = 151.8 mm` (`42.4%` of height).
- **Inertias:** All 9 rigid link inertia tensors are computed from closed polyhedral meshes + 3D parallel-axis theorem and verified strictly symmetric positive-definite (SPD).
- **Collisions:** Clean primitive `<box>` colliders (including flat ground-contact foot soles + kicking wall bumpers) for jitter-free walking & ball impact in Gazebo / PyBullet / MuJoCo.

## Joint Table & Sign Convention (8 Actuated DOF)

| Joint Name | Parent → Child | Origin (`m`) | Axis | Limits (`rad` / `deg`) | Effort (`N·m`) | Velocity (`rad/s`) | Positive Motion (`+θ`) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `left_hip_joint` | `base_link → left_thigh_link` | `(0, +0.038, 0.190)` | `(0, -1, 0)` | `[-1.571, +1.571]` (`±90°`) | `0.981` | `6.54` | Leg swings **forward** |
| `left_knee_joint` | `left_thigh_link → left_shin_link` | `(0, 0, -0.082)` | `(0, -1, 0)` | `[-2.094, +0.524]` (`-120°..+30°`) | `0.981` | `6.54` | Shin extends **forward** (`-θ` bends back) |
| `left_ankle_joint` | `left_shin_link → left_foot_link` | `(0, 0, -0.080)` | `(1, 0, 0)` | `[-0.384, +0.384]` (`±22°`) | `0.981` | `6.54` | Foot rolls left (body leans right) |
| `right_hip_joint` | `base_link → right_thigh_link` | `(0, -0.038, 0.190)` | `(0, -1, 0)` | `[-1.571, +1.571]` (`±90°`) | `0.981` | `6.54` | Leg swings **forward** (kick) |
| `right_knee_joint` | `right_thigh_link → right_shin_link` | `(0, 0, -0.082)` | `(0, -1, 0)` | `[-2.094, +0.524]` (`-120°..+30°`) | `0.981` | `6.54` | Shin extends **forward** (`-θ` bends back) |
| `right_ankle_joint` | `right_shin_link → right_foot_link` | `(0, 0, -0.080)` | `(1, 0, 0)` | `[-0.384, +0.384]` (`±22°`) | `0.981` | `6.54` | Foot rolls left (body leans right) |
| `left_shoulder_joint` | `base_link → left_arm_link` | `(-0.00415, +0.0708, 0.290)` | `(0, -1, 0)` | `[-1.571, +1.571]` (`±90°`) | `0.177` | `10.47` | Arm swings **forward** |
| `right_shoulder_joint` | `base_link → right_arm_link` | `(-0.00415, -0.0708, 0.290)` | `(0, -1, 0)` | `[-1.571, +1.571]` (`±90°`) | `0.177` | `10.47` | Arm swings **forward** |

Fixed helper frames: `camera_link` (`35°` downward brow tilt), `camera_optical_frame` (REP-103 optical), `left_foot_ee`, `right_foot_ee`.

## Quick Usage

### ROS 2 / RViz2 / Gazebo (`humanoid_description` package)
1. Copy `humanoid_walker_kicker_ros2.urdf` into `humanoid_description/urdf/`.
2. Copy the `meshes/` folder into `humanoid_description/meshes/` (and install `meshes/*.stl` in `setup.py` / `CMakeLists.txt`).
3. Rebuild with `colcon build --packages-select humanoid_description` and launch RViz2 or `gz sim`.

### MATLAB Robotics System Toolbox
```matlab
robot = importrobot('humanoid_walker_kicker.urdf');
robot.DataFormat = 'column';
show(robot);
```

### PyBullet
```python
import pybullet as p
p.connect(p.GUI)
robot_id = p.loadURDF("humanoid_walker_kicker.urdf", [0, 0, 0.002])
```
