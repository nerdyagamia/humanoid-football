"""Which way is up for the IMU, however it is mounted. No ROS here.

Standing upright, gravity shows the robot's vertical in the sensor's own axes. The
shortest rotation that brings it to +z is all that fall detection (tilt) and turning
(rate about the vertical) need. Saved as `up: [x, y, z]`.
"""
import math
import os

import numpy as np
import yaml


def rotation(up):
    """Matrix that turns the direction `up` to +z."""
    a = np.asarray(up, float) / np.linalg.norm(up)
    if a[2] < -0.999999:                               # upside down: half a turn about x
        return np.diag([1.0, -1.0, -1.0])
    v = np.cross(a, [0.0, 0.0, 1.0])
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + k + k @ k / (1.0 + a[2])


def measure(samples):
    """Accelerations (N, 3) while standing still -> up. Raises ValueError with the reason."""
    s = np.asarray(samples, float)
    if len(s) < 25:
        raise ValueError('not enough IMU data')
    if s.std(axis=0).max() > 0.6:
        raise ValueError('the robot was moving')
    mean = s.mean(axis=0)
    if not 8.0 < np.linalg.norm(mean) < 11.6:
        raise ValueError(f'gravity reads {np.linalg.norm(mean):.1f} instead of 9.8 m/s^2')
    return [float(x) for x in mean / np.linalg.norm(mean)]


def load(path):
    """up, or None if it was never measured."""
    if not path or not os.path.isfile(path):
        return None
    with open(path) as f:
        up = (yaml.safe_load(f) or {}).get('up')
    return up if up and len(up) == 3 and all(map(math.isfinite, up)) and any(up) else None


def save(path, up):
    with open(path, 'w') as f:
        f.write('# Written by /imu/level (key l in the control window), robot standing upright.\n'
                f'up: [{", ".join(f"{x:.4f}" for x in up)}]\n')
