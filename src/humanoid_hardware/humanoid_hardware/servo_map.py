"""Joint angles <-> servo pulses, and the text lines sent to the ESP32. No ROS here.

Lines end with *XX, the XOR of all characters before the star in hex (as in NMEA):
    S,<channel>:<microseconds>,...*XX    move servos
    O*XX                                 all servos off (limp)
From the ESP32:
    I,ax,ay,az,gx,gy,gz*XX               IMU, m/s^2 and rad/s
    K,<good lines>,<bad lines>*XX        alive, once a second
"""
import math
from dataclasses import dataclass

import yaml

JOINTS = ('left_hip', 'left_knee', 'left_ankle', 'right_hip', 'right_knee', 'right_ankle',
          'left_shoulder', 'right_shoulder')
LIMITS_DEG = {'hip': (-90, 90), 'knee': (-120, 30), 'ankle': (-22, 22), 'shoulder': (-90, 90)}
PULSE_MIN, PULSE_MAX = 500, 2500                    # never leave this range [us]


@dataclass
class Servo:
    channel: int
    center_us: float = 1500.0       # pulse at the URDF's zero pose
    direction: int = 1              # +1 or -1
    us_per_deg: float = 11.1        # 2000 us over 180 degrees
    calibrated: bool = False
    min_us: float = PULSE_MIN       # this servo's own safe range
    max_us: float = PULSE_MAX

    def pulse(self, degrees):
        value = self.center_us + self.direction * self.us_per_deg * degrees
        return int(round(max(PULSE_MIN, self.min_us, min(PULSE_MAX, self.max_us, value))))


def clamp_joint(joint, degrees):
    low, high = LIMITS_DEG[joint.split('_')[1]]
    return max(low, min(high, degrees))


def load(path):
    """{joint: Servo}. A shoulder that is not in the file is not fitted; the legs must be."""
    with open(path) as f:
        data = yaml.safe_load(f)['servos']
    servos = {}
    for joint in JOINTS:
        if joint not in data and joint.endswith('shoulder'):
            continue
        d = data[joint]
        servos[joint] = Servo(int(d['channel']), float(d['center_us']), int(d['direction']),
                              float(d['us_per_deg']), bool(d['calibrated']),
                              float(d.get('min_us', PULSE_MIN)), float(d.get('max_us', PULSE_MAX)))
        if servos[joint].direction not in (-1, 1) or not 0 <= servos[joint].channel <= 15:
            raise ValueError(f'{joint}: direction must be 1 or -1, channel 0..15')
    channels = [s.channel for s in servos.values()]
    if len(set(channels)) != len(channels):
        raise ValueError('two servos have the same channel')
    return servos


def save(path, servos):
    lines = ['# Written by: ros2 run humanoid_hardware calibrate',
             '# center_us: pulse at the URDF zero pose. direction: 1 or -1. min_us, max_us: never beyond.',
             '# No shoulders here: they are not fitted.', 'servos:']
    if any(j.endswith('shoulder') for j in servos):
        del lines[2]
    for joint in (j for j in JOINTS if j in servos):
        s = servos[joint]
        lines.append(f'  {joint + ":":16s}{{channel: {s.channel}, center_us: {s.center_us:.0f}, '
                     f'direction: {s.direction}, us_per_deg: {s.us_per_deg}, '
                     f'min_us: {s.min_us:.0f}, max_us: {s.max_us:.0f}, '
                     f'calibrated: {str(s.calibrated).lower()}}}')
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


def frame(body):
    check = 0
    for c in body.encode():
        check ^= c
    return f'{body}*{check:02X}\n'


def parse(line):
    """Checked line -> list of its comma-separated fields, or None if damaged."""
    body, star, check = line.strip().rpartition('*')
    if not star or frame(body).strip() != f'{body}*{check.upper()}':
        return None
    return body.split(',')


def servo_line(servos, degrees):
    """degrees: {joint: angle}. Only the joints given are sent."""
    return frame('S,' + ','.join(
        f'{servos[j].channel}:{servos[j].pulse(clamp_joint(j, a))}' for j, a in degrees.items()))


class Slew:
    """Limits how fast the commanded angles may change."""

    def __init__(self, degrees_per_second=300.0):
        self.rate, self.now = degrees_per_second, {}

    def step(self, target, dt):
        for joint, angle in target.items():
            if not math.isfinite(angle):
                continue
            old = self.now.get(joint, angle)
            limit = self.rate * dt
            self.now[joint] = old + max(-limit, min(limit, angle - old))
        return dict(self.now)
