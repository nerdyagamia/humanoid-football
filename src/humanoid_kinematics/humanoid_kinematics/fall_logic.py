"""Decide from the torso orientation whether the robot has fallen. No ROS here."""
import math


def tilt_from_quaternion(x, y, z, w):
    """Angle between the torso's up axis and vertical [rad]."""
    n = x * x + y * y + z * z + w * w
    if n < 1e-9:
        raise ValueError('zero quaternion')
    return math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y) / n)))


class FallLogic:
    """Fallen after `hold` s above fall_deg; upright after `up_hold` s below up_deg.

    A step leans the body about 15 deg on purpose, so fall_deg must stay well above.
    """

    def __init__(self, fall_deg=40.0, up_deg=20.0, hold=0.2, up_hold=1.5):
        self.fall, self.up = math.radians(fall_deg), math.radians(up_deg)
        self.hold, self.up_hold = hold, up_hold
        self.fallen, self.since = False, None

    def update(self, tilt, now):
        wants_change = tilt < self.up if self.fallen else tilt > self.fall
        if not wants_change:
            self.since = None
        elif self.since is None or now < self.since:
            self.since = now
        elif now - self.since >= (self.up_hold if self.fallen else self.hold):
            self.fallen, self.since = not self.fallen, None
        return self.fallen
