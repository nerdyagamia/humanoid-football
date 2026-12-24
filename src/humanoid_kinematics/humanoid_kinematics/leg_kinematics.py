"""FK and law-of-cosines IK of the 2-DOF leg (hip pitch + knee pitch). No ROS here.

Leg plane (the one in the project PDF, section 2.1):
    x = down from the hip, y = forward from the hip
    x = L1 cos(t1) + L2 cos(t1 + t2)
    y = L1 sin(t1) + L2 sin(t1 + t2)
With this choice t1 and t2 ARE the URDF hip and knee angles: zero is a straight
leg and + swings forward, so no sign or offset conversion is needed.
"""
import math

L1 = 0.082                  # thigh, hip -> knee [m]
L2 = 0.080                  # shin, knee -> ankle [m]
HIP_HEIGHT = 0.190          # hip axis above base_footprint [m]
HIP_Y = 0.038               # hip axis left/right of the centre [m]
TOE = (0.005, 0.066)        # ankle -> foot_ee, (down, forward) [m]

HIP_LIMITS = (-1.5708, 1.5708)
KNEE_LIMITS = (-2.0944, 0.5236)
ANKLE_LIMITS = (-0.3840, 0.3840)


class Unreachable(ValueError):
    """The target cannot be reached with these links and joint limits."""


def fk(t1, t2, l1=L1, l2=L2):
    """Ankle position (x down, y forward) from the hip."""
    return (l1 * math.cos(t1) + l2 * math.cos(t1 + t2),
            l1 * math.sin(t1) + l2 * math.sin(t1 + t2))


def ik(x, y, l1=L1, l2=L2, knee_back=True):
    """Hip and knee angles that put the ankle at (x down, y forward)."""
    d2 = x * x + y * y
    c2 = (d2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)      # law of cosines
    if c2 > 1.0 + 1e-9 or c2 < -1.0 - 1e-9:
        raise Unreachable(f'target {math.sqrt(d2) * 1000:.1f} mm from the hip, '
                          f'reach is {abs(l1 - l2) * 1000:.1f}..{(l1 + l2) * 1000:.1f} mm')
    t2 = math.acos(max(-1.0, min(1.0, c2)))
    if knee_back:
        t2 = -t2
    t1 = math.atan2(y, x) - math.atan2(l2 * math.sin(t2), l1 + l2 * math.cos(t2))
    return math.atan2(math.sin(t1), math.cos(t1)), t2


def within_limits(t1, t2):
    return (HIP_LIMITS[0] <= t1 <= HIP_LIMITS[1]
            and KNEE_LIMITS[0] <= t2 <= KNEE_LIMITS[1])


# The foot has no pitch joint, so the toe is rigid with the shin. Knee -> toe is
# therefore one longer link (L2T) turned forward by a fixed angle (TOE_ANGLE).
L2T = math.hypot(L2 + TOE[0], TOE[1])
TOE_ANGLE = math.atan2(TOE[1], L2 + TOE[0])


def fk_toe(t1, t2):
    """Toe (foot_ee) position (x down, y forward) from the hip."""
    return fk(t1, t2 + TOE_ANGLE, L1, L2T)


def ik_toe(x, y):
    """Hip and knee angles that put the toe at (x down, y forward).

    Both knee solutions are tried; the one inside the joint limits with the
    smaller hip angle wins.
    """
    found = []
    for knee_back in (True, False):
        t1, t2 = ik(x, y, L1, L2T, knee_back)
        t2 -= TOE_ANGLE
        if within_limits(t1, t2):
            found.append((abs(t1), t1, t2))
    if not found:
        raise Unreachable(f'toe target ({x:.3f}, {y:.3f}) breaks the joint limits')
    return min(found)[1:]


def base_to_leg(px, pz):
    """Point in base_footprint (x forward, z up) -> leg plane (down, forward)."""
    return HIP_HEIGHT - pz, px


def leg_to_base(x, y):
    """Leg plane (down, forward) -> base_footprint (x forward, z up)."""
    return y, HIP_HEIGHT - x
