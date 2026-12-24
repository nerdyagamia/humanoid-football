"""Stand, walk, turn and kick as tables of joint angles. No ROS here.

A motion is a list of keyframes (duration [s], {joint: angle [rad]} or a path
function 0..1 -> such a table). `sample`
turns it into 50 Hz points. The robot has no hip roll, no ankle pitch and no yaw
joint, so:
  * weight moves sideways only through the ankle rolls. Rolling both ankles
    together just tips the feet onto their edges, so the foot that will be lifted
    first pushes the floor with its inner edge until the centre of mass is over
    the other foot; then the standing ankle leans further and the foot comes up;
  * a planted foot stays flat only if knee = -hip;
  * turning is a shuffle: both feet slide in opposite directions, then each foot
    is lifted and brought back.
"""
import math
from dataclasses import dataclass

import numpy as np

from . import leg_kinematics as lk

JOINTS = ('left_hip_joint', 'left_knee_joint', 'left_ankle_joint',
          'right_hip_joint', 'right_knee_joint', 'right_ankle_joint',
          'left_shoulder_joint', 'right_shoulder_joint')
LIMITS = {}
for _s in ('left', 'right'):
    LIMITS[f'{_s}_hip_joint'] = lk.HIP_LIMITS
    LIMITS[f'{_s}_knee_joint'] = lk.KNEE_LIMITS
    LIMITS[f'{_s}_ankle_joint'] = lk.ANKLE_LIMITS
    LIMITS[f'{_s}_shoulder_joint'] = (-1.5708, 1.5708)
STAND = {j: 0.0 for j in JOINTS}
RATE = 50.0
OTHER = {'left': 'right', 'right': 'left'}


@dataclass
class Config:
    """Everything worth tuning. Angles in degrees, times in seconds."""
    push_lean: float = 7.5         # body lean reached by pushing with the other foot
    lean: float = 12.0             # body lean while standing on one foot
    shift_time: float = 1.0        # push-off, and the same in reverse at landing
    lift_time: float = 0.4         # push_lean -> lean, foot leaves the floor
    swing_time: float = 0.7        # lifted foot travels
    stride: float = 22.0           # largest half-stride hip angle; 24 and more can fall
    swing_lift: float = 14.0       # extra knee bend while the foot travels
    turn: float = 18.0             # largest hip angle of one turning shuffle
    turn_gain: float = 0.58        # body degrees turned per hip degree (floor dependent)
    turn_time: float = 0.8         # slide time
    kick_speed: float = 0.30       # foot speed when it meets the ball [m/s]
    kick_backswing: float = 12.0   # hip angle taken back before the kick (free robot only)
    kick_end: float = 28.0         # hip angle at the end of the kick; the servos allow 29
    kick_return_time: float = 0.8
    joint_speed_limit: float = 4.5  # [rad/s], MG995 no-load is 6.54 at 6 V
    ball_radius: float = 0.020     # ping-pong ball [m]
    v5_step: float = 0.0           # above 0: while playing, walk and turn with the legs' V5 swings;
                                   # left + right + left swing move the robot this far [m]
    v5_left: float = 12.0          # one left swing turns it this far left [deg]
    v5_right: float = 22.0         # one right swing turns it this far right [deg]
    one_leg: float = 0.0           # above 0: walk one leg at a time, with this hip angle a step
    one_leg_lean: float = 5.0      # ankle lean to the right while the left leg moves
    one_leg_lean_left: float = 5.0  # ankle lean to the left while the right leg moves
    one_leg_shift: float = 0.5     # time to lean [s]
    one_leg_lift: float = 6.0      # knee bend of the moving leg
    one_leg_swing: float = 0.3     # [s]
    hip_y: float = lk.HIP_Y        # half the distance between the legs [m]
    sole_half: float = 0.030       # ankle to the inner edge of the sole [m]
    swing_roll: float = 0.0        # lifted foot, once past the other one: inner edge down this much
    apart: float = 0.0             # above 0: the feet have no gap. They slide apart before any step, by
                                   # at least this hip angle, and together after the last one
    glide: float = 0.0             # above 0: walk and turn by sliding. Both ankles lean only this much,
                                   # which takes the weight off one foot, and that foot slides
    glide_hip: float = 8.0         # largest hip angle of a sliding step
    glide_shift: float = 0.6       # weight from one foot to the other [s]
    glide_time: float = 0.6        # the foot slides [s]
    arm: float = 0.0                # arm swing; 0 keeps the shoulder servos still


def _pose(**kw):
    q = dict(STAND)
    q.update({f'{k}_joint': v for k, v in kw.items()})
    return q


def _legs(left, right, lean=0.0, lift=None, lift_deg=0.0, arm=0.0):
    """Pose with flat feet. left/right: hip angles; lean: + leans the body left."""
    q = _pose(left_hip=left, left_knee=-left, right_hip=right, right_knee=-right,
              left_ankle=lean, right_ankle=lean,
              left_shoulder=-math.copysign(arm, left) if left else 0.0,
              right_shoulder=-math.copysign(arm, right) if right else 0.0)
    if lift:
        q[f'{lift}_hip_joint'] += math.radians(lift_deg) / 2
        q[f'{lift}_knee_joint'] -= math.radians(lift_deg)
    return q


SOLE_DEPTH = 0.028                         # ankle axis above the sole [m]


def push_roll(lean, cfg):
    """Foot roll that keeps the pushing foot's inner edge on the floor at a body lean."""
    reach = math.hypot(SOLE_DEPTH, cfg.sole_half)
    want = min(1.0, (SOLE_DEPTH + 2 * cfg.hip_y * math.sin(lean)) / reach)
    return math.atan2(cfg.sole_half, SOLE_DEPTH) - math.acos(want)


def _push_off(cfg, swing, legs, back=False, arm=0.0):
    """Weight goes from both feet to the foot opposite `swing` (or back again)."""
    side = 1.0 if swing == 'right' else -1.0

    def pose(s):
        lean = math.radians(cfg.push_lean) * ((1 - s) if back else s)
        q = _legs(*legs, lean=side * lean, arm=arm)
        q[f'{swing}_ankle_joint'] = side * (lean - push_roll(lean, cfg))
        return q
    return pose


# The TREKA V5 sketch, number for number: channel order left/right ankle, knee, hip.
V5_NEUTRAL, V5_DIRECTION = (85, 78, 98, 86, 80, 81), (-1, 1, -1, 1, -1, 1)
V5_MIN, V5_MAX = (55, 55, 65, 55, 50, 50), (115, 115, 130, 120, 110, 110)
V5_JOINTS = ('left_ankle', 'right_ankle', 'left_knee', 'right_knee', 'left_hip', 'right_hip')
V5_PHASES = (((-6, 0, 65, 0, 55, 0), False), ((-6, 0, 65, 0, 55, 0), True),
             ((0, -6, 0, 65, 0, 55), False), ((0, -6, 0, 65, 0, 55), True))
V5_STEPS, V5_PHASE_TIME = 40, 1.10             # stepDuration 2200 / 2


def v5_servo_degrees(move, back, step):
    """What the sketch's writeServo sends at this step (1..40): whole degrees, limited."""
    p = step / V5_STEPS
    p = p * p * (3 - 2 * p)
    p = 1 - p if back else p
    return [int(max(lo, min(hi, n + d * v * p)))
            for n, d, v, lo, hi in zip(V5_NEUTRAL, V5_DIRECTION, move, V5_MIN, V5_MAX)]


V5_HIP_STOP = 30.0                             # the servo limits end the 55 deg swing here


def v5_swing(leg, part=1.0):
    """One leg of the sketch out and back. part < 1: a smaller swing of the same shape."""
    hip = 55 if part >= 1.0 else V5_HIP_STOP * part
    knee = 65 if part >= 1.0 else 33.0 * part
    move = (-6, 0, knee, 0, hip, 0) if leg == 'left' else (0, -6, 0, knee, 0, hip)
    return [(V5_PHASE_TIME, _v5_phase(move, False)), (V5_PHASE_TIME, _v5_phase(move, True))]


def _v5_room(ball_x):
    """Largest part of a swing whose toes stay clear of a ball this far ahead of the ankles."""
    if ball_x is None:
        return 1.0
    reach = (ball_x - 0.020 - 0.007 - 0.066) / lk.L1
    return max(0.25, min(1.0, math.degrees(math.asin(max(0.0, min(1.0, reach)))) / V5_HIP_STOP))


def play_walk(distance, cfg, ball_x=None):
    """V5 walk for playing: left, right, and left again, because on the real robot the right
    leg turns it about twice as far as the left one turns it back."""
    frames = []
    for i in range(max(1, round(distance / cfg.v5_step))):
        part = _v5_room(None if ball_x is None else ball_x - i * cfg.v5_step)
        for leg in ('left', 'right', 'left'):
            frames += v5_swing(leg, part)
    return frames + [(0.4, _pose())]


def play_turn(angle, cfg, ball_x=None):
    """Turn by `angle` degrees: the left leg swings to turn left, the right one to turn right."""
    leg, each = ('left', cfg.v5_left) if angle > 0 else ('right', cfg.v5_right)
    count = max(1, math.ceil(abs(angle) / each - 0.2))
    part = max(0.35, min(1.0, abs(angle) / count / each))
    return v5_swing(leg, min(part, _v5_room(ball_x))) * count + [(0.4, _pose())]


def walk_v5(cycles):
    """walkCycle() of the sketch, repeated."""
    return [(V5_PHASE_TIME, _v5_phase(*p)) for _ in range(cycles) for p in V5_PHASES] + [(1.0, _pose())]


def _v5_phase(move, back):
    def pose(s):
        servo = v5_servo_degrees(move, back, min(V5_STEPS, int(s * V5_STEPS + 1e-6) + 1))
        q = {}
        for joint, now, n, d in zip(V5_JOINTS, servo, V5_NEUTRAL, V5_DIRECTION):
            sign = 1 if 'hip' in joint else -1 if 'knee' in joint else 1
            q[joint] = math.radians(sign * d * (now - n))
        return _pose(**q)
    return pose


def mirrored(frames):
    """The same motion with left and right swapped."""
    def swap(q):
        out = {}
        for joint, angle in q.items():
            side, rest = joint.split('_', 1)
            out[f'{OTHER[side]}_{rest}'] = -angle if rest == 'ankle_joint' else angle
        return out

    def path(target):
        return lambda s: swap(target(s))
    return [(t, path(q) if callable(q) else swap(q)) for t, q in frames]


def _walk_one_leg(distance, cfg):
    """One leg at a time. The body stays over the other foot meanwhile, then both feet stay
    planted and push it forward over the foot that has just moved."""
    a = math.radians(cfg.one_leg)
    count = max(1, math.ceil(abs(distance) / (lk.L1 * math.sin(a)) - 1e-6))
    a = math.copysign(math.asin(abs(distance) / count / lk.L1), distance)
    hip, swing, frames = {'left': 0.0, 'right': 0.0}, 'left', []

    def legs(**kw):
        return _legs(hip['left'], hip['right'], **kw)
    for _ in range(count + 1):
        last = _ == count
        stand = OTHER[swing]
        lean = math.radians(cfg.one_leg_lean_left if swing == 'right' else -cfg.one_leg_lean)
        goal = 0.0 if last else a
        frames.append((cfg.one_leg_shift, legs(lean=lean)))
        hip[swing] = (hip[swing] + goal) / 2
        frames.append((cfg.one_leg_swing / 2, legs(lean=lean, lift=swing, lift_deg=cfg.one_leg_lift)))
        hip[swing] = goal
        frames += [(cfg.one_leg_swing / 2, legs(lean=lean)), (0.15, legs(lean=lean))]
        if not last:
            hip[swing], hip[stand] = 0.0, -a
        frames += [(0.6, legs()), (0.15, legs())]
        swing = stand
    return frames


def _step(cfg, swing, before, after):
    """Lift `swing`, move both legs from hip angles `before` to `after`, put it down."""
    lean = (1.0 if swing == 'right' else -1.0) * math.radians(cfg.lean)
    arm = math.radians(cfg.arm)
    mid = tuple((a + b) / 2 for a, b in zip(before, after))
    ahead = _legs(*after, lean=lean, arm=arm)
    if after[0 if swing == 'left' else 1] > 0:      # its sole then passes the other foot's toe block
        ahead[f'{swing}_ankle_joint'] -= math.copysign(math.radians(cfg.swing_roll), lean)
    return [
        (cfg.shift_time, _push_off(cfg, swing, before, arm=arm)),
        (cfg.lift_time, _legs(*before, lean=lean, arm=arm)),
        (cfg.swing_time / 2, _legs(*mid, lean=lean, lift=swing, lift_deg=cfg.swing_lift, arm=arm)),
        (cfg.swing_time / 2, ahead),
        (cfg.lift_time, _push_off(cfg, swing, after, back=True, arm=arm)(0.0)),
        (cfg.shift_time, _push_off(cfg, swing, after, back=True, arm=arm)),
    ]


def _slide(cfg, legs):
    """Both feet flat on the floor, sliding to these hip angles."""
    return [(cfg.turn_time, _legs(*legs)), (0.3, _legs(*legs))]


def _glide_step(cfg, swing, before, after):
    """The foot `swing` slides along the floor from hip angles `before` to `after`."""
    lean = (1.0 if swing == 'right' else -1.0) * math.radians(cfg.glide)
    return [(0.75 * cfg.glide_shift, _legs(*before, lean=lean)),
            (0.25 * cfg.glide_shift, _legs(*before, lean=lean)),
            (cfg.glide_time, _legs(*after, lean=lean)),
            (0.75 * cfg.glide_shift, _legs(*after))]


def _walk_glide(distance, cfg):
    """Slide the feet forward in turn; an even number of steps, so that small turns cancel."""
    full = 2 * lk.L1 * math.sin(math.radians(cfg.glide_hip))
    count = 2 * math.ceil(abs(distance) / (2 * full) - 1e-6)
    a = math.copysign(math.asin(abs(distance) / count / (2 * lk.L1)), distance)
    now, swing = (a, -a), 'right'
    frames = _slide(cfg, now)
    for _ in range(count):
        goal = (-now[0], -now[1])
        frames += _glide_step(cfg, swing, now, goal)
        now, swing = goal, OTHER[swing]
    return frames + _slide(cfg, (0.0, 0.0))


def _walk_apart(distance, full, cfg):
    """Walk for feet that touch: they are only tilted or lifted while one is ahead of the other.

    An even number of steps ends with the same foot ahead as at the start, so the turning
    of the first and the last slide cancels.
    """
    least = 2 * lk.L1 * math.sin(math.radians(cfg.apart))
    count = 2 * math.ceil(abs(distance) / (2 * full) - 1e-6)
    if abs(distance) / count < least:
        count = max(1, math.floor(abs(distance) / least + 1e-6))
    a = math.copysign(math.asin(abs(distance) / count / (2 * lk.L1)), distance)
    now, swing = (a, -a), 'right'                      # forward: the foot behind goes first
    frames = _slide(cfg, now)
    for _ in range(count):
        goal = (-now[0], -now[1])
        frames += _step(cfg, swing, now, goal)
        now, swing = goal, OTHER[swing]
    return frames + _slide(cfg, (0.0, 0.0))


def _turn_apart(angle, cfg):
    """Turn for feet that touch: slide, step forward, slide, step back, slide."""
    a = math.radians(angle / 4 / cfg.turn_gain)        # four slides of this size
    step = _glide_step if cfg.glide > 0 else _step
    return (_slide(cfg, (a, -a)) + step(cfg, 'right' if a > 0 else 'left', (a, -a), (-a, a))
            + _slide(cfg, (a, -a)) + step(cfg, 'left' if a > 0 else 'right', (a, -a), (-a, a))
            + _slide(cfg, (0.0, 0.0)))


def walk(distance, cfg=None):
    """Walk `distance` metres (negative: backward), starting and ending feet together.

    Each full step moves the body 2 L1 sin(stride); the stride is shortened so a
    whole number of steps gives exactly the distance asked for.
    """
    cfg = cfg or Config()
    full = 2 * lk.L1 * math.sin(math.radians(cfg.stride))
    if abs(distance) < 0.003:
        return []
    if cfg.one_leg > 0:
        return _walk_one_leg(distance, cfg)
    if cfg.glide > 0:
        return _walk_glide(distance, cfg)
    if cfg.apart > 0 and abs(distance) >= 2 * lk.L1 * math.sin(math.radians(cfg.apart)) - 1e-6:
        return _walk_apart(distance, full, cfg)
    count = max(1, math.ceil(abs(distance) / full - 1e-6))
    a = math.copysign(math.asin(abs(distance) / count / (2 * lk.L1)), distance)
    frames, now, swing = [], (0.0, 0.0), 'right'
    for i in range(count + 1):
        if i == count:
            goal = (0.0, 0.0)
        else:
            goal = (-a, a) if swing == 'right' else (a, -a)
        frames += _step(cfg, swing, now, goal)
        now, swing = goal, OTHER[swing]
    return frames


def turn(angle, cfg=None):
    """Turn in place by `angle` degrees (+ left).

    One shuffle slides both feet (this is what turns the body), then closes the
    feet with a single step. The closing foot alternates, so the small forward
    and backward shifts cancel. How far a slide really turns depends on the
    floor: measure it once and set turn_gain.
    """
    cfg = cfg or Config()
    if abs(angle) < 1.0:
        return []
    if cfg.glide > 0 or cfg.apart > 0 and abs(angle) >= 4 * cfg.apart * cfg.turn_gain:
        parts = math.ceil(abs(angle) / (4 * cfg.turn * cfg.turn_gain) - 1e-6)
        return [f for _ in range(parts) for f in _turn_apart(angle / parts, cfg)]
    count = math.ceil(abs(angle) / (cfg.turn * cfg.turn_gain) - 1e-6)
    a = math.radians(angle / count / cfg.turn_gain)
    frames = []
    for i in range(count):
        frames += [(cfg.turn_time, _legs(a, -a)), (0.3, _legs(a, -a))]
        frames += _step(cfg, ('left', 'right')[i % 2], (a, -a), (0.0, 0.0))
    return frames


# ---------------------------------------------------------------- kick

PIVOT_Z = lk.HIP_HEIGHT - lk.L1 - lk.L2          # ankle axis height when standing


def _foot_frame(hip, knee):
    """Ankle x, z in the body frame and foot pitch (toe up +). Works on arrays."""
    pitch = hip + knee
    return (lk.L1 * np.sin(hip) + lk.L2 * np.sin(pitch),
            lk.HIP_HEIGHT - lk.L1 * np.cos(hip) - lk.L2 * np.cos(pitch), pitch)


def _clearance(hip, knee, lean, cfg):
    """Lowest point of the kicking foot above the floor [m]. Works on arrays."""
    ax, az, pitch = _foot_frame(hip, knee)
    low = np.full(np.shape(pitch), 1.0)
    for cx, cz in ((-0.044, -0.028), (0.066, -0.028)):
        z = az + cx * np.sin(pitch) + cz * np.cos(pitch)
        for edge in (-cfg.sole_half, cfg.sole_half):          # the sole tilts sideways with the body
            low = np.minimum(low, PIVOT_Z + (z - PIVOT_Z) * math.cos(lean)
                             + (2 * cfg.hip_y + edge) * math.sin(lean))
    return low


def contact_angles(ball_x, radius):
    """IK for the kick: hip and knee that put a level foot against the ball."""
    forward = ball_x - radius - lk.TOE[1]                       # ankle position at contact
    if abs(forward) >= lk.L1:
        raise lk.Unreachable(f'ball at {ball_x:.3f} m is out of reach')
    return lk.ik(lk.L2 + math.sqrt(lk.L1 ** 2 - forward ** 2), forward)


def kick(ball_x, foot='right', cfg=None, fixed_base=False):
    """Tap a ball whose centre is ball_x ahead of base_footprint.

    The foot stays level (knee = -hip) and swings only a few centimetres. It meets
    the ball in the middle of the swing at cfg.kick_speed. A level foot rises as it
    leaves the standing place, so the knee never has to fold to clear the floor.

    fixed_base=True: the torso is held by a stand, so no sideways lean, and no
    backswing either because the foot would drag on the floor.
    Raises lk.Unreachable when the ball is out of reach.
    """
    cfg = cfg or Config()
    side = 1.0 if foot == 'right' else -1.0
    lean = 0.0 if fixed_base else math.radians(cfg.lean)
    travel = ball_x - cfg.ball_radius - lk.TOE[1]      # toe to ball while standing
    low, high = lk.L1 * math.sin(math.radians(3)), lk.L1 * math.sin(math.radians(cfg.kick_end - 4))
    if not low <= travel <= high:
        near, far = (cfg.ball_radius + lk.TOE[1] + t for t in (low, high))
        raise lk.Unreachable(f'ball at {ball_x:.3f} m, a kick needs {near:.3f}..{far:.3f} m')

    hit, _ = contact_angles(ball_x, cfg.ball_radius)
    back = 0.0 if fixed_base else -math.radians(cfg.kick_backswing)
    end = min(max(2 * hit - back, hit + math.radians(8)), math.radians(cfg.kick_end))
    part = (hit - back) / (end - back)                 # share of the swing done at contact
    # eased swing: hip speed at contact = (end - back) * pi * sqrt(part (1 - part)) / time
    hip_speed = min(cfg.kick_speed / (lk.L1 * math.cos(hit)), cfg.joint_speed_limit)
    swing_time = (end - back) * math.pi * math.sqrt(part * (1 - part)) / hip_speed
    swing_time = max(swing_time, (end - back) * math.pi / 2 / cfg.joint_speed_limit)

    other, arm = OTHER[foot], math.radians(cfg.arm)

    def leg(hip, swing=0.0):
        return _pose(**{f'{foot}_hip': hip, f'{foot}_knee': -hip,
                        f'{foot}_ankle': side * lean, f'{other}_ankle': side * lean,
                        f'{other}_shoulder': arm * swing, f'{foot}_shoulder': -arm * swing})

    if fixed_base:
        return [(0.3, dict(STAND)), (swing_time, leg(end, 1)), (0.2, leg(end, 1)),
                (cfg.kick_return_time, dict(STAND))]
    down = _push_off(cfg, foot, (0.0, 0.0), back=True)
    return [(cfg.shift_time, _push_off(cfg, foot, (0.0, 0.0))), (cfg.lift_time, leg(0.0)),
            (0.3, leg(0.0)), (0.4, leg(back, -1)), (0.2, leg(back, -1)),
            (swing_time, leg(end, 1)), (0.2, leg(end, 1)), (cfg.kick_return_time, leg(0.0)),
            (0.3, leg(0.0)), (cfg.lift_time, down(0.0)), (cfg.shift_time, down)]


def kick_range(cfg=None, foot='right', fixed_base=False):
    """Nearest and farthest ball_x [m] that kick() accepts, to 1 mm."""
    good = []
    for mm in range(60, 200):
        try:
            kick(mm / 1000.0, foot, cfg, fixed_base)
            good.append(mm / 1000.0)
        except lk.Unreachable:
            pass
    return (min(good), max(good)) if good else (0.0, 0.0)


# ---------------------------------------------------------------- sampling

def check_limits(q):
    for j, a in q.items():
        lo, hi = LIMITS[j]
        if not lo - 1e-6 <= a <= hi + 1e-6:
            raise lk.Unreachable(f'{j} = {math.degrees(a):.1f} deg is outside '
                                 f'{math.degrees(lo):.0f}..{math.degrees(hi):.0f}')


def sample(frames, start=None, rate=RATE):
    """Keyframes -> (times, points) at `rate` Hz, each move eased in and out.

    If `start` is away from the first pose's assumed start (standing), a slow
    move to standing is added first. Points follow the order of JOINTS.
    """
    start = dict(STAND) if start is None else {j: start.get(j, 0.0) for j in JOINTS}
    frames = list(frames)
    gap = max(abs(start[j]) for j in JOINTS)
    if gap > 0.03:
        frames.insert(0, (max(1.0, gap / 0.8), dict(STAND)))
    times, points, t0, prev = [], [], 0.0, start
    for duration, target in frames:
        n = max(1, int(round(duration * rate)))
        for i in range(1, n + 1):
            s = 0.5 - 0.5 * math.cos(math.pi * i / n)
            if callable(target):                 # a path: pose as a function of 0..1
                begin, pose = target(0.0), target(s)
                pose = {j: pose[j] + (1 - s) * (prev[j] - begin[j]) for j in JOINTS}
            else:
                pose = {j: prev[j] + s * (target[j] - prev[j]) for j in JOINTS}
            check_limits(pose)
            times.append(t0 + i / rate)
            points.append([pose[j] for j in JOINTS])
        t0 += n / rate
        prev = pose
    return times, points
