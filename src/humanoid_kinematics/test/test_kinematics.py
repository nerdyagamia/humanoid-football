import math
import random

import pytest
from humanoid_kinematics import leg_kinematics as lk
from humanoid_kinematics import motions
from humanoid_kinematics.fall_logic import FallLogic, tilt_from_quaternion


def test_fk_of_ik_is_the_target():
    random.seed(1)
    for _ in range(2000):
        t1, t2 = random.uniform(-1.5, 1.5), random.uniform(-2.0, -0.01)
        x, y = lk.fk(t1, t2)
        a, b = lk.ik(x, y)
        assert math.dist(lk.fk(a, b), (x, y)) < 1e-9
        assert (a, b) == pytest.approx((t1, t2), abs=1e-6)


def test_toe_ik_and_limits():
    for forward in (0.02, 0.06, 0.09):
        t = lk.ik_toe(0.15, forward)
        assert math.dist(lk.fk_toe(*t), (0.15, forward)) < 1e-9
        assert lk.within_limits(*t)


def test_standing_toe_matches_urdf():
    x, z = lk.leg_to_base(*lk.fk_toe(0.0, 0.0))
    assert (x, z) == pytest.approx((0.066, 0.023))


def test_unreachable():
    with pytest.raises(lk.Unreachable):
        lk.ik(0.3, 0.0)
    for ball_x in (0.05, 0.3):
        with pytest.raises(lk.Unreachable):
            motions.kick(ball_x)


@pytest.mark.parametrize('fixed', (False, True))
def test_kick_is_gentle_and_clears_floor_and_ball(fixed):
    cfg = motions.Config()
    lean = 0.0 if fixed else math.radians(cfg.lean)
    lo, hi = motions.kick_range(cfg, fixed_base=fixed)
    assert lo <= 0.092 and hi >= 0.119       # what the planner accepts
    for foot, first in (('left', 0), ('right', 3)):
        for mm in range(math.ceil(lo * 1000), int(hi * 1000), 3):
            frames = motions.kick(mm / 1000, foot, cfg, fixed)
            times, pts = motions.sample(frames)
            speed = max(abs(b - a) for p, q in zip(pts, pts[1:]) for a, b in zip(p, q)) * motions.RATE
            assert speed < cfg.joint_speed_limit + 0.05
            assert max(abs(q[first + j]) for q in pts for j in (0, 1)) <= math.radians(cfg.kick_end + 0.1)
            swing = 1 if fixed else 5
            begin = sum(f[0] for f in frames[:swing])
            lifted = 0.0 if fixed else cfg.shift_time + cfg.lift_time
            for t, q in zip(times, pts):
                if lifted <= t <= begin + frames[swing][0]:
                    assert motions._clearance(q[first], q[first + 1], lean, cfg) > -1e-6
                if t <= begin:                      # must not touch the ball early
                    assert motions._foot_frame(q[first], q[first + 1])[0] + 0.066 < mm / 1000 - 0.020


def test_kick_ik_meets_the_ball():
    for ball_x in (0.092, 0.105, 0.12):
        toe = lk.leg_to_base(*lk.fk_toe(*motions.contact_angles(ball_x, 0.020)))
        assert toe[0] == pytest.approx(ball_x - 0.020, abs=1e-6)


def test_gazebo_pose_parser():
    from humanoid_kinematics.kick_test import from_robot, parse_poses, to_robot
    text = '''header {
  stamp {
    sec: 4
  }
}
pose {
  name: "ball"
  id: 60
  position {
    x: -0.16
    y: -0.038
    z: 0.0325
  }
  orientation {
    w: 1
  }
}
pose {
  name: "humanoid"
  id: 90
  position {
    x: -0.3
    z: 2e-03
  }
  orientation {
    z: 0.70710678
    w: 0.70710678
  }
}
'''
    p = parse_poses(text)
    assert p['ball'][:3] == (-0.16, -0.038, 0.0325)
    assert p['humanoid'][2] == 0.002 and p['humanoid'][3] == pytest.approx(math.pi / 2)
    assert to_robot(p['humanoid'], from_robot(p['humanoid'], 0.1, -0.04)) == pytest.approx((0.1, -0.04))


def test_motions_end_standing():
    for frames in (motions.walk(0.2), motions.walk(-0.07), motions.turn(33), motions.kick(0.105)):
        times, pts = motions.sample(frames)
        assert max(map(abs, pts[-1])) < 1e-6
        assert all(b > a for a, b in zip(times, times[1:]))


def test_start_pose_is_blended():
    _, pts = motions.sample([], {'left_hip_joint': 0.5})
    assert abs(pts[0][0] - 0.5) < 0.05 and abs(pts[-1][0]) < 1e-9


def test_fall_logic():
    f = FallLogic()
    assert not f.update(math.radians(16), 0.0)
    assert not f.update(math.radians(60), 1.0)
    assert not f.update(math.radians(60), 1.1)
    assert f.update(math.radians(60), 1.3)
    assert f.update(math.radians(5), 2.0)
    assert not f.update(math.radians(5), 3.6)
    assert tilt_from_quaternion(math.sin(0.5), 0, 0, math.cos(0.5)) == pytest.approx(1.0)


def test_fall_direction():
    from types import SimpleNamespace as Q

    from humanoid_kinematics.free_test import fall_direction, roll_pitch
    s, c = math.sin(math.radians(30)), math.cos(math.radians(30))
    for q, want in ((Q(x=s, y=0, z=0, w=c), 'to its right'), (Q(x=-s, y=0, z=0, w=c), 'to its left'),
                    (Q(x=0, y=s, z=0, w=c), 'forward'), (Q(x=0, y=-s, z=0, w=c), 'backward')):
        angle = roll_pitch(q)
        assert max(map(abs, angle)) == pytest.approx(60)
        assert fall_direction(*angle) == want


def test_walk_of_the_treka_v5_sketch():
    """Leg out and back, left then right, in whole servo degrees; ends standing."""
    times, points = motions.sample(motions.walk_v5(2))
    q = [dict(zip(motions.JOINTS, p)) for p in points]
    assert times[-1] == pytest.approx(2 * 4.4 + 1.0, abs=0.1) and max(abs(v) for v in points[-1]) < 1e-6
    for leg, hip, knee in (('left', 30, 33), ('right', 29, 34)):
        assert max(p[f'{leg}_hip_joint'] for p in q) == pytest.approx(math.radians(hip))
        assert min(p[f'{leg}_knee_joint'] for p in q) == pytest.approx(-math.radians(knee))


def test_new_walk_moves_one_leg_at_a_time():
    cfg = motions.Config(one_leg=16.0)
    for distance in (0.135, 0.02, -0.08):
        last = {'left': 0.0, 'right': 0.0}
        for _, target in motions.walk(distance, cfg):
            now = {leg: target[f'{leg}_hip_joint'] for leg in last}
            leaning = abs(target['left_ankle_joint']) > 0.01
            moved = [leg for leg in last if abs(now[leg] - last[leg]) > math.radians(4)]
            assert len(moved) < 2 or not leaning       # both only while both feet are planted
            last = now
        assert max(abs(v) for v in target.values()) < 1e-6
        motions.sample(motions.walk(distance, cfg))


def test_touching_feet_are_never_tilted_side_by_side():
    """The real robot: no gap between the feet, so a tilted or lifted foot must be ahead or behind."""
    cfg = motions.Config(hip_y=0.030, lean=10.0, push_lean=6.5, apart=6.0, swing_roll=12.0, turn_gain=0.44)
    for frames in (motions.walk(0.13, cfg), motions.walk(0.05, cfg), motions.walk(-0.08, cfg),
                   motions.turn(15, cfg), motions.turn(-30, cfg)):
        _, points = motions.sample(frames)
        q = [dict(zip(motions.JOINTS, p)) for p in points]
        for p in q:
            level = abs(p['left_ankle_joint'] - p['right_ankle_joint']) < math.radians(1)
            apart = abs(math.sin(p['left_hip_joint']) - math.sin(p['right_hip_joint'])) * 0.082
            assert level or apart > 0.0155 or abs(p['left_knee_joint'] + p['left_hip_joint']) > 0.01 \
                or abs(p['right_knee_joint'] + p['right_hip_joint']) > 0.01
        assert max(abs(v) for v in points[-1]) < 1e-6


def test_sliding_barely_moves_the_ankles_and_never_lifts():
    cfg = motions.Config(hip_y=0.030, glide=3.0, turn_gain=0.44)
    for frames in (motions.walk(0.13, cfg), motions.walk(0.01, cfg), motions.walk(-0.08, cfg),
                   motions.turn(15, cfg), motions.turn(-45, cfg), motions.turn(4, cfg)):
        _, points = motions.sample(frames)
        for p in points:
            q = dict(zip(motions.JOINTS, p))
            for side in ('left', 'right'):
                assert abs(q[f'{side}_ankle_joint']) <= math.radians(3.0) + 1e-6
                assert q[f'{side}_knee_joint'] == pytest.approx(-q[f'{side}_hip_joint'], abs=1e-6)
        assert max(abs(v) for v in points[-1]) < 1e-6


def test_mirrored_walk_swaps_left_and_right():
    cfg = motions.Config(one_leg=16.0, one_leg_lean_left=20.0)
    _, a = motions.sample(motions.walk(0.135, cfg))
    _, b = motions.sample(motions.mirrored(motions.walk(0.135, cfg)))
    for p, q in zip(a, b):
        p, q = dict(zip(motions.JOINTS, p)), dict(zip(motions.JOINTS, q))
        for one, other in (('left', 'right'), ('right', 'left')):
            assert q[f'{one}_hip_joint'] == pytest.approx(p[f'{other}_hip_joint'])
            assert q[f'{one}_knee_joint'] == pytest.approx(p[f'{other}_knee_joint'])
            assert q[f'{one}_ankle_joint'] == pytest.approx(-p[f'{other}_ankle_joint'])
    first = next(p for p in b if max(map(abs, (p[0], p[3]))) > 0.05)
    assert abs(first[motions.JOINTS.index('right_hip_joint')]) > 0.05      # the right leg starts


def test_playing_uses_the_v5_swings():
    cfg = motions.Config(v5_step=0.018)
    def swings(frames, leg):
        _, points = motions.sample(frames)
        hip = [p[motions.JOINTS.index(f'{leg}_hip_joint')] for p in points]
        assert max(map(abs, points[-1])) < 1e-6
        return sum(a < 0.06 <= b for a, b in zip(hip, hip[1:])), max(hip)
    assert swings(motions.play_turn(30, cfg), 'left')[0] == 3 and swings(motions.play_turn(30, cfg), 'right')[0] == 0
    assert swings(motions.play_turn(-30, cfg), 'right')[0] == 2 and swings(motions.play_turn(-30, cfg), 'left')[0] == 0
    walk = motions.play_walk(0.036, cfg)
    assert swings(walk, 'left')[0] == 4 and swings(walk, 'right')[0] == 2
    far, near = swings(walk, 'left')[1], swings(motions.play_walk(0.018, cfg, ball_x=0.125), 'left')[1]
    assert far == pytest.approx(math.radians(30)) and 0.066 + motions.lk.L1 * math.sin(near) < 0.125 - 0.020
