"""Whole matches in a small top-down simulation with imperfect walking and seeing."""
import math
import random

import pytest
from humanoid_behavior import brain as bm
from humanoid_behavior.brain import Brain, BrainConfig
from humanoid_behavior.planner import Move, PlannerConfig, can_kick, next_move

GOAL = (1.5, 0.0)


def goal_mode():
    return BrainConfig(use_goal=True, planner=PlannerConfig(foot='both'))


def match(seed, near_limit=0.10, limit=3600.0, trace=None, noise=1.0, imu=True, cfg=None):
    """Returns (scored, seconds, times the feet hit the ball by accident)."""
    r = random.Random(seed)
    b = Brain(cfg or goal_mode())
    own_goal = (-1.5, 0.0)               # same colour as the goal to attack

    def error(sigma):
        return r.gauss(0, sigma) * noise

    x, y, a = -0.3 + r.uniform(-.2, .2), r.uniform(-.5, .5), r.uniform(-.4, .4)
    ball = [r.uniform(-.2, .8), r.uniform(-.6, .6)]
    turn_scale, walk_scale = 1 + error(.12), 1 + error(.03)
    t = bumps = 0
    last_seen = 0

    def rel(p):
        dx, dy = p[0] - x, p[1] - y
        return math.cos(a) * dx + math.sin(a) * dy, -math.sin(a) * dx + math.cos(a) * dy

    def bump():
        bx, by = rel(ball)
        return -0.064 < bx < 0.086 and abs(by) < 0.088
    while t < limit:
        t += 0.1
        for p, see in ((ball, b.see_ball), (GOAL, b.see_goal), (own_goal, b.see_goal)):
            px, py = rel(p)
            d = math.hypot(px, py)
            if px > 0 and abs(math.atan2(py, px)) < math.radians(48) and near_limit < d < 3:
                see(px + error(.003 + .02 * d), py + error(.002 + .015 * d), t)
        m = b.tick(t)
        if m is None:
            continue
        if trace is not None:
            trace.append((round(t), b.state, m.kind, round(m.value, 3), m.foot, rel(ball)))
        a0 = a
        if m.kind == 'walk':
            t += abs(m.value) / .0145 + 3.5
            d = m.value * walk_scale * (1 + error(.02))
            hit = False
            side = error(.006)            # drifts sideways while walking
            x, y = x - side * math.sin(a), y + side * math.cos(a)
            for _ in range(20):
                x, y = x + d / 20 * math.cos(a), y + d / 20 * math.sin(a)
                hit |= bump()
            bumps += hit
            a += error(.02)
        elif m.kind == 'turn':
            t += abs(m.value) / .03
            a += b.turn_command(m) * turn_scale * (1 + error(.05))
            x, y = x + error(.005), y + error(.005)
            bumps += bump()
        else:
            t += 6
            bx, by = rel(ball)
            inside = by + .038 if m.foot == 'right' else .038 - by      # from the foot, inwards
            if .091 < bx < .125 and -.020 < inside < .032:
                if not b.cfg.use_goal:
                    return m.foot, t, bumps
                h = a + error(.04)
                far = r.uniform(.6, 2.5)
                nx, ny = ball[0] + far * math.cos(h), ball[1] + far * math.sin(h)
                if nx < -1.5 and abs(ball[1] + math.tan(h) * (-1.5 - ball[0])) < .28:
                    return False, t, 99                    # own goal
                if ball[0] < 1.5 <= nx and abs(ball[1] + math.tan(h) * (1.5 - ball[0])) < .28:
                    return True, t, bumps
                ball = [max(-1.3, min(1.3, nx)), max(-.9, min(.9, ny))]
        b.motion_finished(True, t, a - a0 + error(.02) if imu else None)
        last_seen = t
    return False, last_seen, bumps


@pytest.mark.parametrize('near_limit', (0.10, 0.20))
def test_scores_from_random_starts(near_limit):
    """0.20 m: a camera that cannot see the ball at the robot's feet."""
    results = [match(s, near_limit) for s in range(25)]
    assert sum(r[0] for r in results) >= 24


@pytest.mark.parametrize('near_limit', (0.10, 0.20))
@pytest.mark.parametrize('noise', (0.0, 1.0))
def test_walks_to_the_ball_and_kicks_with_the_left_foot(near_limit, noise):
    results = [match(s, near_limit, 1200.0, noise=noise, cfg=BrainConfig()) for s in range(40)]
    assert all(r[0] == 'left' for r in results)


def test_perfect_measurements_do_not_loop():
    """Without noise nothing shakes the robot out of an endless back and forth."""
    assert all(match(s, noise=0.0, limit=1500.0)[0] for s in range(150, 200))


def test_kick_only_when_aimed():
    cfg = PlannerConfig(foot='both')
    assert can_kick((0.105, -0.038), (1.5, 0.0), cfg) == 'right'
    assert can_kick((0.105, 0.038), (1.5, 0.0), cfg) == 'left'
    assert can_kick((0.105, -0.038), (0.1, 1.5), cfg) is None
    assert can_kick((0.105, 0.0), (1.5, 0.0), cfg) is None
    assert next_move((0.6, -0.038), (2.0, 0.0), cfg).kind == 'walk'


def test_accepted_kicks_are_possible():
    motions = pytest.importorskip('humanoid_kinematics.motions')
    cfg, (lo, hi) = PlannerConfig(), motions.kick_range()
    assert lo <= cfg.kick_x_min and cfg.kick_x_max <= hi


def test_waits_for_a_rolling_ball():
    b, t = Brain(), 0.0
    b.tick(t)
    for i in range(20):
        t += 0.1
        b.see_ball(0.5 + 0.03 * i, 0, t)
        b.see_goal(2, 0, t)
        assert b.tick(t) is None
    for _ in range(6):
        t += 0.1
        b.see_ball(1.1, 0, t)
        b.see_goal(2, 0, t)
        move = b.tick(t)
        if move:
            break
    assert move and move.kind == 'walk'


def test_fall_and_recovery():
    b = Brain()
    b.tick(0.0)
    assert b.tick(1.0, fallen=True) is None and b.state == bm.FALLEN
    assert b.tick(2.0) is None and b.state == bm.RECOVER


def test_fixed_base_only_kicks():
    b = Brain(BrainConfig(fixed_base=True, planner=PlannerConfig(foot='right')))
    t, kinds = 0.0, set()
    for i in range(200):
        t += 0.1
        b.see_ball(0.3 if i < 100 else 0.105, -0.038, t)
        move = b.tick(t)
        if move:
            kinds.add(move.kind)
            b.motion_finished(True, t)
    assert kinds == {'kick'}


def test_dead_reckoning():
    track = bm.Track(4)
    track.add(1.0, 0.0)
    track.update()
    track.moved(0.2, 0.0)
    track.moved(0.0, math.pi / 2)
    assert track.position == pytest.approx((0.0, -0.8))
    assert isinstance(Move('walk', 0.1), Move)


def test_learns_how_far_it_really_turns():
    b, t = Brain(), 0.0
    for _ in range(6):
        while (move := b.tick(t)) is None:
            t += 0.1
        assert move.kind in ('turn', 'walk')
        b.motion_finished(True, t, 1.5 * b.turn_command(move) if move.kind == 'turn' else 0.0)
    assert b.turn_ratio == pytest.approx(1.5, abs=0.1)


def test_learns_how_far_it_really_walks():
    """A robot that covers 45 % of each walk is asked for more, and gets there."""
    from humanoid_behavior.brain import Brain
    brain, x, now, walks = Brain(), 0.55, 0.0, 0
    for _ in range(4000):
        now += 0.05
        brain.see_ball(x, 0.032, now)
        move = brain.tick(now)
        if move is None:
            continue
        if move.kind == 'kick':
            break
        assert move.kind == 'walk'
        walks += 1
        x -= 0.45 * brain.walk_command(move)
        now += 5.0
        brain.motion_finished(True, now)
    assert move.kind == 'kick' and 0.09 < x < 0.122 and walks < 9
    assert brain.walk_ratio == pytest.approx(0.45, abs=0.12)


def test_floor_pattern_does_not_replace_the_ball_at_the_feet():
    """The ball went out of view on the last step and a patch of floor looked like a ball."""
    from humanoid_behavior.brain import Brain, BrainConfig
    from humanoid_behavior.planner import Move, PlannerConfig
    brain = Brain(BrainConfig(need_goal=False, planner=PlannerConfig(foot='left', foot_y=0.024)))

    def look(now, x, y):
        for k in range(4):
            brain.see_ball(x, y, now + 0.6 + 0.1 * k)
        return brain.tick(now + 2.5)
    brain.tick(0.0)
    look(0.0, 0.14, 0.03)
    brain.running = Move('walk', 0.032)
    brain.motion_finished(True, 10.0)
    assert look(10.0, 0.14, -0.14).kind == 'kick'
    brain.running = Move('walk', -0.10)           # further away the camera is believed again
    brain.motion_finished(True, 20.0)
    look(20.0, 0.25, -0.10)
    assert brain.ball.position == pytest.approx((0.25, -0.10))


def test_learns_each_turning_side_from_the_ball():
    """No gyro: right turns reach 40 %, left turns 80 %."""
    from humanoid_behavior.brain import Brain, BrainConfig
    from humanoid_behavior.planner import Move
    brain, real, t = Brain(BrainConfig(need_goal=False)), {1: 0.8, -1: 0.4}, 0.0
    bearing = 0.0
    for k in range(12):
        side = 1 if k % 2 else -1
        brain.ball.position, brain.ball.age = (0.3 * math.cos(bearing), 0.3 * math.sin(bearing)), 0
        move = Move('turn', side * 0.3)
        brain.turn_from = (move.value, bearing)
        bearing -= brain.turn_command(move) * real[side]
        brain.ball.position = (0.3 * math.cos(bearing), 0.3 * math.sin(bearing))
        brain._learn_turn()
    assert brain.seen_turn[1] == pytest.approx(0.8, abs=0.05)
    assert brain.seen_turn[-1] == pytest.approx(0.4, abs=0.05)


def test_walks_straight_to_a_ball_in_line_with_the_foot():
    from humanoid_behavior.planner import PlannerConfig, next_move
    cfg = PlannerConfig(foot='left', foot_y=0.024, walk_speed=0.0027, turn_speed=0.095, max_walk=0.054)
    for x in (0.125, 0.14, 0.15, 0.165, 0.20, 0.30):
        for y in (0.01, 0.02, 0.024, 0.03, 0.04):
            move = next_move((x, y), None, cfg)
            assert move.kind == 'walk' and move.value > 0, (x, y, move)
