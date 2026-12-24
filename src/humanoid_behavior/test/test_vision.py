"""Vision on drawn pictures, then whole matches played from pictures alone."""
import math
import random

import numpy as np
import pytest
from field_camera import draw, head_camera, to_robot
from humanoid_behavior.brain import Brain, BrainConfig
from humanoid_behavior.vision import VisionConfig, look

CFG = VisionConfig(use_goal=True)
SIM = head_camera()
ESP32_CAM = head_camera(320, 240, 65)          # QVGA, standard lens


@pytest.mark.parametrize('view, near', ((SIM, 0.11), (ESP32_CAM, 0.24)), ids=('sim', 'esp32cam'))
def test_positions(view, near):
    rng = np.random.default_rng(3)
    for distance in (near, 0.35, 0.6, 1.0):
        for side in (-0.3, 0.0, 0.3):
            robot = (-0.3, 0.1, 0.05)
            a = robot[2] + side
            ball = (robot[0] + distance * math.cos(a), robot[1] + distance * math.sin(a))
            found, _ = look(draw(view, robot, ball, rng, 0.8), view[0], CFG)
            assert math.dist(found[:2], to_robot(robot, ball)) < 0.01 + 0.03 * distance
    goal = look(draw(view, robot, (9, 9), rng, 0.8), view[0], CFG)[1]
    assert math.dist(goal[:2], to_robot(robot, (1.5, 0))) < 0.15


def test_nothing_there():
    picture = draw(SIM, (0.0, 0.0, math.pi / 2), (0.0, -0.8), np.random.default_rng(0))
    assert look(picture, SIM[0], CFG) == (None, None)


def play(seed, view, limit=1500.0):
    """Seen only through the camera: seconds to the first good left kick, or None."""
    r, rng, brain = random.Random(seed), np.random.default_rng(seed), Brain(BrainConfig())
    x, y, a = -0.3 + r.uniform(-.1, .1), r.uniform(-.4, .4), r.uniform(-3, 3)
    ball, t = [r.uniform(-.1, .7), r.uniform(-.5, .5)], 0.0
    while t < limit:
        t += 0.2
        picture = draw(view, (x, y, a), ball, rng, r.uniform(.7, 1.05))
        found, goal = look(picture, view[0], CFG)
        if found:
            brain.see_ball(found[0], found[1], t)
        if goal:
            brain.see_goal(goal[0], goal[1], t)
        move = brain.tick(t)
        if not move:
            continue
        a0 = a
        if move.kind == 'walk':
            d = move.value * r.gauss(1, .03)
            side = r.gauss(0, .005)
            x, y = x + d * math.cos(a) - side * math.sin(a), y + d * math.sin(a) + side * math.cos(a)
            a += r.gauss(0, .02)
            t += abs(d) / .0145 + 3.5
        elif move.kind == 'turn':
            a += brain.turn_command(move) * r.gauss(.95, .07)
            t += abs(move.value) / .03
        else:
            t += 6
            bx, by = to_robot((x, y, a), ball)
            if move.foot == 'left' and .091 < bx < .125 and -.032 < by - .038 < .020:
                return t
        brain.motion_finished(True, t, a - a0 + r.gauss(0, .02))
    return None


@pytest.mark.parametrize('view', (SIM, ESP32_CAM), ids=('sim', 'esp32cam'))
def test_matches_from_pictures(view):
    assert all(play(s, view) for s in range(10))


def test_picture_from_gazebo():
    """A real picture of the start: ball at field (0, -0.035), robot at (-0.3, 0)."""
    import pathlib

    import cv2
    picture = cv2.imread(str(pathlib.Path(__file__).parent / 'pictures' / 'gazebo_start.png'))
    ball, goal = look(picture, SIM[0], CFG)
    assert math.dist(ball[:2], (0.30, -0.035)) < 0.01
    assert math.dist(goal[:2], (1.80, 0.0)) < 0.08


@pytest.mark.parametrize('view', (SIM, ESP32_CAM), ids=('sim', 'esp32cam'))
def test_the_goal_frame_is_not_a_ball(view):
    rng = np.random.default_rng(5)
    for _ in range(60):
        robot = (rng.uniform(-1.2, 1.2), rng.uniform(-.8, .8), rng.uniform(-3.1, 3.1))
        assert look(draw(view, robot, (9, 9), rng, 0.8), view[0], CFG)[0] is None
