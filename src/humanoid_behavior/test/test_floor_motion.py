"""A real picture of the patterned floor, seen again after a known move."""
import math
import pathlib

import cv2
import numpy as np
import pytest
from humanoid_behavior.floor_motion import floor_motion, follow_floor
from humanoid_behavior.vision import Camera, focal_from_fov, rotation_from_tilt

FLOOR = cv2.imread(str(pathlib.Path(__file__).resolve().parent / 'pictures' / 'floor.jpg'))[::2, ::2]


def camera():
    f = focal_from_fov(320, 54)
    return Camera(f, f, 160, 120, rotation_from_tilt(math.radians(50.3)), (0.028, 0.0, 0.32))


def seen_after(x, y, turn):
    """FLOOR as the camera sees it after moving (x, y) and turning left."""
    c = camera()
    k = np.array([[c.fx, 0, c.cx], [0, c.fy, c.cy], [0, 0, 1]])

    def floor_to_pixel(px, py, a):
        body = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
        r, p = body @ c.rotation, body @ c.position + (px, py, 0)
        return k @ np.c_[r.T[:, :2], -r.T @ p]
    h = floor_to_pixel(x, y, turn) @ np.linalg.inv(floor_to_pixel(0, 0, 0))
    return cv2.warpPerspective(FLOOR, h, (320, 240))


@pytest.mark.parametrize('x, y, degrees', ((0.10, 0.0, 0), (0.02, -0.01, -40), (0.05, 0.02, 25), (0, 0, 0)))
def test_known_moves(x, y, degrees):
    noise = np.random.default_rng(1).normal(0, 5, FLOOR.shape)
    after = np.clip(seen_after(x, y, math.radians(degrees)) + noise, 0, 255).astype(np.uint8)
    dx, dy, turn, _ = floor_motion(FLOOR, after, camera())
    assert (dx, dy) == pytest.approx((x, y), abs=0.006)
    assert math.degrees(turn) == pytest.approx(degrees, abs=1.5)


def test_plain_floor():
    assert floor_motion(np.full_like(FLOOR, 90), FLOOR, camera()) is None


def test_follows_a_long_turn_through_the_pictures_between():
    path = [(0.10 * k / 20, 0.0, math.radians(-100 * k / 20)) for k in range(21)]
    x, y, turn, _ = follow_floor([seen_after(*p) for p in path], camera())
    assert (x, y) == pytest.approx((0.10, 0.0), abs=0.02) and math.degrees(turn) == pytest.approx(-100, abs=5)
