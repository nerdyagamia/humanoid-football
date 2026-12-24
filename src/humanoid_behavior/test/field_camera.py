"""Draws what the head camera sees on the Gazebo field, for tests without Gazebo."""
import math

import numpy as np
from humanoid_behavior.vision import Camera, focal_from_fov

# BGR, measured in a picture from Gazebo
GOAL_COLOUR, BALL_COLOUR = (4, 111, 122), (0, 160, 240)


def head_camera(width=320, height=240, fov=100.0, tilt=0.6109):
    """The URDF's camera: 0.028 m ahead of the centre, 0.338 m high, looking down."""
    f, c, s = focal_from_fov(width, fov), math.cos(tilt), math.sin(tilt)
    rotation = [[0, -s, c], [-1, 0, 0], [0, -c, -s]]
    return Camera(f, f, width / 2, height / 2, rotation, (0.028, 0.0, 0.338)), width, height


def boxes():
    out = []
    for g in (1.5, -1.5):
        for y in (0.315, -0.315):
            out.append(((g - .015, y - .015, 0), (g + .015, y + .015, .30), GOAL_COLOUR))
        out.append(((g - .015, -.33, .30), (g + .015, .33, .33), GOAL_COLOUR))
    return out


def draw(view, robot, ball, rng=None, light=1.0):
    """robot = (x, y, yaw), ball = (x, y) on the field -> BGR picture."""
    camera, width, height = view
    u, v = np.meshgrid(np.arange(width) + .5, np.arange(height) + .5)
    ray = np.stack([(u - camera.cx) / camera.fx, (v - camera.cy) / camera.fy, np.ones_like(u)], -1)
    c, s = math.cos(robot[2]), math.sin(robot[2])
    turn = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    d = ray @ (turn @ camera.rotation).T
    o = turn @ camera.position + np.array([robot[0], robot[1], 0])
    d = np.where(np.abs(d) < 1e-9, 1e-9, d)
    image, near = np.full(d.shape, 200.0), np.full(u.shape, np.inf)
    t = np.where(d[..., 2] < 0, -o[2] / d[..., 2], np.inf)
    ok = np.isfinite(t)
    x, y = o[0] + np.where(ok, t, 0) * d[..., 0], o[1] + np.where(ok, t, 0) * d[..., 1]
    image[ok], near[ok] = (128, 128, 128), t[ok]
    grass = ok & (abs(x) < 1.7) & (abs(y) < 1.2)
    image[grass] = (89, 139, 82)
    line = grass & (((abs(abs(y) - 1) < .01) & (abs(x) < 1.5))
                    | (((abs(abs(x) - 1.5) < .01) | (abs(x) < .01)) & (abs(y) < 1)))
    image[line] = (255, 255, 255)
    for low, high, colour in boxes():
        a, b = (np.array(low) - o) / d, (np.array(high) - o) / d
        t0, t1 = np.minimum(a, b).max(-1), np.maximum(a, b).min(-1)
        hit = (t0 < t1) & (t0 > 0) & (t0 < near)
        image[hit], near[hit] = colour, t0[hit]
    centre = np.array([ball[0], ball[1], .02]) - o
    dd, dc = (d * d).sum(-1), d @ centre
    disc = dc * dc - dd * (centre @ centre - .02 ** 2)
    t = (dc - np.sqrt(np.maximum(disc, 0))) / dd
    hit = (disc > 0) & (t > 0) & (t < near)
    normal = (d * t[..., None] - centre) / .02
    shade = np.clip(normal @ np.array([.27, -.18, .9]), 0, 1) * .6 + .4
    image[hit] = (np.array(BALL_COLOUR) * shade[..., None])[hit]
    image *= light
    if rng is not None:
        image += rng.normal(0, 6, image.shape)
    return np.clip(image, 0, 255).astype(np.uint8)


def to_robot(robot, point):
    dx, dy = point[0] - robot[0], point[1] - robot[1]
    c, s = math.cos(robot[2]), math.sin(robot[2])
    return c * dx + s * dy, -s * dx + c * dy
