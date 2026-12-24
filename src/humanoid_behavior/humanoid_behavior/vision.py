"""Find the ball and the goal in a camera picture and place them on the floor.

No ROS here. Pictures are BGR arrays. Results are (x forward, y left) in metres in
base_footprint. Colour gives the pixels; the camera's height and tilt give the
distance, because the ball and the goal posts stand on a flat floor.
"""
import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class VisionConfig:
    ball_hsv: tuple = (6, 150, 55, 22, 255, 255)      # low H S V, high H S V (OpenCV: H 0..179)
    goal_hsv: tuple = (25, 120, 60, 36, 255, 255)
    use_goal: bool = False                            # look for the goal too
    ball_radius: float = 0.020                        # [m]
    goal_width: float = 0.63                          # between the post centres [m]
    ball_min_pixels: int = 5
    goal_min_pixels: int = 30
    max_distance: float = 3.0


class Camera:
    """Pinhole camera at a known place. rotation: optical frame -> base_footprint."""

    def __init__(self, fx, fy, cx, cy, rotation, position):
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy
        self.rotation = np.asarray(rotation, float)
        self.position = np.asarray(position, float)

    def to_plane(self, u, v, z):
        """Point where the ray through pixel (u, v) meets the height z, or None."""
        ray = self.rotation @ np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        if ray[2] > -1e-3:                            # at or above the horizon
            return None
        s = (z - self.position[2]) / ray[2]
        return self.position + s * ray if s > 0 else None

    def depth(self, point):
        """Distance along the camera's viewing axis."""
        return float(self.rotation[:, 2] @ (np.asarray(point) - self.position))


def focal_from_fov(width, fov_deg):
    return width / 2 / math.tan(math.radians(fov_deg) / 2)


def rotation_from_quaternion(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def colour_mask(hsv, limits):
    """Pixels inside the limits. low H > high H wraps round through red."""
    lo, hi = np.array(limits[:3]), np.array(limits[3:])
    if lo[0] <= hi[0]:
        return cv2.inRange(hsv, lo, hi)
    return (cv2.inRange(hsv, lo, np.array([179, hi[1], hi[2]]))
            | cv2.inRange(hsv, np.array([0, lo[1], lo[2]]), hi))


def _loosened(limits):
    """Wider colour limits, to see whether a patch is part of something bigger."""
    h0, s0, v0, h1, s1, v1 = limits
    return ((h0 - 7) % 180, max(40, s0 - 50), max(30, v0 - 40), (h1 + 7) % 180, s1, v1)


def _circle(contour, width, height):
    """Centre and radius. The part of a ball cut off by the picture edge is ignored."""
    points = contour[:, 0, :].astype(float)
    (u, v), radius = cv2.minEnclosingCircle(contour)
    inside = ((points[:, 0] > 0) & (points[:, 0] < width - 1)
              & (points[:, 1] > 0) & (points[:, 1] < height - 1))
    if inside.all() or inside.sum() < 6:
        return u, v, radius + 0.5
    p = points[inside]
    a = np.c_[2 * p, np.ones(len(p))]
    fit = np.linalg.lstsq(a, (p ** 2).sum(1), rcond=None)[0]
    square = fit[2] + fit[0] ** 2 + fit[1] ** 2
    return (fit[0], fit[1], math.sqrt(square) + 0.5) if square > 0 else (u, v, radius + 0.5)


def find_ball(hsv, camera, cfg):
    """Returns (x, y, (u, v, radius)) or None."""
    height, width = hsv.shape[:2]
    mask = colour_mask(hsv, cfg.ball_hsv)
    _, similar, stats, _ = cv2.connectedComponentsWithStats(
        colour_mask(hsv, _loosened(cfg.ball_hsv)))
    best = None
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    for contour in contours:
        x0, y0, w, h = cv2.boundingRect(contour)
        pixels = cv2.countNonZero(mask[y0:y0 + h, x0:x0 + w])
        if pixels < cfg.ball_min_pixels:
            continue
        u, v, radius = _circle(contour, width, height)
        point = camera.to_plane(u, v, cfg.ball_radius)
        if point is None or math.hypot(point[0], point[1]) > cfg.max_distance:
            continue
        # A ball at that place must have about this size; other orange things do not.
        expected = camera.fx * cfg.ball_radius / max(0.02, camera.depth(point))
        ratio = radius / (expected + 0.5)
        x, y = contour[0, 0]
        whole = stats[similar[y, x], cv2.CC_STAT_AREA] if similar[y, x] else pixels
        alone = whole < 2.5 * math.pi * (expected + 1.0) ** 2
        if 0.55 < ratio < 1.8 and alone and (best is None or pixels > best[0]):
            best = (pixels, (float(point[0]), float(point[1]),
                             (float(u), float(v), float(radius))))
    return best[1] if best else None


def pick_ball(candidates, camera, cfg):
    """[(confidence, u, v, radius)] of the ball model -> (x, y, (u, v, radius)) or None.

    The surest one that is as big as the ball would be at that place on the floor:
    the model also takes lamps and chair backs for balls.
    """
    for _, u, v, radius in candidates:
        point = camera.to_plane(u, v, cfg.ball_radius)
        if point is None or math.hypot(point[0], point[1]) > cfg.max_distance:
            continue
        expected = camera.fx * cfg.ball_radius / max(0.02, camera.depth(point))
        if 0.6 < radius / (expected + 0.5) < 1.7:
            return float(point[0]), float(point[1]), (u, v, radius)
    return None


def tilt_from_ball(v, distance, camera, radius):
    """How far the camera looks down [rad], from a ball at a known distance straight ahead."""
    down = math.atan2(camera.position[2] - radius, distance - camera.position[0])
    return down - math.atan2(v - camera.cy, camera.fy)


def rotation_from_tilt(tilt):
    """Optical frame -> base_footprint for a camera that looks ahead and down."""
    c, s = math.cos(tilt), math.sin(tilt)
    return np.array([[0, -s, c], [-1, 0, 0], [0, -c, -s]], float)


def find_goal(hsv, camera, cfg):
    """Middle of the goal line: (x, y, ((u, v), (u, v)) feet of the posts) or None.

    Both posts must be seen down to the floor; their distance must be a goal's width.
    """
    height, width = hsv.shape[:2]
    mask = colour_mask(hsv, cfg.goal_hsv)
    # Keep the frame and drop small patches of a similar colour, such as the ball's rim.
    joined = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(joined)
    sizes = stats[1:, cv2.CC_STAT_AREA]
    if sizes.size == 0:
        return None
    keep = np.flatnonzero(sizes >= 0.25 * sizes.max()) + 1
    rows, cols = np.nonzero((mask > 0) & np.isin(labels, keep))
    if rows.size < cfg.goal_min_pixels:
        return None
    middle = (cols.min() + cols.max()) / 2
    feet, places = [], []
    for side in (cols < middle, cols >= middle):
        r, c = rows[side], cols[side]
        if r.size < cfg.goal_min_pixels // 3:
            return None
        low = r.max()
        foot = (float(np.median(c[r >= low - 1])), float(low) + 1.0)
        if low >= height - 2 or not 1 < foot[0] < width - 2:
            return None                               # cut off by the picture edge
        point = camera.to_plane(foot[0], foot[1], 0.0)
        if point is None or math.hypot(point[0], point[1]) > cfg.max_distance:
            return None
        feet.append(foot)
        places.append(point)
    gap = math.hypot(*(places[0] - places[1])[:2])
    if not 0.65 < gap / cfg.goal_width < 1.35:
        return None
    centre = (places[0] + places[1]) / 2
    return float(centre[0]), float(centre[1]), tuple(feet)


def look(image, camera, cfg):
    """Returns (ball, goal), each as above or None."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    return find_ball(hsv, camera, cfg), find_goal(hsv, camera, cfg) if cfg.use_goal else None


def annotate(image, ball, goal):
    """A copy of the picture with what was found drawn on it."""
    out = cv2.resize(image, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
    if ball:
        u, v, radius = ball[2]
        cv2.circle(out, (int(2 * u), int(2 * v)), int(2 * radius) + 3, (255, 0, 255), 2)
    if goal:
        for u, v in goal[2]:
            cv2.drawMarker(out, (int(2 * u), int(2 * v)), (255, 0, 0), cv2.MARKER_CROSS, 16, 2)
    lines = ['ball: ' + (f'{ball[0]:.2f} m ahead, {ball[1]:+.2f} left' if ball else 'not seen')]
    if goal:
        lines.append(f'goal: {goal[0]:.2f} m ahead, {goal[1]:+.2f} left')
    cv2.rectangle(out, (0, 0), (300, 8 + 22 * len(lines)), (0, 0, 0), -1)
    for i, text in enumerate(lines):
        cv2.putText(out, text, (8, 20 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    return out
