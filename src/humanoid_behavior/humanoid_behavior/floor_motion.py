"""How far the robot moved and turned, from two pictures of a patterned floor. No ROS here."""
import math

import cv2
import numpy as np


def _floor_points(points, camera):
    out = np.full((len(points), 2), np.nan)
    for i, (u, v) in enumerate(points):
        p = camera.to_plane(u, v, 0.0)
        if p is not None and math.hypot(p[0], p[1]) < 1.0:
            out[i] = p[:2]
    return out


def floor_motion(before, after, camera, least=12):
    """(forward [m], left [m], turned left [rad], matches) between two standing pictures, or None."""
    sift = cv2.SIFT_create(1500, contrastThreshold=0.02)
    pictures = [cv2.cvtColor(p, cv2.COLOR_BGR2GRAY) for p in (before, after)]
    (k0, d0), (k1, d1) = (sift.detectAndCompute(p, None) for p in pictures)
    if d0 is None or d1 is None or len(k0) < least or len(k1) < least:
        return None
    pairs = [m for m, *n in cv2.BFMatcher().knnMatch(d1, d0, k=2) if n and m.distance < 0.75 * n[0].distance]
    if len(pairs) < least:
        return None
    new = _floor_points([k1[m.queryIdx].pt for m in pairs], camera)
    old = _floor_points([k0[m.trainIdx].pt for m in pairs], camera)
    ok = np.isfinite(new).all(1) & np.isfinite(old).all(1)
    if ok.sum() < least:
        return None
    # A floor point seen at `new` now was at `old` before: old = R(turn) new + move
    fit, inside = cv2.estimateAffinePartial2D(new[ok], old[ok], ransacReprojThreshold=0.012)
    if fit is None or inside.sum() < least or not 0.85 < math.hypot(fit[0, 0], fit[1, 0]) < 1.15:
        return None
    return float(fit[0, 2]), float(fit[1, 2]), math.atan2(fit[1, 0], fit[0, 0]), int(inside.sum())


def follow_floor(pictures, camera):
    """The move from the first to the last picture; through the ones between if they differ too much."""
    found = floor_motion(pictures[0], pictures[-1], camera)
    if found:
        return found
    x = y = turn = 0.0
    last, fewest = 0, 10 ** 6
    while last < len(pictures) - 1:
        for i in range(min(last + 8, len(pictures) - 1), last, -1):     # as far as still matches
            step = floor_motion(pictures[last], pictures[i], camera)
            if step:
                break
        else:
            return None
        c, s = math.cos(turn), math.sin(turn)
        x, y, turn = x + c * step[0] - s * step[1], y + s * step[0] + c * step[1], turn + step[2]
        last, fewest = i, min(fewest, step[3])
    return x, y, turn, fewest
