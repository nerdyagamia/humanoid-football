"""Where to go next so that the ball ends up in front of the kicking foot. No ROS here.

Positions are in base_footprint (x forward, y left, metres). The robot can walk
straight, turn on the spot and kick straight ahead, nothing else. The planner tries
many routes to a kicking place:
    back off -> turn -> walk -> turn -> short straight walk
drops those that run into the ball, and returns the first move of the fastest one.
After every move the robot looks and plans again, so errors do not add up.
"""
import math
from dataclasses import dataclass


@dataclass
class PlannerConfig:
    walk_speed: float = 0.0170       # [m/s]
    turn_speed: float = 0.030        # [rad/s]
    motion_overhead: float = 5.0     # closing step and looking again [s]
    max_walk: float = 0.245           # look again after this much: 4 full steps [m]
    max_turn: float = 0.80           # [rad]
    foot: str = 'left'               # 'left', 'right' or 'both'
    foot_y: float = 0.032            # middle of the good kicking zone; the lean moves the
                                     # foot 6 mm inwards from its standing place [m]
    kick_x_min: float = 0.093        # ball distances accepted for a kick [m]
    kick_x_max: float = 0.119
    kick_y_tol: float = 0.022        # ball centre from there; checked with balance_sim [m]
    goal_width: float = 0.60
    goal_margin: float = 0.12        # keep the aim this far inside the posts [m]
    turn_clearance: float = 0.140    # nearer than this, turning would hit the ball [m]
    see_from: float = 0.22           # do the last turn no nearer, with the ball in view [m]
    walk_clearance: float = 0.105    # path centre line to ball centre [m]
    min_turn: float = 0.06           # smaller corrections are not worth a shuffle [rad]
    min_walk: float = 0.006


@dataclass
class Move:
    kind: str                        # 'walk', 'turn' or 'kick'
    value: float = 0.0               # metres or radians
    foot: str = ''
    cost: float = 0.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def feet(cfg):
    """The feet that may kick, with the middle of their kicking zone."""
    both = (('right', -cfg.foot_y), ('left', cfg.foot_y))
    return tuple(f for f in both if cfg.foot in (f[0], 'both'))


def kick_foot(ball, cfg):
    """Foot that can kick the ball from here, or None."""
    x, y = ball
    if cfg.kick_x_min <= x <= cfg.kick_x_max:
        for foot, fy in feet(cfg):
            if abs(y - fy) <= cfg.kick_y_tol:
                return foot
    return None


def aim_window(ball, goal, cfg):
    """Kick headings (low, high) that go between the posts, or None without a goal.

    `goal` is the middle of the goal line; the goal is taken to face the ball.
    """
    if goal is None:
        return None
    dx, dy = goal[0] - ball[0], goal[1] - ball[1]
    dist = math.hypot(dx, dy)
    if dist < 0.05:
        return None
    centre = math.atan2(dy, dx)
    half = math.atan2(max(0.03, cfg.goal_width / 2 - cfg.goal_margin), dist)
    return centre - half, centre + half


def can_kick(ball, goal, cfg):
    """Foot to kick with right now, or None if out of place or not aimed at the goal."""
    foot, window = kick_foot(ball, cfg), aim_window(ball, goal, cfg)
    return foot if foot and (window is None or window[0] <= 0.0 <= window[1]) else None


def next_move(ball, goal=None, cfg=None, last=None):
    """The next Move. Without a goal the ball is kicked in any direction that suits.

    last: the previous Move. Undoing it at once is made expensive, so that two routes
    of nearly the same length cannot make the robot walk to and fro.
    """
    cfg = cfg or PlannerConfig()
    foot = can_kick(ball, goal, cfg)
    if foot:
        return Move('kick', foot=foot)
    window = aim_window(ball, goal, cfg)
    if window is None and ball[0] > cfg.kick_x_max and any(
            abs(ball[1] - fy) <= 0.9 * cfg.kick_y_tol for _, fy in feet(cfg)):
        # straight ahead of the kicking foot already: just walk up to it
        return Move('walk', min(cfg.max_walk, ball[0] - (cfg.kick_x_min + cfg.kick_x_max) / 2))
    if window is None:
        centre = math.atan2(ball[1], ball[0])
        headings = [(centre + 0.1 * k, 0.0) for k in range(-7, 8)] + [(0.0, 0.0)]
    else:
        mid, half = (window[0] + window[1]) / 2, (window[1] - window[0]) / 2
        headings = [(mid + k * half, 8.0 * abs(k)) for k in (0.0, -0.4, 0.4, -0.8, 0.8)]
        if window[0] <= 0.0 <= window[1]:
            headings.append((0.0, 8.0 * abs(mid) / half))    # already a good heading
    best = None
    for heading, penalty in headings:
        for cost, move in _routes(ball, heading, window, cfg):
            if last and move[0] == last.kind and move[1] * last.value < 0:
                cost += 40.0
            if best is None or cost + penalty < best.cost:
                best = Move(move[0], move[1], cost=cost + penalty)
    if best is None:
        best = _go_round(ball, cfg)
    cap = cfg.max_turn if best.kind == 'turn' else cfg.max_walk
    best.value = max(-cap, min(cap, best.value))
    return best


def _clear(p, q, ball, clearance):
    """Does the straight walk p -> q keep `clearance` from the ball?"""
    dx, dy = q[0] - p[0], q[1] - p[1]
    n = dx * dx + dy * dy
    s = 0.0 if n < 1e-12 else max(0.0, min(1.0, ((ball[0] - p[0]) * dx
                                                 + (ball[1] - p[1]) * dy) / n))
    return math.hypot(p[0] + s * dx - ball[0], p[1] + s * dy - ball[1]) >= clearance


def _routes(ball, heading, window, cfg):
    """Yields (seconds, first move) for every route to kick along `heading`."""
    ux, uy = math.cos(heading), math.sin(heading)
    reach = (cfg.kick_x_min + cfg.kick_x_max) / 2
    for _, foot_y in feet(cfg):
        for off in (0.0, -0.6, 0.6):                         # use part of the tolerance
            side = foot_y + off * cfg.kick_y_tol
            # stand here: ball `reach` ahead and `side` to the left along the heading
            px, py = ball[0] - reach * ux + side * uy, ball[1] - reach * uy - side * ux
            for back in (0.0, 0.05, 0.10):
                start = (-back, 0.0)
                for run in (0.0, 0.05, 0.10, 0.18):
                    q = (px - run * ux, py - run * uy)
                    dx, dy = q[0] - start[0], q[1] - start[1]
                    dist, angle = math.hypot(dx, dy), math.atan2(dy, dx)
                    for t1, walk in (((0.0, 0.0),) if dist < cfg.min_walk else
                                     ((angle, dist), (wrap(angle + math.pi), -dist))):
                        # Small turns are skipped if the route still ends in a good kick.
                        small1 = 0.0 if abs(t1) < cfg.min_turn else t1
                        small2 = wrap(heading - small1)
                        small2 = 0.0 if abs(small2) < cfg.min_turn else small2
                        if _ends_well(ball, window, cfg, back, small1, walk, small2, run):
                            t1, t2 = small1, small2
                        else:
                            t2 = wrap(heading - t1)
                        if t1 and math.dist(start, ball) < cfg.turn_clearance:
                            continue
                        if t2 and math.dist(q, ball) < max(cfg.turn_clearance, cfg.see_from):
                            continue
                        if walk and not _clear(start, q, ball, cfg.walk_clearance):
                            continue
                        moves = [m for m in (('walk', -back), ('turn', t1), ('walk', walk),
                                             ('turn', t2), ('walk', run)) if abs(m[1]) > 1e-9]
                        if moves:
                            yield sum(_seconds(kind, v, cfg) for kind, v in moves), moves[0]


def _ends_well(ball, window, cfg, back, t1, walk, t2, run):
    """Would the ball lie right for a kick, aimed at the goal, after this route?"""
    x, y = -back + walk * math.cos(t1), walk * math.sin(t1)
    a = t1 + t2
    x, y = x + run * math.cos(a), y + run * math.sin(a)
    dx, dy = ball[0] - x, ball[1] - y
    seen = (math.cos(a) * dx + math.sin(a) * dy, -math.sin(a) * dx + math.cos(a) * dy)
    return (kick_foot(seen, cfg) is not None
            and (window is None or window[0] <= wrap(a) <= window[1]))


def _seconds(kind, value, cfg):
    if kind == 'turn':
        return abs(value) / cfg.turn_speed + cfg.motion_overhead
    # walking backwards is blind: take it only if it is clearly shorter
    return abs(value) / cfg.walk_speed * (1.0 if value > 0 else 1.5) + cfg.motion_overhead


def _go_round(ball, cfg):
    """The ball is in the way: pass it on the nearer side."""
    if math.hypot(*ball) < cfg.turn_clearance + 0.03:
        return Move('walk', -0.08 if ball[0] > 0 else 0.08)
    bearing = math.atan2(ball[1], ball[0])
    clear_angle = math.asin(min(1.0, (cfg.turn_clearance + 0.06) / math.hypot(*ball)))
    if abs(bearing) >= clear_angle:
        return Move('walk', 0.15)
    return Move('turn', bearing - math.copysign(clear_angle + 0.1, bearing))
