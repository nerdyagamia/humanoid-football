"""Match state machine. No ROS here: the node feeds it, and the tests run it alone.

SEARCH -> APPROACH -> ALIGN -> KICK -> RECOVER -> SEARCH, and FALLEN from anywhere.
Look, then move: detections count only while the robot stands still, because the
camera leans with the body during a step.
"""
import math
from collections import deque
from dataclasses import dataclass, field
from statistics import median

from .planner import Move, PlannerConfig, can_kick, next_move, wrap

SEARCH, APPROACH, ALIGN, KICK, RECOVER, FALLEN = (
    'SEARCH', 'APPROACH', 'ALIGN', 'KICK', 'RECOVER', 'FALLEN')


@dataclass
class BrainConfig:
    planner: PlannerConfig = field(default_factory=PlannerConfig)
    fixed_base: bool = False         # True: never walk or turn, only kick
    use_goal: bool = False           # False: just walk to the ball and kick it, any direction
    need_goal: bool = True           # with use_goal: no kick before the goal has been seen
    same_colour_goals: bool = True   # with use_goal: tell the goals apart by direction: the robot must
                                     # start the match facing the goal it attacks
    settle: float = 0.5              # wait after a motion before looking [s]
    samples: int = 4                 # detections to take the median of
    look_time: float = 1.5           # longest look before deciding [s]
    ball_moving: float = 0.04        # detections spread wider than this: it still rolls [m]
    roll_wait: float = 10.0          # longest wait for a rolling ball [s]
    ball_memory: int = 3             # motions a remembered ball stays usable
    blind_distance: float = 0.12     # a ball nearer than this is below the picture [m]
    blind_jump: float = 0.07         # a 'ball' this far from it is then something else [m]
    goal_memory: int = 12
    goal_turn_memory: float = 1.2    # forget the goal after turning this much [rad]
    goal_guess: float = 1.5          # then assume it this far ahead of the start direction [m]
    align_distance: float = 0.30     # APPROACH becomes ALIGN [m]
    search_turn: float = 0.80        # [rad]
    step_back: float = 0.18          # ball lost at the feet: walk back this far [m]
    recover_time: float = 1.5


class Track:
    """One object: fresh detections while standing, dead reckoning across motions."""

    def __init__(self, samples):
        self.fresh = deque(maxlen=samples)
        self.position, self.age, self.turned = None, 0, 0.0

    def add(self, x, y):
        self.fresh.append((x, y))

    def spread(self):
        if len(self.fresh) < 2:
            return 0.0
        return max(max(c) - min(c) for c in zip(*self.fresh))

    def update(self):
        if self.fresh:
            self.position = tuple(median(c) for c in zip(*self.fresh))
            self.age, self.turned = 0, 0.0

    def moved(self, dx, dyaw):
        """The robot walked dx forward, or turned by dyaw."""
        self.fresh.clear()
        if self.position:
            x, y = self.position[0] - dx, self.position[1]
            c, s = math.cos(dyaw), math.sin(dyaw)
            self.position = (c * x + s * y, -s * x + c * y)
            self.age += 1
            self.turned += abs(dyaw)

    def forget(self):
        self.fresh.clear()
        self.position = None

    def get(self, memory, turn_memory=math.inf):
        known = self.position and self.age <= memory and self.turned <= turn_memory
        return self.position if known else None


class Brain:
    def __init__(self, cfg=None):
        self.cfg = cfg or BrainConfig()
        self.ball, self.goal = Track(self.cfg.samples), Track(self.cfg.samples)
        self.state = SEARCH
        self.running = None              # the Move being executed
        self.last_move = None
        self.look_from = None            # looking starts at this time
        self.kicks = 0
        self.search_side = 1.0
        self.search_turns = 0
        self.turn_ratio = 1.0            # real turn / asked turn, learned from the IMU
        self.walk_ratio = 1.0            # real walk / asked walk, learned from the ball
        self.back_ratio = 1.0            # the same for walking backward
        self.seen_turn = {1: 1.0, -1: 1.0}   # real / asked turn to the left, right, from the ball
        self.walk_from = None            # (walk [m], ball ahead before it [m]) when it was seen
        self.turn_from = None            # (turn [rad], bearing of the ball before it)
        self.has_gyro = False
        self.last_distance = None        # of the ball when last known [m]
        self.yaw = 0.0                   # turned since the start; 0 faces the goal to attack

    # ---- inputs
    def _looking(self, now):
        return self.running is None and self.look_from is not None and now >= self.look_from

    def see_ball(self, x, y, now):
        if self._looking(now):
            self.ball.add(x, y)

    def see_goal(self, x, y, now):
        if not self.cfg.use_goal or not self._looking(now):
            return
        if self.cfg.same_colour_goals:
            field_bearing = wrap(self.yaw + math.atan2(y, x))
            if abs(field_bearing) > math.pi / 2:
                return                   # our own goal
            # From inside the field the right goal is never far to the side, which
            # keeps the turning errors from adding up.
            self.yaw = wrap(self.yaw + max(-1.2, min(1.2, field_bearing)) - field_bearing)
        self.goal.add(x, y)

    def motion_finished(self, ok, now, turned=None):
        """turned: rotation measured by the IMU during the motion [rad], None without one."""
        move, self.running = self.running, None
        self.last_move = move
        self.look_from = now + self.cfg.settle
        if move is None:
            return
        if turned is not None and ok and move.kind == 'turn' and (
                turned * move.value <= 0 or abs(turned) < 0.2 * abs(move.value)):
            turned = None                # the IMU saw no turn at all: do not believe it
        if turned is not None and ok and move.kind == 'turn' and abs(move.value) > 0.05:
            real = max(0.5, min(2.0, turned / self.turn_command(move)))
            self.turn_ratio += 0.5 * (real - self.turn_ratio)
        self.has_gyro = turned is not None or self.has_gyro
        if turned is None:
            turned = move.value if ok and move.kind == 'turn' else 0.0
        self.yaw = wrap(self.yaw + turned)
        if not ok:                       # nobody knows how far it got
            self.ball.forget()
            self.goal.forget()
            return
        for track in (self.ball, self.goal):
            track.moved(move.value if move.kind == 'walk' else 0.0,
                        turned)
        if move.kind == 'kick':
            self.kicks += 1
            self.ball.forget()
            self.last_distance = None    # it is far away now
            self.state = RECOVER
            self.look_from = now + self.cfg.recover_time

    def turn_command(self, move):
        """Angle to ask the motion server for so that the robot really turns move.value."""
        if self.has_gyro:
            return move.value / self.turn_ratio
        return max(-1.2, min(1.2, move.value / self.seen_turn[1 if move.value > 0 else -1]))

    def walk_command(self, move):
        """Distance to ask the motion server for so that the robot really walks move.value."""
        return move.value / (self.walk_ratio if move.value > 0 else self.back_ratio)

    def _learn_walk(self):
        """The ball lies still, so how much nearer it came is how far the robot walked."""
        (value, before), self.walk_from = self.walk_from, None
        if abs(value) >= 0.04 and self.ball.position and self.ball.age == 0:
            name = 'walk_ratio' if value > 0 else 'back_ratio'
            old = getattr(self, name)
            real = max(0.25, min(1.5, old * (before - self.ball.position[0]) / value))
            setattr(self, name, old + 0.6 * (real - old))

    def _learn_turn(self):
        """Without a gyro: the ball lies still, so its bearing tells how far the robot turned."""
        (value, before), self.turn_from = self.turn_from, None
        if abs(value) >= 0.08 and self.ball.position and self.ball.age == 0 and not self.has_gyro:
            side = 1 if value > 0 else -1
            old = self.seen_turn[side]
            after = math.atan2(self.ball.position[1], self.ball.position[0])
            real = max(0.3, min(2.5, old * wrap(before - after) / value))
            self.seen_turn[side] = old + 0.6 * (real - old)

    def _ignore_false_ball(self):
        """At the feet the ball is out of view; a patterned floor can look like one elsewhere."""
        known, fresh = self.ball.get(self.cfg.ball_memory), self.ball.fresh
        if known and fresh and self.ball.age > 0 and 0 < known[0] < self.cfg.blind_distance:
            seen = tuple(median(c) for c in zip(*fresh))
            if math.dist(seen, known) > self.cfg.blind_jump:
                fresh.clear()

    # ---- decision
    def tick(self, now, fallen=False):
        """Returns a Move to start now, or None."""
        if fallen:
            if self.state != FALLEN:
                self.state, self.running = FALLEN, None
                self.ball.forget()
                self.goal.forget()
            return None
        if self.state == FALLEN:                       # someone put it back on its feet
            self.state, self.running = RECOVER, None
            self.look_from = now + self.cfg.recover_time
        if self.running:
            return None
        if self.look_from is None:
            self.look_from = now
        waited = now - self.look_from
        if waited < 0:
            return None
        full = len(self.ball.fresh) == self.cfg.samples
        if not (full and (self.goal.fresh or not self.cfg.use_goal)) and waited < self.cfg.look_time:
            return None
        if self.ball.spread() > self.cfg.ball_moving and waited < self.cfg.roll_wait:
            return None
        self._ignore_false_ball()
        self.ball.update()
        self.goal.update()
        if self.walk_from:
            self._learn_walk()
        if self.turn_from:
            self._learn_turn()
        move = self._decide(self.ball.get(self.cfg.ball_memory),
                            self.goal.get(self.cfg.goal_memory, self.cfg.goal_turn_memory))
        if move is None:                               # nothing to do yet: look again
            self.look_from = now
            self.ball.fresh.clear()
            self.goal.fresh.clear()
        elif move.kind == 'walk' and self.ball.position and self.ball.age == 0:
            self.walk_from = (move.value, self.ball.position[0])
        elif move.kind == 'turn' and self.ball.position and self.ball.age == 0:
            self.turn_from = (move.value, math.atan2(self.ball.position[1], self.ball.position[0]))
        self.running = move
        return move

    def _decide(self, ball, goal):
        cfg = self.cfg
        if ball is None:
            self.state = SEARCH
            return None if cfg.fixed_base else self._search()
        self.search_turns, self.last_distance = 0, math.hypot(*ball)
        self.search_side = 1.0 if ball[1] >= 0 else -1.0
        if goal is None and cfg.use_goal and cfg.same_colour_goals:     # line up that way; it comes into view
            goal = (cfg.goal_guess * math.cos(self.yaw), -cfg.goal_guess * math.sin(self.yaw))
        aim_known = goal is not None or not cfg.need_goal or not cfg.use_goal
        if cfg.fixed_base:
            foot = can_kick(ball, None, cfg.planner)
            self.state = KICK if foot else ALIGN
            return Move('kick', foot=foot) if foot and aim_known else None
        near = math.hypot(*ball) < cfg.align_distance
        self.state = ALIGN if near else APPROACH
        if near and not aim_known:                     # turn round and look for the goal
            if math.hypot(*ball) < cfg.planner.turn_clearance:
                return Move('walk', -0.06)
            return Move('turn', cfg.search_turn)
        move = next_move(ball, goal, cfg.planner, self.last_move)
        if move.kind == 'kick':
            self.state = KICK
        return move

    def _search(self):
        """The camera may not see a ball at the feet: step back from it, then turn."""
        cfg = self.cfg
        lost_near = self.last_distance is not None and self.last_distance < cfg.align_distance
        whole_turn = self.search_turns * cfg.search_turn > 2 * math.pi
        if lost_near or whole_turn:
            self.last_distance, self.search_turns = None, 0
            return Move('walk', -cfg.step_back)
        self.search_turns += 1
        return Move('turn', self.search_side * cfg.search_turn)
