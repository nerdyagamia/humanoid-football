"""The player: decides what to do next and asks the motion server to do it.

Listens /ball_position, /goal_position  geometry_msgs/PointStamped in base_footprint
        /fallen, /match/goal            std_msgs/Bool
        /imu/data                       sensor_msgs/Imu, to measure how far it really turned
Sends   /behavior/state                 std_msgs/String
        /behavior/markers               ball, goal and state text for RViz
Uses    /execute_motion                 humanoid_interfaces/ExecuteMotion
Service /behavior/enable                std_srvs/SetBool: false stops the robot
On the real robot (need_camera, need_imu, need_servos) no motion starts while the pictures,
the IMU or the servos are missing: without them "no ball" would mean turning blindly.
"""
from dataclasses import fields

import time

import rclpy
from geometry_msgs.msg import PointStamped
from humanoid_interfaces.action import ExecuteMotion
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Imu
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker, MarkerArray

from .brain import Brain, BrainConfig
from .planner import Move, PlannerConfig

BASE = 'base_footprint'


class BehaviorNode(Node):
    def __init__(self):
        super().__init__('behavior')
        plan = PlannerConfig(**self.read_params(PlannerConfig))
        self.brain = Brain(BrainConfig(planner=plan, **self.read_params(BrainConfig)))
        self.enabled = self.declare_parameter('autostart', True).value
        self.needs = {name: bool(self.declare_parameter('need_' + name, False).value)
                      for name in ('camera', 'imu', 'servos')}
        self.seen, self.servos_on = {'camera': None, 'imu': None}, False
        self.fallen = False
        self.standing = False                # the first motion is always "stand"
        self.busy = False
        self.retry_at = 0.0
        self.goal_handle = None
        self.shown = None
        self.gyro_yaw, self.gyro_time, self.yaw_before = 0.0, None, None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, 'behavior/state', latched)
        self.marker_pub = self.create_publisher(MarkerArray, 'behavior/markers', 5)
        self.create_subscription(PointStamped, 'ball_position', self.on_ball, 10)
        self.create_subscription(PointStamped, 'goal_position', self.on_goal, 10)
        self.create_subscription(Bool, 'fallen', self.on_fallen, latched)
        self.create_subscription(Bool, 'match/goal', self.on_scored, latched)
        self.create_subscription(Imu, 'imu/data', self.on_imu, qos_profile_sensor_data)
        if self.needs['camera']:
            self.create_subscription(CameraInfo, 'camera/camera_info', self.on_picture,
                                     qos_profile_sensor_data)
        self.create_subscription(Bool, 'servos/on', self.on_servos, latched)
        self.create_service(SetBool, 'behavior/enable', self.on_enable)
        self.client = ActionClient(self, ExecuteMotion, 'execute_motion')
        self.create_timer(0.1, self.tick)

    def read_params(self, cls):
        """Declare every plain field of a config dataclass as a parameter."""
        default, values = cls(), {}
        for f in fields(cls):
            value = getattr(default, f.name)
            if isinstance(value, (bool, int, float, str)):
                values[f.name] = type(value)(self.declare_parameter(f.name, value).value)
        return values

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- inputs
    def on_ball(self, msg):
        if self.in_base(msg):
            self.brain.see_ball(msg.point.x, msg.point.y, self.now())

    def on_goal(self, msg):
        if self.in_base(msg):
            self.brain.see_goal(msg.point.x, msg.point.y, self.now())

    def in_base(self, msg):
        if msg.header.frame_id == BASE:
            return True
        self.get_logger().warn(f'position in "{msg.header.frame_id}" ignored, need {BASE}',
                               throttle_duration_sec=5.0)
        return False

    def on_imu(self, msg):
        """Add up the turning rate about the vertical."""
        self.seen['imu'] = time.monotonic()
        now = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.gyro_time is not None and 0.0 < now - self.gyro_time < 0.5:
            self.gyro_yaw += msg.angular_velocity.z * (now - self.gyro_time)
        self.gyro_time = now

    def on_picture(self, _msg):
        self.seen['camera'] = time.monotonic()

    def on_servos(self, msg):
        self.servos_on = msg.data

    def missing(self):
        """What the real robot has to wait for, or ''."""
        if self.needs['servos'] and not self.servos_on:
            return 'servos are off'
        for name, text in (('camera', 'no camera picture'), ('imu', 'no IMU data')):
            seen = self.seen[name]
            if self.needs[name] and (seen is None or time.monotonic() - seen > 1.5):
                return text
        return ''

    def on_fallen(self, msg):
        self.fallen = msg.data

    def on_scored(self, msg):
        if msg.data and self.enabled and self.brain.cfg.use_goal:
            self.get_logger().info('goal scored: stopping')
            self.enabled = False

    def on_enable(self, request, response):
        if request.data and not self.enabled:
            self.standing = False            # begin from the standing pose
        self.enabled = request.data
        if not self.enabled and self.goal_handle:
            self.goal_handle.cancel_goal_async()
        response.success, response.message = True, 'enabled' if self.enabled else 'stopped'
        return response

    # ---- decisions
    def tick(self):
        now = self.now()
        missing = self.missing()
        if self.enabled and not self.busy and missing:
            self.get_logger().warn(f'waiting: {missing}', throttle_duration_sec=5.0)
            self.brain.look_from = now + self.brain.cfg.settle      # then look afresh
        elif self.enabled and not self.busy and now >= self.retry_at:
            if not self.client.server_is_ready():
                self.get_logger().info('waiting for the motion server', throttle_duration_sec=10.0)
            elif not self.standing:
                self.start(Move('stand'))
            else:
                move = self.brain.tick(now, self.fallen)
                if move:
                    self.start(move)
        elif self.fallen:
            self.brain.tick(now, True)
        self.show()

    def start(self, move):
        goal = ExecuteMotion.Goal(motion=move.kind, foot=move.foot)
        if move.kind == 'walk':
            goal.distance = float(self.brain.walk_command(move))
        elif move.kind == 'turn':
            goal.angle = float(self.brain.turn_command(move))
        if move.kind in ('walk', 'turn') and self.brain.ball.position:       # the feet must not touch it
            goal.target.point.x, goal.target.point.y = map(float, self.brain.ball.position)
        if move.kind == 'kick':
            goal.target.header.frame_id = BASE
            goal.target.point.x, goal.target.point.y = map(float, self.brain.ball.position)
        self.busy = True
        self.yaw_before = self.gyro_yaw if self.gyro_time is not None else None
        detail = {'walk': f'{move.value * 100:+.0f} cm', 'turn': f'{move.value * 57.3:+.0f} deg',
                  'kick': move.foot}.get(move.kind, '')
        where = self.brain.ball.position
        ball = f'   (ball {where[0]:.2f} m ahead, {where[1]:+.2f} m left)' if where else ''
        if move.kind != 'stand':
            ratio = f'   (steps reach {self.brain.walk_ratio:.0%})' if move.kind == 'walk' else ''
            if move.kind == 'turn' and not self.brain.has_gyro:
                ratio = f'   (turns reach {self.brain.seen_turn[1 if move.value > 0 else -1]:.0%})'
            self.get_logger().info(f'{self.brain.state}: {move.kind} {detail}{ball}{ratio}')
        self.client.send_goal_async(goal).add_done_callback(lambda f: self.on_accepted(f, move))

    def on_accepted(self, future, move):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.finished(move, False, 'refused')
            return
        self.goal_handle.get_result_async().add_done_callback(
            lambda f: self.finished(move, f.result().result.success, f.result().result.message))

    def finished(self, move, ok, message):
        self.busy, self.goal_handle = False, None
        if not ok:
            self.get_logger().warn(f'{move.kind} failed: {message}')
            self.retry_at = self.now() + 2.0
        if move.kind == 'stand':
            self.standing = ok
            if ok:
                self.get_logger().info('standing: the match starts')
        else:
            turned = None if self.yaw_before is None else self.gyro_yaw - self.yaw_before
            if turned is not None and move.kind == 'turn':
                self.get_logger().info(f'really turned {turned * 57.3:+.0f} deg')
            self.brain.motion_finished(ok, self.now(), turned)
            if ok and move.kind == 'kick':
                self.get_logger().info(f'KICK number {self.brain.kicks} done')

    # ---- display
    def show(self):
        missing = self.missing()
        state = ('STOPPED' if not self.enabled else f'WAITING: {missing}' if missing
                 else self.brain.state)
        if state != self.shown:
            self.shown = state
            self.state_pub.publish(String(data=state))
        stamp, markers = self.get_clock().now().to_msg(), []
        for i, (track, size, colour) in enumerate((
                (self.brain.ball, (0.04, 0.04, 0.04), (1.0, 0.4, 0.0)),
                (self.brain.goal, (0.03, 0.60, 0.30), (1.0, 0.85, 0.0)))):
            m = self.marker(stamp, i, Marker.SPHERE if i == 0 else Marker.CUBE, size, colour)
            if track.position:
                m.pose.position.x, m.pose.position.y = map(float, track.position)
                m.pose.position.z = size[2] / 2
            else:
                m.action = Marker.DELETE
            markers.append(m)
        text = self.marker(stamp, 2, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.05), (1.0, 1.0, 1.0))
        text.pose.position.z, text.text = 0.45, state
        self.marker_pub.publish(MarkerArray(markers=markers + [text]))

    @staticmethod
    def marker(stamp, number, kind, size, colour):
        m = Marker(ns='behavior', id=number, type=kind)
        m.header.frame_id, m.header.stamp = BASE, stamp
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = size
        m.color.r, m.color.g, m.color.b = colour
        m.color.a = 0.8
        return m


def main():
    rclpy.init()
    node = BehaviorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
