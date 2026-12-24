"""Motion server: the one place that moves the robot.

Action  /execute_motion   humanoid_interfaces/ExecuteMotion  (stand, walk, turn, kick)
Uses    /joint_trajectory_controller/follow_joint_trajectory (mock, Gazebo and real)
Listens /joint_states, /fallen
Sends   /motion/displacement   geometry_msgs/Pose2D, how far a finished motion should
                               have moved the robot (used by the fake perception)

One motion at a time. A fall or a cancel stops the running trajectory at once.
"""
import math
import time
from dataclasses import fields, replace

import rclpy
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped with tf2)
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose2D
from humanoid_interfaces.action import ExecuteMotion
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from . import motions
from .leg_kinematics import Unreachable

BASE = 'base_footprint'


class MotionServer(Node):
    def __init__(self):
        super().__init__('motion_server')
        self.fixed_base = self.declare_parameter('fixed_base', False).value
        defaults = motions.Config()
        self.config = motions.Config(**{
            f.name: float(self.declare_parameter(f.name, getattr(defaults, f.name)).value)
            for f in fields(motions.Config)})

        group = ReentrantCallbackGroup()
        self.joints = {}
        self.fallen = False
        self.busy = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10,
                                 callback_group=group)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, 'fallen', self.on_fallen, latched, callback_group=group)
        self.moved_pub = self.create_publisher(Pose2D, 'motion/displacement', 10)
        self.controller = ActionClient(
            self, FollowJointTrajectory, 'joint_trajectory_controller/follow_joint_trajectory',
            callback_group=group)
        self.server = ActionServer(
            self, ExecuteMotion, 'execute_motion', self.execute, callback_group=group,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.get_logger().info(f'ready, fixed_base={self.fixed_base}')

    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def on_fallen(self, msg):
        self.fallen = msg.data

    def on_goal(self, goal):
        if self.busy:
            self.get_logger().warn('busy: motion rejected')
            return GoalResponse.REJECT
        if self.fallen and goal.motion != goal.STAND:
            self.get_logger().warn('robot has fallen: motion rejected')
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def plan(self, goal):
        """Goal -> (keyframes, displacement (x [m], yaw [rad]))."""
        if goal.motion == goal.STAND:
            return [], (0.0, 0.0)
        if goal.motion in (goal.WALK, goal.TURN) and self.fixed_base:
            raise Unreachable(f'{goal.motion} is not possible with a fixed base')
        playing = self.config.v5_step > 0 and goal.foot == ''        # from the behavior node
        target = goal.target.point
        ball_x = target.x if target.x > 0 and abs(target.y) < 0.08 else None
        if goal.motion == goal.WALK and playing and goal.distance > 0:
            return motions.play_walk(goal.distance, self.config, ball_x), (goal.distance, 0.0)
        if goal.motion == goal.TURN and playing:
            return motions.play_turn(math.degrees(goal.angle), self.config, ball_x), (0.0, goal.angle)
        if goal.motion == goal.WALK:
            if goal.foot == 'v5':                      # the TREKA V5 sketch, until it is stopped
                return motions.walk_v5(20), (0.0, 0.0)
            if goal.foot.startswith('mirrored '):      # the right leg first, with this lean to the right
                cfg = replace(self.config, one_leg_lean_left=float(goal.foot.split()[1]))
                return motions.mirrored(motions.walk(goal.distance, cfg)), (goal.distance, 0.0)
            return motions.walk(goal.distance, self.config), (goal.distance, 0.0)
        if goal.motion == goal.TURN:
            return motions.turn(math.degrees(goal.angle), self.config), (0.0, goal.angle)
        if goal.motion == goal.KICK:
            ball = goal.target
            if ball.header.frame_id not in ('', BASE):
                ball = self.tf_buffer.transform(ball, BASE)
            foot = goal.foot or ('left' if ball.point.y > 0 else 'right')
            if foot not in ('left', 'right'):
                raise Unreachable(f'unknown foot "{foot}"')
            return (motions.kick(ball.point.x, foot, self.config, self.fixed_base), (0.0, 0.0))
        raise Unreachable(f'unknown motion "{goal.motion}"')

    def execute(self, handle):
        try:
            ok, message, moved = self.run(handle)
        except (Unreachable, TransformException) as error:
            ok, message, moved = False, str(error), None
        finally:
            self.busy = False
        if handle.is_cancel_requested:
            handle.canceled()
        elif ok:
            handle.succeed()
        else:
            handle.abort()
        if ok and moved:
            self.moved_pub.publish(Pose2D(x=float(moved[0]), theta=float(moved[1])))
        self.get_logger().info(f'{handle.request.motion}: {message}')
        return ExecuteMotion.Result(success=ok, message=message)

    def run(self, handle):
        if not all(j in self.joints for j in motions.JOINTS):
            return False, 'no /joint_states yet', None
        frames, moved = self.plan(handle.request)
        times, points = motions.sample(frames, self.joints)
        if not times:
            return True, 'already there', moved
        if not self.controller.wait_for_server(timeout_sec=5.0):
            return False, 'joint_trajectory_controller is not running', None

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(motions.JOINTS)
        for t, q in zip(times, points):
            sec = int(t)
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=q, time_from_start=Duration(sec=sec, nanosec=int((t - sec) * 1e9))))
        sent = self.controller.send_goal_async(goal)
        if not self.wait(sent, 5.0):
            return False, 'the controller did not answer', None
        running = sent.result()
        if not running.accepted:
            return False, 'the controller rejected the trajectory', None

        result = running.get_result_async()
        began = self.get_clock().now()
        while not result.done():
            elapsed = (self.get_clock().now() - began).nanoseconds * 1e-9
            stop = ('cancelled' if handle.is_cancel_requested else
                    'stopped: the robot fell' if self.fallen and handle.request.motion != 'stand' else
                    'the controller took too long' if elapsed > 2 * times[-1] + 5 else
                    'shutting down' if not rclpy.ok() else None)
            if stop:
                running.cancel_goal_async()
                return False, stop, None
            handle.publish_feedback(ExecuteMotion.Feedback(
                progress=float(min(1.0, elapsed / times[-1]))))
            time.sleep(0.05)
        code = result.result().result.error_code
        if code != FollowJointTrajectory.Result.SUCCESSFUL:
            return False, f'controller error {code}: {result.result().result.error_string}', None
        return True, 'done', moved

    @staticmethod
    def wait(future, seconds):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)
        return future.done()


def main():
    rclpy.init()
    node = MotionServer()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor(num_threads=4))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
