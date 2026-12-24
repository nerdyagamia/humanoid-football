"""Stand-in for the camera: ball and goal positions straight from Gazebo.

Publishes the same topics as the real perception node will (/ball_position and
/goal_position in base_footprint), and only for things inside the camera's view, so
the robot still has to search. Also the referee: /match/goal when the ball goes in.
Parameters ball_x, ball_y: where to put the ball at the start (field coordinates).
With publish_positions false it is the referee only, and it compares the camera's
/ball_position with the truth.
"""
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PointStamped
from humanoid_kinematics.kick_test import RADIUS, place_ball, read_poses, to_robot
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

GOAL_LINE_X, GOAL_HALF_WIDTH = 1.5, 0.30


def visible(x, y, half_view=math.radians(48), near=0.09, far=3.0):
    """Is a point on the floor inside the head camera's picture?"""
    return x > 0 and abs(math.atan2(y, x)) < half_view and near < math.hypot(x, y) < far


class GazeboEyes(Node):
    def __init__(self):
        super().__init__('gazebo_eyes')
        self.start = (float(self.declare_parameter('ball_x', 0.0).value),
                      float(self.declare_parameter('ball_y', 0.035).value))
        self.positions = self.declare_parameter('publish_positions', True).value
        self.truth = None                         # (x, y) of the ball, robot standing
        if not self.positions:
            self.create_subscription(PointStamped, 'ball_position', self.compare, 10)
        self.ball_pub = self.create_publisher(PointStamped, 'ball_position', 10)
        self.goal_pub = self.create_publisher(PointStamped, 'goal_position', 10)
        self.score_pub = self.create_publisher(
            Bool, 'match/goal', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.score_pub.publish(Bool(data=False))
        self.scored = False
        # Asking Gazebo costs a lot of processor time, so ask rarely while the robot moves.
        self.idle = threading.Event()
        self.idle.set()
        self.create_subscription(
            GoalStatusArray, 'execute_motion/_action/status', self.on_status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        threading.Thread(target=self.loop, daemon=True).start()

    def on_status(self, msg):
        if any(s.status in (1, 2, 3) for s in msg.status_list):    # accepted .. canceling
            self.idle.clear()
        else:
            self.idle.set()

    def compare(self, msg):
        if self.truth:
            error = math.dist(self.truth, (msg.point.x, msg.point.y))
            self.get_logger().info(
                f'camera says ball {msg.point.x:.3f} ahead {msg.point.y:+.3f} left, '
                f'{error * 1000:.0f} mm from the truth', throttle_duration_sec=10.0)

    def loop(self):
        placed = False
        while rclpy.ok():
            try:
                poses = read_poses()
                if not placed:
                    placed = place_ball(*self.start)
                    if placed:
                        self.get_logger().info('ball placed at x %.2f, y %.2f' % self.start)
                    continue
                self.publish(poses)
                self.idle.wait(4.0)
            except SystemExit:                    # Gazebo is not up yet
                time.sleep(2.0)
            except Exception as error:            # shutting down
                if rclpy.ok():
                    self.get_logger().warn(str(error), throttle_duration_sec=5.0)

    def publish(self, poses):
        robot, ball = poses['humanoid'], poses['ball']
        still = math.degrees(robot[4]) < 6.0      # the camera is only used standing still
        self.truth = to_robot(robot, ball) if still else None
        if still and self.positions:
            for pub, point in ((self.ball_pub, ball), (self.goal_pub, (GOAL_LINE_X, 0.0))):
                x, y = to_robot(robot, point)
                if visible(x, y):
                    msg = PointStamped()
                    msg.header.frame_id = 'base_footprint'
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.point.x, msg.point.y = x, y
                    msg.point.z = RADIUS if pub is self.ball_pub else 0.0
                    pub.publish(msg)
        if not self.scored and ball[0] > GOAL_LINE_X + RADIUS and abs(ball[1]) < GOAL_HALF_WIDTH:
            self.scored = True
            self.score_pub.publish(Bool(data=True))
            self.get_logger().info('GOAL! GOAL! GOAL!')


def main():
    rclpy.init()
    node = GazeboEyes()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
