"""IK as ROS topics (project PDF, section 2.2).

Listens /ball_position    geometry_msgs/PointStamped, in base_footprint
Sends   /ik/joint_targets sensor_msgs/JointState, hip and knee at ball contact
        /ik/toe_position  geometry_msgs/PointStamped, the same angles through FK
        /ik/error_mm      std_msgs/Float64, back of the ball against the toe from FK
The motion server solves the same IK when it plans a kick; these topics are for
RViz, the dashboard and the accuracy numbers in chapter 5.
"""
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from . import leg_kinematics as lk
from .motions import Config, contact_angles


class KinematicsNode(Node):
    def __init__(self):
        super().__init__('kinematics_node')
        self.radius = float(self.declare_parameter('ball_radius', Config().ball_radius).value)
        self.joint_pub = self.create_publisher(JointState, 'ik/joint_targets', 10)
        self.toe_pub = self.create_publisher(PointStamped, 'ik/toe_position', 10)
        self.error_pub = self.create_publisher(Float64, 'ik/error_mm', 10)
        self.create_subscription(PointStamped, 'ball_position', self.on_ball, 10)

    def on_ball(self, msg):
        if msg.header.frame_id != 'base_footprint':
            self.get_logger().warn('ball_position must be in base_footprint',
                                   throttle_duration_sec=5.0)
            return
        try:
            hip, knee = contact_angles(msg.point.x, self.radius)
        except lk.Unreachable:
            return                              # ball not within kicking distance yet
        reached = lk.fk_toe(hip, knee)
        foot = 'left' if msg.point.y > 0 else 'right'
        self.joint_pub.publish(JointState(
            header=msg.header, name=[f'{foot}_hip_joint', f'{foot}_knee_joint'],
            position=[hip, knee]))
        toe = PointStamped(header=msg.header)
        toe.point.x, toe.point.z = lk.leg_to_base(*reached)
        toe.point.y = lk.HIP_Y if foot == 'left' else -lk.HIP_Y
        self.toe_pub.publish(toe)
        self.error_pub.publish(Float64(data=1000.0 * abs(msg.point.x - self.radius - toe.point.x)))


def main():
    rclpy.init()
    node = KinematicsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
