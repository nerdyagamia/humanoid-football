"""Fall detection. /imu/filtered (from imu_filter_madgwick) -> /fallen (Bool, latched)."""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64

from .fall_logic import FallLogic, tilt_from_quaternion


class FallDetector(Node):
    def __init__(self):
        super().__init__('fall_detector')
        self.logic = FallLogic(
            float(self.declare_parameter('fall_deg', 40.0).value),
            float(self.declare_parameter('up_deg', 20.0).value),
            float(self.declare_parameter('hold', 0.2).value),
            float(self.declare_parameter('up_hold', 1.5).value))
        self.pub = self.create_publisher(
            Bool, 'fallen', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tilt_pub = self.create_publisher(Float64, 'imu/tilt_deg', 10)
        self.create_subscription(Imu, 'imu/filtered', self.on_imu, qos_profile_sensor_data)
        self.pub.publish(Bool(data=False))
        self.last = False

    def on_imu(self, msg):
        o = msg.orientation
        try:
            tilt = tilt_from_quaternion(o.x, o.y, o.z, o.w)
        except ValueError:
            return
        self.tilt_pub.publish(Float64(data=math.degrees(tilt)))
        fallen = self.logic.update(tilt, Time.from_msg(msg.header.stamp).nanoseconds * 1e-9)
        if fallen != self.last:
            self.last = fallen
            self.pub.publish(Bool(data=fallen))
            self.get_logger().warn('FALLEN' if fallen else 'upright again')


def main():
    rclpy.init()
    node = FallDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
