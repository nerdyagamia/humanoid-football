"""Sends the joint angles of /joint_states to the real servos, 50 times a second.

Hobby servos report nothing back, so ros2_control runs on its mock hardware and
/joint_states holds the commanded angles; this node passes them on.
Service /servos/enable (std_srvs/SetBool): true powers the servos one after another
in the standing pose, false makes them limp. Nothing moves before it is called.
Service /imu/level (std_srvs/Trigger): call it with the robot standing upright, once.
Sends /servos/on (Bool: powered and the ESP32 answers), /imu/data, /imu/mag.
"""
import math
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, JointState, MagneticField
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

from . import imu_level, servo_map
from .link import connect

RATE = 50.0


class ServoBridge(Node):
    def __init__(self):
        super().__init__('servo_bridge')
        self.servos = servo_map.load(self.declare_parameter('servo_file', '').value)
        self.port = self.declare_parameter('port', 'auto').value
        self.imu_file = self.declare_parameter('imu_file', '').value
        self.set_up(imu_level.load(self.imu_file))
        self.gap = float(self.declare_parameter('start_gap', 0.4).value)
        self.slew = servo_map.Slew(float(self.declare_parameter('max_speed_deg', 300.0).value))
        self.angles, self.enabled, self.since = {}, False, 0.0
        self.last_alive, self.good, self.found = None, 0, None
        self.accelerations = deque(maxlen=50)        # one second, in the sensor's axes
        self.link, self.retry_at, self.hello_at = None, 0.0, 0.0
        self.shown = None
        self.on_pub = self.create_publisher(
            Bool, 'servos/on', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.mag_pub = self.create_publisher(MagneticField, 'imu/mag', 10)
        self.create_service(Trigger, 'imu/level', self.on_level)
        self.open_link()
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.create_service(SetBool, 'servos/enable', self.on_enable)
        self.create_timer(1.0 / RATE, self.tick)
        missing = [j for j, s in self.servos.items() if not s.calibrated]
        if missing:
            self.get_logger().error('not calibrated: ' + ', '.join(missing)
                                    + '. Run: ros2 run humanoid_hardware calibrate')
        else:
            self.get_logger().info('ready. Servos are off until /servos/enable is called')

    def seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def alive(self):
        return (self.link is not None and self.last_alive is not None
                and self.seconds() - self.last_alive < 3.0)

    def set_up(self, up):
        self.rotation = None if up is None else imu_level.rotation(up)

    def on_level(self, _request, response):
        try:
            up = imu_level.measure(self.accelerations)
            imu_level.save(self.imu_file, up)
            self.set_up(up)
            response.success, response.message = True, 'IMU levelled'
        except (ValueError, OSError) as error:
            response.success, response.message = False, f'IMU not levelled: {error}'
        self.get_logger().info(response.message)
        return response

    def open_link(self):
        self.last_alive, self.good, self.found = None, 0, None
        self.retry_at = self.seconds() + 3.0
        try:
            self.link = connect(self.port)
            self.get_logger().info(f'connected to {self.port}')
        except Exception as error:            # not plugged in, no permission, ...
            self.link = None
            self.get_logger().error(f'cannot open {self.port}: {error}',
                                    throttle_duration_sec=5.0)

    def on_joints(self, msg):
        for name, value in zip(msg.name, msg.position):
            joint = name[:-6] if name.endswith('_joint') else name
            if joint in self.servos:
                self.angles[joint] = math.degrees(value)

    def on_enable(self, request, response):
        missing = [j for j, s in self.servos.items() if not s.calibrated]
        problem = ('not calibrated: ' + ', '.join(missing) if missing else
                   'the ESP32 is not connected' if self.link is None else
                   'the ESP32 does not answer' if not self.alive() else
                   'no /joint_states yet' if len(self.angles) < len(self.servos) else
                   'the robot model is not in the standing pose'
                   if max(map(abs, self.angles.values())) > 3.0 else '')
        if request.data and problem:
            response.success, response.message = False, problem
            return response
        self.enabled, self.since = request.data, self.seconds()
        self.slew.now = {}
        if not self.enabled:
            self.send(servo_map.frame('O'))
        response.success, response.message = True, 'servos on' if self.enabled else 'servos off'
        self.get_logger().warn(response.message)
        return response

    def send(self, line):
        if self.link is None:
            return
        try:
            self.link.send(line)
        except Exception as error:
            self.get_logger().error(f'lost the ESP32: {error}')
            self.link, self.enabled = None, False

    def tick(self):
        on = self.enabled and self.alive()
        if on != self.shown:
            self.shown = on
            self.on_pub.publish(Bool(data=on))
        if self.link is None:
            if self.seconds() > self.retry_at:       # plugged in again? Servos stay off.
                self.open_link()
            return
        if not self.enabled and self.seconds() > self.hello_at:
            self.hello_at = self.seconds() + 0.5
            self.send(servo_map.frame('P'))          # over Wi-Fi it answers whoever wrote last
        self.read()
        if self.enabled:
            # One servo after another, so that they do not all draw their start current at once.
            count = 1 + int((self.seconds() - self.since) / self.gap)
            target = {j: self.angles[j] for j in list(self.servos)[:count]}
            self.send(servo_map.servo_line(self.servos, self.slew.step(target, 1.0 / RATE)))

    def read(self):
        try:
            lines = self.link.receive()
        except Exception as error:
            self.get_logger().error(f'lost the ESP32: {error}')
            self.link, self.enabled = None, False
            return
        now = self.seconds()
        for line in lines:
            fields = servo_map.parse(line)
            if not fields:
                continue
            if fields[0] == 'K':
                if self.last_alive is None:
                    self.get_logger().info('the ESP32 answers')
                self.last_alive = now
                good = int(fields[1])
                if good < self.good and self.enabled:
                    self.enabled = False
                    self.get_logger().error('the ESP32 restarted, so the servos are off. Usually its '
                                            'supply sagged: do not feed it from the servo supply')
                self.good = good
            elif fields[0] == 'H' and len(fields) == 4 and fields != self.found:
                self.found = fields
                pca, imu, mag = fields[1:]
                self.get_logger().info(
                    'found: ' + ('PCA9685' if pca == '1' else 'no PCA9685, servos on the ESP32 pins')
                    + (', MPU6050' if imu == '1' else ', NO MPU6050')
                    + {'1': ', HMC5883L', '2': ', QMC5883L'}.get(mag, ', no compass'))
            elif fields[0] == 'M' and len(fields) == 4:
                self.publish_mag([float(v) * 1e-6 for v in fields[1:]])
            elif fields[0] == 'I' and len(fields) == 7:
                self.publish_imu([float(v) for v in fields[1:]])
        if self.last_alive is not None and now - self.last_alive > 3.0:
            self.get_logger().error('the ESP32 stopped answering', throttle_duration_sec=3.0)

    def publish_mag(self, v):
        if self.rotation is None:
            return
        msg = MagneticField()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'
        f = msg.magnetic_field
        f.x, f.y, f.z = map(float, self.rotation @ v)
        self.mag_pub.publish(msg)

    def publish_imu(self, v):
        self.accelerations.append(v[:3])
        if self.rotation is None:
            self.get_logger().warn('IMU not levelled yet: stand the robot upright and press l in the '
                                   'control window (or call /imu/level)', throttle_duration_sec=10.0)
            return
        v = [*map(float, self.rotation @ v[:3]), *map(float, self.rotation @ v[3:])]
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'
        msg.orientation_covariance[0] = -1.0          # no orientation: madgwick computes it
        a, g = msg.linear_acceleration, msg.angular_velocity
        a.x, a.y, a.z, g.x, g.y, g.z = v
        self.imu_pub.publish(msg)


def main():
    rclpy.init()
    node = ServoBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                                  # the servos keep holding their last position
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
