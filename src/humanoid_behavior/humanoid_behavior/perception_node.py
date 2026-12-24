"""Camera picture -> ball and goal positions.

Listens /camera/image_raw, /camera/camera_info  (Gazebo's camera or camera_stream)
Sends   /ball_position, /goal_position          geometry_msgs/PointStamped, base_footprint
        /camera/annotated/compressed            what was found, for RViz or Foxglove
        /perception/processing_ms               std_msgs/Float64
Listens /perception/ball_click                  geometry_msgs/PointStamped: a pixel on the ball
        (x < 0: forget the clicks). The colour is taken from there and saved in colour_file.
        Only without a ball model (parameter model: path of the .onnx file).
Listens /perception/ball_at                     std_msgs/Float64: the ball lies this far ahead
        of the robot [m]. The camera's tilt is worked out from it and saved in robot_file.
Sends   /perception/message                     std_msgs/String: the answer to that
Every few seconds the annotated picture is also saved as camera_view.jpg.
"""
import os
import re
import time
from array import array

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Float64, String
from tf2_ros import Buffer, TransformException, TransformListener

from .pick_colours import limits
from .ball_model import BallModel
from .vision import (Camera, VisionConfig, annotate, find_goal, look, pick_ball,
                     rotation_from_quaternion, rotation_from_tilt, tilt_from_ball)

BASE = 'base_footprint'


def to_bgr(msg):
    """sensor_msgs/Image -> BGR array (no cv_bridge needed)."""
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}[msg.encoding]
    data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    image = data[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    code = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR,
            'bgra8': cv2.COLOR_BGRA2BGR, 'mono8': cv2.COLOR_GRAY2BGR}.get(msg.encoding)
    return image if code is None else cv2.cvtColor(image, code)


def save_ball_colour(path, colour):
    """Replaces the ball_hsv line of a vision yaml file and leaves the rest alone."""
    with open(path) as f:
        text = f.read()
    text, n = re.subn(r'(?m)^(\s*ball_hsv:).*$', rf'\1 {list(colour)}', text)
    if n != 1:
        raise ValueError(f'no ball_hsv line in {path}')
    with open(path, 'w') as f:
        f.write(text)


def save_tilt(path, degrees):
    """Replaces the number of the camera_tilt_deg line in robot.yaml."""
    with open(path) as f:
        text = f.read()
    text, n = re.subn(r'(?m)^(camera_tilt_deg:\s*)[-0-9.]+', rf'\g<1>{degrees:.1f}', text)
    if n != 1:
        raise ValueError(f'no camera_tilt_deg line in {path}')
    with open(path, 'w') as f:
        f.write(text)


class Perception(Node):
    def __init__(self):
        super().__init__('perception')
        d = VisionConfig()
        self.config = VisionConfig(
            use_goal=bool(self.declare_parameter('use_goal', d.use_goal).value),
            ball_hsv=tuple(self.declare_parameter('ball_hsv', list(d.ball_hsv)).value),
            goal_hsv=tuple(self.declare_parameter('goal_hsv', list(d.goal_hsv)).value),
            ball_radius=float(self.declare_parameter('ball_radius', d.ball_radius).value),
            goal_width=float(self.declare_parameter('goal_width', d.goal_width).value))
        self.save_every = float(self.declare_parameter('save_every', 3.0).value)
        self.save_as = self.declare_parameter('save_as', 'camera_view.jpg').value
        self.colour_file = self.declare_parameter('colour_file', '').value
        model = self.declare_parameter('model', '').value
        self.model = BallModel(model) if model else None
        self.robot_file = self.declare_parameter('robot_file', '').value
        self.candidates = []
        self.create_subscription(Float64, 'perception/ball_at', self.on_ball_at, 10)
        self.message_pub = self.create_publisher(String, 'perception/message', 10)
        self.image, self.samples = None, []
        self.create_subscription(PointStamped, 'perception/ball_click', self.on_click, 10)
        self.info, self.camera, self.saved = None, None, 0.0
        self.count = [0, 0, 0]                        # pictures, balls, goals
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.ball_pub = self.create_publisher(PointStamped, 'ball_position', 10)
        self.goal_pub = self.create_publisher(PointStamped, 'goal_position', 10)
        self.view_pub = self.create_publisher(CompressedImage, 'camera/annotated/compressed', 2)
        self.time_pub = self.create_publisher(Float64, 'perception/processing_ms', 10)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, 'camera/image_raw', self.on_image,
                                 qos_profile_sensor_data)

    def on_ball_at(self, msg):
        text = 'the camera does not see the ball: put it straight ahead and try again'
        if self.camera is not None and self.candidates and msg.data > self.camera.position[0] + 0.05:
            # the size of the ball at that place is known: take the candidate closest to it
            away = np.hypot(msg.data - self.camera.position[0], self.camera.position[2])
            size = self.camera.fx * self.config.ball_radius / away
            _, _, v, radius = min(self.candidates, key=lambda c: abs(np.log(c[3] / size)))
            tilt = tilt_from_ball(v, msg.data, self.camera, self.config.ball_radius)
            degrees = float(np.degrees(tilt))
            if not 0.6 < radius / size < 1.7:
                seen = self.camera.fx * self.config.ball_radius / radius
                text = (f'NOT saved: ball looks {seen * 100:.0f} cm from the lens, '
                        f'expected {away * 100:.0f} cm')
            elif not 0 < degrees < 85:
                text = f'that would be a camera tilt of {degrees:.0f} deg: check the distance'
            else:
                self.camera.rotation = rotation_from_tilt(tilt)
                text = f'camera tilt is {degrees:.1f} deg'
                try:
                    save_tilt(os.path.realpath(self.robot_file), degrees)
                    text += ', saved'
                except (OSError, ValueError) as error:
                    text += f', NOT saved: {error}'
        self.get_logger().info(text)
        self.message_pub.publish(String(data=text))

    def on_click(self, msg):
        if self.model:
            return
        x, y = int(msg.point.x), int(msg.point.y)
        if x < 0:
            self.samples = []
            self.get_logger().info('ball colour: click on the ball again')
            return
        if self.image is None or not (0 <= y < self.image.shape[0] and x < self.image.shape[1]):
            return
        hsv = cv2.cvtColor(self.image, cv2.COLOR_BGR2HSV)
        self.samples.append(np.median(
            hsv[max(0, y - 2):y + 3, max(0, x - 2):x + 3].reshape(-1, 3), axis=0))
        self.config.ball_hsv = tuple(limits(self.samples))
        self.get_logger().info(f'ball colour from {len(self.samples)} clicks: '
                               f'{list(self.config.ball_hsv)}')
        if self.colour_file:
            try:
                save_ball_colour(os.path.realpath(self.colour_file), self.config.ball_hsv)
            except (OSError, ValueError) as error:
                self.get_logger().error(f'colour not saved: {error}')

    def on_info(self, msg):
        if msg.k[0] > 0:
            self.info = msg

    def find_camera(self, frame):
        """The camera is fixed to the body, so its place is looked up once."""
        try:
            t = self.tf_buffer.lookup_transform(BASE, frame, Time()).transform
        except TransformException as error:
            self.get_logger().warn(f'waiting for the camera position: {error}',
                                   throttle_duration_sec=5.0)
            return
        k, q, p = self.info.k, t.rotation, t.translation
        self.camera = Camera(k[0], k[4], k[2], k[5],
                             rotation_from_quaternion(q.x, q.y, q.z, q.w), (p.x, p.y, p.z))
        self.get_logger().info(f'camera ready: {self.info.width}x{self.info.height}, '
                               f'{p.z * 100:.1f} cm high')

    def on_image(self, msg):
        if self.info is None:
            self.get_logger().warn('no /camera/camera_info yet', throttle_duration_sec=5.0)
            return
        if self.camera is None:
            self.find_camera(msg.header.frame_id or 'camera_optical_frame')
            if self.camera is None:
                return
        began = time.perf_counter()
        image = to_bgr(msg)
        self.image = image
        if self.model:
            self.candidates = self.model.find(image)
            ball = pick_ball(self.candidates, self.camera, self.config)
            goal = find_goal(cv2.cvtColor(image, cv2.COLOR_BGR2HSV), self.camera, self.config) \
                if self.config.use_goal else None
        else:
            ball, goal = look(image, self.camera, self.config)
        self.time_pub.publish(Float64(data=1000.0 * (time.perf_counter() - began)))
        self.count[0] += 1
        for i, (pub, found, z) in enumerate(((self.ball_pub, ball, self.config.ball_radius),
                                             (self.goal_pub, goal, 0.0))):
            if found:
                self.count[i + 1] += 1
                point = PointStamped()
                point.header.stamp, point.header.frame_id = msg.header.stamp, BASE
                point.point.x, point.point.y, point.point.z = found[0], found[1], float(z)
                pub.publish(point)
        self.show(msg, image, ball, goal)

    def show(self, msg, image, ball, goal):
        due = self.save_every > 0 and time.monotonic() - self.saved > self.save_every
        if not due and self.view_pub.get_subscription_count() == 0:
            return
        ok, data = cv2.imencode('.jpg', annotate(image, ball, goal))
        if not ok:
            return
        out = CompressedImage(format='jpeg', data=array('B', data.tobytes()))
        out.header = msg.header
        self.view_pub.publish(out)
        if due:
            self.saved = time.monotonic()
            with open(self.save_as, 'wb') as f:
                f.write(data.tobytes())
            self.get_logger().info(
                '%d pictures, ball seen in %d' % tuple(self.count[:2]),
                throttle_duration_sec=10.0)


def main():
    rclpy.init()
    node = Perception()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
