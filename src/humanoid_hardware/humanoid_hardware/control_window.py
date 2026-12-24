"""The window for playing on the real robot: camera picture, state and keys.

    s      start: powers the servos one by one, then finds the ball and kicks it
    SPACE  stop: no more moves, the servos hold the robot
    o      servos off: the robot goes limp, so hold it
    k      one kick on the spot, no camera needed (servos must be on)
    e      servos on, without playing
    1      the walk of the TREKA V5 sketch, until SPACE
    2      one leg at a time: left leg, strong ankle lean, right leg; 6 steps
    3      mirrored: right leg, 8 degree ankle lean, left leg
    4 5    turn 30 degrees left / right, the way s does it
           The floor's pattern tells how far it went; the pictures are kept in walk_tests
    t      the middle of the ball is 20 cm in front of the toes: works out the camera's angle
    l      only with an IMU: level it, robot standing upright and still
    q      stop and close the window
"""
import os
import time

import cv2
import numpy as np
import rclpy
import yaml
from humanoid_behavior.floor_motion import follow_floor
from humanoid_behavior.vision import Camera, focal_from_fov, rotation_from_tilt
from humanoid_interfaces.action import ExecuteMotion
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import SetBool, Trigger

NAME = 'Football robot'
HELP = ('e servos on   o servos off   k one kick   t ball is 20 cm from toes', '1 your V5 walk   2 left leg first   3 right leg first   4 turn left   5 turn right   s play   SPACE stop   q quit')
WALK_TEST = 0.135                                 # asked of the motion server by the w key [m]
BALL_AT = 0.20 + 0.066                           # for the t key: from the toes, from the ankles [m]
POWER_UP = 4.0                                   # the bridge powers 6 servos 0.4 s apart [s]


class ControlWindow(Node):
    def __init__(self):
        super().__init__('control_window')
        self.picture, self.picture_at = None, -99.0
        self.state, self.servos, self.tilt, self.note = '-', False, None, 'press t with the ball 20 cm in front of the toes'
        self.play_at, self.quit, self.later = None, False, None
        self.radius = float(self.declare_parameter('ball_radius', 0.020).value)
        self.foot_y = float(self.declare_parameter('foot_y', 0.038).value)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(CompressedImage, 'camera/annotated/compressed', self.on_picture, 2)
        self.create_subscription(String, 'behavior/state', lambda m: setattr(self, 'state', m.data), latched)
        self.create_subscription(Bool, 'servos/on', lambda m: setattr(self, 'servos', m.data), latched)
        self.create_subscription(Float64, 'imu/tilt_deg', lambda m: setattr(self, 'tilt', m.data), 10)
        self.ball_at_pub = self.create_publisher(Float64, 'perception/ball_at', 10)
        self.create_subscription(String, 'perception/message', lambda m: setattr(self, 'note', m.data), 10)
        self.servo_client = self.create_client(SetBool, 'servos/enable')
        self.play_client = self.create_client(SetBool, 'behavior/enable')
        self.level_client = self.create_client(Trigger, 'imu/level')
        self.motion = ActionClient(self, ExecuteMotion, 'execute_motion')
        cv2.namedWindow(NAME, cv2.WINDOW_AUTOSIZE)
        self.goal_handle = None                      # running motion
        self.raw, self.record = None, None           # (time, picture); pictures of a walk test
        self.robot_file = self.declare_parameter('robot_file', '').value
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_timer(0.03, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def say(self, text):
        self.note = text
        self.get_logger().info(text)

    def on_picture(self, msg):
        image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if image is not None:
            self.picture, self.picture_at = image, self.now()

    # ---- actions
    def call(self, client, request, done=None):
        if not client.service_is_ready():
            self.say('not running: ' + client.srv_name)
            return

        def answer(future):
            self.say(future.result().message)
            if done:
                done(future.result())
        client.call_async(request).add_done_callback(answer)

    def on_image(self, msg):
        """The newest raw picture; during a walk test every picture is kept."""
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        self.raw = (self.now(), image)
        if self.record is not None:
            self.record.append(self.raw)

    def camera(self):
        """The camera as robot.yaml describes it now (the t key changes it)."""
        with open(self.robot_file) as f:
            r = yaml.safe_load(f)
        height, width = self.raw[1].shape[:2]
        f = focal_from_fov(width, float(r['camera_fov_deg']))
        return Camera(f, f, width / 2, height / 2, rotation_from_tilt(np.radians(float(r['camera_tilt_deg']))),
                      (float(r['camera_x']), 0.0, float(r['camera_z'])))

    def walk_test(self, name, foot, motion='walk', degrees=0):
        """Walk a little and measure the real move from the pattern of the floor."""
        if self.raw is None or self.now() - self.raw[0] > 1.0:
            self.say('no camera picture: the walk could not be measured')
            return
        if self.record is not None:
            return
        self.record = [self.raw]

        def measure():
            pictures, self.record = self.record, None
            folder = os.path.join('walk_tests', time.strftime('%H%M%S_') + name.replace(' ', '_'))
            os.makedirs(folder, exist_ok=True)
            for at, image in pictures:
                cv2.imwrite(os.path.join(folder, f'{(at - pictures[0][0]) * 1000:06.0f}.jpg'), image)
            found = follow_floor([p for _, p in pictures], self.camera())
            if found is None:
                self.say(f'test {name}: recorded, but the floor has too little pattern to measure')
            else:
                x, y, turn, _ = found
                self.say(f'test {name}: {x * 100:+.1f} cm forward, {y * 100:+.1f} cm left, '
                         f'turned {abs(np.degrees(turn)):.0f} deg {"left" if turn > 0 else "right"}')
        self.do(motion, lambda: setattr(self, 'later', (self.now() + 2.0, measure)), foot, degrees)

    def servos_on(self, then=None, again=True):
        def done(result):
            if result.success:
                self.say('servos powering up: keep your hands away')
                if then:
                    then()
            elif 'standing pose' in result.message and again:     # put the model back first
                self.do('stand', lambda: self.servos_on(then, False))
        self.call(self.servo_client, SetBool.Request(data=True), done)

    def do(self, motion, then=None, foot='left', degrees=0):
        if not self.motion.server_is_ready():
            self.say('the motion server is not running')
            return
        goal = ExecuteMotion.Goal(motion=motion, foot=foot, distance=WALK_TEST, angle=float(np.radians(degrees)))
        goal.target.point.x, goal.target.point.y, goal.target.point.z = (
            0.085 + self.radius, self.foot_y, self.radius)

        def result(future):
            self.goal_handle = None
            self.say(f'{motion}: {future.result().result.message}')
            if then:
                then()

        def accepted(future):
            if future.result().accepted:
                self.goal_handle = future.result()
                future.result().get_result_async().add_done_callback(result)
            else:
                self.record = None
                self.say(f'{motion} refused: busy or fallen')
        self.motion.send_goal_async(goal).add_done_callback(accepted)

    def start(self):
        if self.servos:
            self.play_at = self.now()
        else:
            self.servos_on(lambda: setattr(self, 'play_at', self.now() + POWER_UP))

    def stop(self):
        self.play_at = None
        if self.goal_handle is not None:             # a motion started from this window
            self.goal_handle.cancel_goal_async()
        self.call(self.play_client, SetBool.Request(data=False))

    def key(self, k):
        if k == ord('s'):
            self.start()
        elif k == ord(' '):
            self.stop()
        elif k == ord('o'):
            self.stop()
            self.call(self.servo_client, SetBool.Request(data=False))
        elif k == ord('e'):
            self.servos_on()
        elif k == ord('k'):
            if self.servos:
                self.do('kick')
            else:
                self.say('servos are off: press e first')
        elif k in map(ord, '12345'):
            if self.servos:
                self.walk_test(*{'1': ('1', 'v5'), '2': ('2', 'left'), '3': ('3', 'mirrored 8'),
                                 '4': ('4', '', 'turn', 30), '5': ('5', '', 'turn', -30)}[chr(k)])
            else:
                self.say('servos are off: press e first')
        elif k == ord('l'):
            self.call(self.level_client, Trigger.Request())
        elif k == ord('t'):
            self.ball_at_pub.publish(Float64(data=BALL_AT))
        elif k == ord('q'):
            self.stop()
            self.quit = True

    def draw(self):
        fresh = self.now() - self.picture_at < 1.5
        if self.picture is None:
            image = np.zeros((480, 640, 3), np.uint8)
        else:
            image = self.picture.copy()
        if not fresh:
            cv2.putText(image, 'NO CAMERA PICTURE', (30, 200), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        width = max(640, image.shape[1])
        out = np.zeros((image.shape[0] + 112, width, 3), np.uint8)
        out[:image.shape[0], :image.shape[1]] = image
        tilt = '' if self.tilt is None else f'    leaning {self.tilt:.0f} deg'
        rows = ((f'{self.state}    servos {"ON" if self.servos else "off"}{tilt}',
                 (0, 255, 0) if self.servos else (0, 200, 255)),
                (self.note[:75], (255, 255, 255)), (HELP[0], (180, 180, 180)), (HELP[1], (180, 180, 180)))
        for i, (text, colour) in enumerate(rows):
            cv2.putText(out, text, (8, image.shape[0] + 24 + 25 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.52, colour, 1)
        return out

    def tick(self):
        if self.play_at is not None and self.now() >= self.play_at:
            self.play_at = None
            self.call(self.play_client, SetBool.Request(data=True))
        if self.later is not None and self.now() >= self.later[0]:
            measure, self.later = self.later[1], None
            measure()
        cv2.imshow(NAME, self.draw())
        k = cv2.waitKey(1) & 0xFF
        if k != 0xFF:
            self.key(k)


def main():
    rclpy.init()
    node = ControlWindow()
    try:
        while rclpy.ok() and not node.quit:
            rclpy.spin_once(node, timeout_sec=0.05)
        for _ in range(10):                          # let the stop go out
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
