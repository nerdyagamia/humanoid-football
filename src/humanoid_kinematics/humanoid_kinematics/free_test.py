"""Gazebo balance test with the robot standing free: stand, kick, walk, turn.

ros2 run humanoid_kinematics free_test
ros2 run humanoid_kinematics free_test --only kick walk

Needs  ros2 launch humanoid_gazebo sim.launch.py fixed:=false rviz:=false
and    ros2 launch humanoid_kinematics motion.launch.py imu:=false use_sim_time:=true
After a fall the robot is put back on its feet and the next motion is tried.
Writes free_log.txt and free_history.csv (tilt and joints over time) here.
"""
import argparse
import math
import sys
import time

from .kick_test import RADIUS, from_robot, place_ball, read_poses, set_pose, to_robot
from .motions import JOINTS

START = (-0.30, 0.0, 0.003)
FALL_DEG = 40.0


def roll_pitch(q):
    """Roll and pitch [deg] of a quaternion message."""
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return math.degrees(roll), math.degrees(pitch)


def fall_direction(roll, pitch):
    if abs(roll) > abs(pitch):
        return 'to its left' if roll < 0 else 'to its right'
    return 'forward' if pitch > 0 else 'backward'


def main():
    import rclpy
    from humanoid_interfaces.action import ExecuteMotion
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, JointState

    parser = argparse.ArgumentParser(description=__doc__)
    names = ('stand', 'kick', 'walk', 'turn')
    parser.add_argument('--only', nargs='+', choices=names, default=names)
    args, _ = parser.parse_known_args()

    class Tester(Node):
        def __init__(self):
            super().__init__('free_test')
            self.log = open('free_log.txt', 'w')
            self.csv = open('free_history.csv', 'w')
            self.csv.write('test,t,roll,pitch,' + ','.join(JOINTS) + '\n')
            self.test, self.t = 'setup', 0.0
            self.angle, self.peak, self.fell_at = (0.0, 0.0), 0.0, None
            self.joints, self.imu_seen = {}, False
            self.create_subscription(Imu, 'imu/data', self.on_imu, qos_profile_sensor_data)
            self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
            self.client = ActionClient(self, ExecuteMotion, 'execute_motion')

        def say(self, text):
            print(text, flush=True)
            self.log.write(text + '\n')
            self.log.flush()

        def on_joints(self, msg):
            self.joints.update(zip(msg.name, msg.position))

        def on_imu(self, msg):
            self.imu_seen = True
            self.t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.angle = roll_pitch(msg.orientation)
            tilt = max(map(abs, self.angle))
            self.peak = max(self.peak, tilt)
            if tilt > FALL_DEG and self.fell_at is None:
                self.fell_at = (self.t, self.angle)
            self.csv.write(f'{self.test},{self.t:.3f},{self.angle[0]:.2f},{self.angle[1]:.2f},'
                           + ','.join(f'{math.degrees(self.joints.get(j, 0.0)):.2f}'
                                      for j in JOINTS) + '\n')

        def wait_sim(self, seconds, wall_limit=120.0):
            """Let simulated time pass; False if Gazebo stands still."""
            end, limit = self.t + seconds, time.monotonic() + wall_limit
            while self.t < end:
                rclpy.spin_once(self, timeout_sec=0.2)
                if time.monotonic() > limit:
                    return False
            return True

        def run(self, **goal):
            """Send one motion. Returns (message, fell)."""
            msg = ExecuteMotion.Goal(motion=goal['motion'], distance=goal.get('distance', 0.0),
                                     angle=goal.get('angle', 0.0), foot=goal.get('foot', ''))
            if 'ball' in goal:
                msg.target.point.x, msg.target.point.y = goal['ball']
                msg.target.point.z = RADIUS
            sent = self.client.send_goal_async(msg)
            rclpy.spin_until_future_complete(self, sent)
            handle = sent.result()
            if not handle.accepted:
                return 'refused by the motion server', False
            result = handle.get_result_async()
            stopped = False
            while not result.done():
                rclpy.spin_once(self, timeout_sec=0.2)
                if self.fell_at and not stopped:
                    stopped = True
                    handle.cancel_goal_async()
            return result.result().result.message, self.fell_at is not None

        def reset(self):
            """Joints to standing, robot upright at the start, then let it settle."""
            self.test = 'setup'
            message, _ = self.run(motion='stand')
            ok = set_pose('humanoid', *START)
            self.wait_sim(2.0)
            tilt = math.degrees(read_poses()['humanoid'][4])
            self.fell_at = None
            return ok and message in ('done', 'already there') and tilt < 10.0, message, tilt

    rclpy.init()
    node = Tester()
    if not node.client.wait_for_server(timeout_sec=15.0):
        sys.exit('motion_server is not running (motion.launch.py)')
    limit = time.monotonic() + 30.0
    while not (node.imu_seen and node.joints) and time.monotonic() < limit:
        rclpy.spin_once(node, timeout_sec=0.5)
    if not (node.imu_seen and node.joints):
        sys.exit('no /imu/data or /joint_states: wait for CONTROLLERS READY and try again')

    passed = 0
    for name in [n for n in names if n in args.only]:
        ready, message, tilt = node.reset()
        if not ready:
            node.say(f'{name:6s} SKIPPED  the robot cannot be stood up '
                     f'(stand: {message}, tilt {tilt:.0f} deg)')
            continue
        ball = None
        if name == 'kick':
            place_ball(*from_robot(read_poses()['humanoid'], 0.115, -0.038))
            node.wait_sim(1.0)
        else:
            place_ball(0.8, 0.8)                            # out of the way
        poses = read_poses()
        before = poses['humanoid']
        if name == 'kick':
            ball = to_robot(before, poses['ball'])
        node.test, node.peak, node.fell_at, began = name, 0.0, None, node.t
        if name == 'stand':
            node.wait_sim(5.0)
            message, fell = 'done', node.fell_at is not None
        else:
            goal = {'kick': dict(ball=ball, foot='right'), 'walk': dict(distance=0.10),
                    'turn': dict(angle=math.radians(20))}[name]
            message, fell = node.run(motion=name, **goal)
        if not fell:
            node.wait_sim(1.5)
            fell = node.fell_at is not None
        poses = read_poses()
        after = poses['humanoid']
        dx, dy = to_robot(before, after)
        yaw = math.degrees(math.atan2(math.sin(after[3] - before[3]), math.cos(after[3] - before[3])))
        text = (f'moved {dx * 1000:+.0f} mm forward, {dy * 1000:+.0f} mm left, turned {yaw:+.0f} deg, '
                f'largest tilt {node.peak:.0f} deg')
        if ball:
            text += f", ball moved {math.dist(ball, to_robot(before, poses['ball'])):.2f} m"
        if fell:
            t, angle = node.fell_at
            node.say(f'{name:6s} FELL     {fall_direction(*angle)}, {t - began:.1f} s after the start; {text}')
        elif message != 'done':
            node.say(f'{name:6s} PROBLEM  {message}; {text}')
        else:
            passed += 1
            node.say(f'{name:6s} OK       {text}')
    node.say(f'RESULT: {passed} of {len(args.only)} passed')
    node.log.close()
    node.csv.close()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
