"""Gazebo kick test: read where the ball really is, kick it, report what happened.

ros2 run humanoid_kinematics kick_test                 # puts the ball in front of the left foot 
ros2 run humanoid_kinematics kick_test --foot right
ros2 run humanoid_kinematics kick_test --keep-ball     # kick it where it lies

Needs sim.launch.py and motion.launch.py running. Also writes kick_log.txt here.
"""
import argparse
import math
import re
import subprocess
import sys
import time

RADIUS = 0.020                       # of the ball in football_field.sdf
WORLD = 'football_field'


def parse_poses(text):
    """`gz topic -e` text of a Pose_V -> {name: (x, y, z, yaw, tilt)}, first of each name."""
    poses = {}
    for block in re.split(r'(?m)^pose \{', text)[1:]:
        name = re.search(r'name: "([^"]*)"', block)
        if not name or name.group(1) in poses:
            continue

        def numbers(field):
            body = re.search(field + r' \{([^}]*)\}', block)
            return {k: float(v) for k, v in
                    re.findall(r'(\w+): (\S+)', body.group(1))} if body else {}
        p, o = numbers('position'), numbers('orientation')
        x, y, z, w = (o.get(k, 0.0) for k in 'xyzw')
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        poses[name.group(1)] = (p.get('x', 0.0), p.get('y', 0.0), p.get('z', 0.0), yaw,
                                math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))
    return poses


def to_robot(robot, point):
    dx, dy = point[0] - robot[0], point[1] - robot[1]
    c, s = math.cos(robot[3]), math.sin(robot[3])
    return c * dx + s * dy, -s * dx + c * dy


def from_robot(robot, x, y):
    c, s = math.cos(robot[3]), math.sin(robot[3])
    return robot[0] + c * x - s * y, robot[1] + s * x + c * y


def read_poses():
    try:
        out = subprocess.run(
            ['gz', 'topic', '-e', '-n', '1', '-t', f'/world/{WORLD}/pose/info'],
            capture_output=True, text=True, timeout=30).stdout
    except subprocess.TimeoutExpired:
        out = ''
    poses = parse_poses(out)
    if 'ball' not in poses or 'humanoid' not in poses:
        sys.exit(f'Gazebo did not report the ball and the robot (got {sorted(poses)}). '
                 'Is sim.launch.py running?')
    return poses


def set_pose(name, x, y, z):
    """Put a model upright at a place in Gazebo."""
    request = (f'name: "{name}", position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, '
               'orientation: {w: 1}')
    out = subprocess.run(
        ['gz', 'service', '-s', f'/world/{WORLD}/set_pose', '--reqtype', 'gz.msgs.Pose',
         '--reptype', 'gz.msgs.Boolean', '--timeout', '10000', '--req', request],
        capture_output=True, text=True)
    return 'true' in out.stdout


def place_ball(x, y):
    return set_pose('ball', x, y, RADIUS + 0.0005)


def main():
    import rclpy
    from humanoid_interfaces.action import ExecuteMotion
    from rclpy.action import ActionClient
    from sensor_msgs.msg import JointState

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--foot', choices=('left', 'right'), default='left')
    parser.add_argument('--distance', type=float, default=0.115)
    parser.add_argument('--keep-ball', action='store_true')
    args, _ = parser.parse_known_args()

    log = open('kick_log.txt', 'w')

    def say(text):
        print(text, flush=True)
        log.write(text + '\n')
        log.flush()

    poses = read_poses()
    robot = poses['humanoid']
    say('robot in Gazebo: x %.3f  y %.3f  z %.3f  yaw %.1f deg'
        % (*robot[:3], math.degrees(robot[3])))
    say('ball found at  : %.3f m forward, %.3f m left of the robot' % to_robot(robot, poses['ball']))
    if not args.keep_ball:
        y = 0.038 if args.foot == 'left' else -0.038
        say(f'ball placed    : {place_ball(*from_robot(robot, args.distance, y))}')
        time.sleep(2.0)
        poses = read_poses()
    ball = to_robot(robot, poses['ball'])
    say('ball before    : %.3f m forward, %.3f m left' % ball)

    rclpy.init()
    node = rclpy.create_node('kick_test')
    hip, knee = f'{args.foot}_hip_joint', f'{args.foot}_knee_joint'
    seen = {hip: [], knee: []}

    def on_joints(msg):
        for name, value in zip(msg.name, msg.position):
            if name in seen:
                seen[name].append(math.degrees(value))
    node.create_subscription(JointState, 'joint_states', on_joints, 50)
    client = ActionClient(node, ExecuteMotion, 'execute_motion')
    if not client.wait_for_server(timeout_sec=10.0):
        sys.exit('motion_server is not running (motion.launch.py)')
    goal = ExecuteMotion.Goal(motion='kick', foot=args.foot)
    goal.target.point.x, goal.target.point.y, goal.target.point.z = ball[0], ball[1], RADIUS
    sent = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sent)
    if not sent.result().accepted:
        sys.exit('the motion server refused the kick (busy or fallen)')
    result = sent.result().get_result_async()
    rclpy.spin_until_future_complete(node, result)
    say(f'kick           : {result.result().result.message}')
    for name, values in seen.items():
        if values:
            say(f'{name:15s}: moved from {min(values):.0f} to {max(values):.0f} deg')
        else:
            say(f'{name:15s}: no /joint_states received')
    time.sleep(2.0)
    after = to_robot(robot, read_poses()['ball'])
    moved = math.dist(ball, after)
    say('ball after     : %.3f m forward, %.3f m left' % after)
    say(f'RESULT         : {"GOOD KICK" if moved > 0.10 else "BALL NOT KICKED"}, '
        f'the ball moved {moved:.2f} m')
    log.close()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
