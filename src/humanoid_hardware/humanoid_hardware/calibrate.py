"""Finds each servo's channel, centre and direction, one joint at a time.

ros2 run humanoid_hardware calibrate                      # all joints
ros2 run humanoid_hardware calibrate --joint left_knee    # one joint
ros2 run humanoid_hardware calibrate --directions         # the centres are right already:
                                                          # only ask which way each joint turns
ros2 run humanoid_hardware calibrate --port udp:robotservos.local:4210

Hang the robot up so that its legs move freely. Only the servo being calibrated is
powered. The result is saved after every joint.
"""
import argparse
import os

from . import servo_map
from .link import connect

FORWARD = {
    'hip': 'Did the THIGH swing FORWARD (towards the toes)?',
    'knee': 'Did the SHIN swing FORWARD (towards the toes)?',
    'ankle': 'Seen from behind the robot: did the LEFT edge of the foot go UP?',
    'shoulder': 'Did the hand swing FORWARD?'}
ZERO = {
    'hip': 'the thigh points straight down',
    'knee': 'the shin is in one straight line with the thigh',
    'ankle': 'the sole is level from left to right',
    'shoulder': 'the arm hangs straight down'}


def ask(question, answers, read=input):
    while True:
        reply = read(f'{question} [{"/".join(answers)}] ').strip().lower()
        if reply in answers:
            return reply


def calibrate_joint(joint, servo, link, read=input, say=print):
    """Returns False if the user skipped the joint."""
    kind = joint.split('_')[1]
    say(f'\n=== {joint.replace("_", " ").upper()} (channel {servo.channel}) ===')
    say('Keep your fingers away from the joint.')

    def go(us):
        servo.center_us = max(servo_map.PULSE_MIN, min(servo_map.PULSE_MAX, us))
        link.send(servo_map.frame(f'S,{servo.channel}:{servo.center_us:.0f}'))

    if ask('Power this servo now?', ('y', 'skip'), read) == 'skip':
        return False
    go(servo.center_us)
    while ask(f'Did the {joint.replace("_", " ")} move or go stiff?', ('y', 'n'), read) == 'n':
        link.send(servo_map.frame('O'))
        channel = read('Which channel is it plugged into (0-15)? ').strip()
        if channel.isdigit() and int(channel) <= 15:
            servo.channel = int(channel)
        go(servo.center_us)

    say(f'Move it until {ZERO[kind]}.')
    steps = 'Type  +  or  -  (1 degree),  ++  or  --  (5 degrees),  or  ok  when it is right. Then Enter.'
    say(steps)
    say('Already right? Type  ok  and Enter.')
    while True:
        reply = read(f'  {servo.center_us:.0f} us > ').strip().lower()
        if reply == 'ok':
            break
        step = {'+': 11, '-': -11, '++': 55, '--': -55}.get(reply)
        if step:
            go(servo.center_us + step)
        else:
            say(steps)

    center, step = servo.center_us, 12 * servo.us_per_deg
    read('It will now move about 12 degrees. Watch it and press Enter. ')
    go(center + step)
    forward = ask(FORWARD[kind], ('y', 'n'), read)
    go(center)
    servo.direction = 1 if forward == 'y' else -1
    servo.calibrated = True
    link.send(servo_map.frame('O'))
    say(f'{joint}: channel {servo.channel}, centre {center:.0f} us, direction {servo.direction:+d}')
    return True


def check_direction(joint, servo, link, read=input, say=print):
    """Keeps channel and centre; one yes/no question. Returns False if skipped."""
    name = joint.replace('_', ' ')
    say(f'\n=== {name.upper()} ===')
    if read(f'Watch the {name}. Enter: it goes to neutral (skip: next joint) ').strip().lower() == 'skip':
        return False
    link.send(servo_map.frame(f'S,{servo.channel}:{servo.center_us:.0f}'))
    while True:
        read('Press Enter: it moves about 12 degrees. ')
        link.send(servo_map.frame(f'S,{servo.channel}:{servo.center_us + 12 * servo.us_per_deg:.0f}'))
        reply = ask(FORWARD[joint.split('_')[1]], ('y', 'n', 'again'), read)
        link.send(servo_map.frame(f'S,{servo.channel}:{servo.center_us:.0f}'))
        if reply != 'again':
            break
    servo.direction = 1 if reply == 'y' else -1
    servo.calibrated = True
    link.send(servo_map.frame('O'))
    return True


def main():
    from ament_index_python.packages import get_package_share_directory
    default = os.path.realpath(os.path.join(        # with --symlink-install: the one in src
        get_package_share_directory('humanoid_hardware'), 'config', 'servos.yaml'))
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', default='auto')
    parser.add_argument('--joint', choices=servo_map.JOINTS)
    parser.add_argument('--directions', action='store_true')
    parser.add_argument('--file', default=default)
    args, _ = parser.parse_known_args()
    servos = servo_map.load(args.file)
    if args.joint and args.joint not in servos:
        raise SystemExit(f'{args.joint} is not in {args.file}')
    link = connect(args.port)
    try:
        for joint in (args.joint,) if args.joint else tuple(servos):
            before = servos[joint].channel
            if (check_direction if args.directions else calibrate_joint)(joint, servos[joint], link):
                for other, servo in servos.items():      # keep the channels unique
                    if other != joint and servo.channel == servos[joint].channel:
                        servo.channel = before
                servo_map.save(args.file, servos)
    except (KeyboardInterrupt, EOFError):
        print('\nstopped; finished joints are saved')
    finally:
        link.send(servo_map.frame('O'))
        link.close()
    left = [j for j, s in servos.items() if not s.calibrated]
    print('\nStill to do: ' + ', '.join(left) if left else '\nAll servos are calibrated.')


if __name__ == '__main__':
    main()
