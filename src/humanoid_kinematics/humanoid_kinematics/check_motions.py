"""Physics check of the motions, no Gazebo needed. Run it after changing motion.yaml.

ros2 run humanoid_kinematics check_motions
ros2 run humanoid_kinematics check_motions --config path/to/motion.yaml
"""
import argparse
import os

from . import balance_sim, motions

CASES = (('ideal servos', dict(lag=0.0, mu=0.9)),
         ('servo lag 0.05 s', dict(lag=0.05, mu=0.9)),
         ('servo lag 0.10 s', dict(lag=0.10, mu=0.9)),
         ('slippery floor', dict(lag=0.05, mu=0.5)))


def run(robot, frames, **kw):
    times, points = motions.sample(frames)
    return balance_sim.simulate(robot, [0.0] + times, [[0.0] * len(motions.JOINTS)] + points,
                                motions.JOINTS, **kw)


def default_urdf():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('humanoid_description'),
                        'urdf', 'humanoid_walker_kicker.urdf')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf')
    parser.add_argument('--config')
    args, _ = parser.parse_known_args()
    cfg = motions.Config()
    if args.config:
        import yaml
        with open(args.config) as f:
            values = yaml.safe_load(f)['motion_server']['ros__parameters']
        for key, value in values.items():
            if hasattr(cfg, key):
                setattr(cfg, key, float(value))
    robot = balance_sim.Robot(args.urdf or default_urdf())
    todo = (('walk 0.10 m', motions.walk(0.10, cfg), None),
            ('walk -0.10 m', motions.walk(-0.10, cfg), None),
            ('turn 20 deg', motions.turn(20, cfg), None),
            ('turn -20 deg', motions.turn(-20, cfg), None),
            ('kick right', motions.kick(0.105, 'right', cfg), (0.105, -0.038)),
            ('kick left', motions.kick(0.105, 'left', cfg), (0.105, 0.038)))
    for name, frames, ball in todo:
        for case, kw in CASES:
            r = run(robot, frames, ball=ball, **kw)
            extra = f"  ball {r['ball_speed']:.2f} m/s at {r['ball_direction']:+.0f} deg" if ball else ''
            print(f"{'FALL' if r['fell'] else 'ok  '} {name:13s} {case:17s} "
                  f"moved {r['travel'][0] * 1000:+5.0f} mm  turned {r['yaw']:+4.0f} deg{extra}")


if __name__ == '__main__':
    main()
