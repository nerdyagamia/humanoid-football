"""The robot must not fall, with slow servos and on a slippery floor."""
import pathlib

import pytest
from humanoid_kinematics import balance_sim, motions
from humanoid_kinematics.check_motions import CASES, run

URDF = (pathlib.Path(__file__).resolve().parents[2]
        / 'humanoid_description' / 'urdf' / 'humanoid_walker_kicker.urdf')


@pytest.fixture(scope='module')
def robot():
    return balance_sim.Robot(str(URDF))


def test_model_matches_cad(robot):
    import numpy as np
    com = robot.com({j: np.zeros(1) for j in motions.JOINTS})[0]
    assert robot.mass == pytest.approx(1.3526, abs=1e-3)
    assert com[2] == pytest.approx(0.1518, abs=1e-3)


@pytest.mark.parametrize('case', [c[1] for c in CASES], ids=[c[0] for c in CASES])
def test_walk_turn_kick(robot, case):
    r = run(robot, motions.walk(0.1), **case)
    assert not r['fell'] and r['travel'][0] == pytest.approx(0.1, abs=0.02)
    r = run(robot, motions.turn(20), **case)
    assert not r['fell'] and 12 < r['yaw'] < 28
    r = run(robot, motions.kick(0.105), ball=(0.105, -0.038), **case)
    assert not r['fell'] and r['ball_speed'] > 0.12 and abs(r['ball_direction']) < 8
