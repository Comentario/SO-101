import os

import numpy as np
import pytest

from so101_pick_place.kinematics import Arm, joint_limits

SRC = os.path.join(os.path.dirname(__file__), '..', '..')
ARM = Arm(os.path.join(SRC, 'so101_description', 'urdf', 'so101.urdf'))
LO, HI = joint_limits(os.path.join(SRC, 'so101_driver', 'config', 'so101.yaml'))


def test_fk_matches_tf_measured_on_the_real_arm():
    q = [-0.23776702, -1.75180606, -0.01227185, 1.34683513, 0.0076699]
    assert np.allclose(ARM.fk(q)[:3, 3], [0.0653, 0.0144, 0.3199], atol=2e-4)


@pytest.mark.parametrize('xy', [(0.21, -0.02), (0.27, 0.07), (0.25, -0.1)])
def test_ik_puts_the_tip_down_on_the_target(xy):
    target = [*xy, 0.0]
    q, err = ARM.ik_vertical(target, LO[:4], HI[:4])
    T = ARM.fk([*q, 0.0])
    assert err < 1e-4 and np.allclose(T[:3, 3], target, atol=1e-4)
    assert T[2, 2] < -0.99


def test_target_out_of_reach_gives_none():
    assert ARM.ik_vertical([0.40, 0.0, 0.0], LO[:4], HI[:4]) is None


def test_roll_turns_the_jaws_to_the_cube_yaw():
    q, _ = ARM.ik_vertical([0.22, 0.0, 0.0], LO[:4], HI[:4])
    for yaw in (0.0, 0.3, -0.5, 1.2):
        x = ARM.fk([*q, ARM.roll_for_yaw(q, yaw)])[:3, 0]
        d = (np.arctan2(x[1], x[0]) - yaw) % (np.pi / 2)
        assert min(d, np.pi / 2 - d) < 1e-3
