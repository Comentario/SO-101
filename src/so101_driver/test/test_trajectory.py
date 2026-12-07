"""Unit tests for validate_trajectory (no ROS, no hardware)."""
import math

import pytest

from so101_driver.trajectory import INVALID_GOAL, INVALID_JOINTS, MAX_SPEED
from so101_driver.trajectory import DEFAULT_TOL, interpolate, tolerances, validate_trajectory

NAMES = ['a', 'b']
START = [0.0, 0.0]
BOUNDS = [(-1.0, 1.0), (-1.0, 1.0)]


def check(joint_names=NAMES, points=((1.0, [0.2, 0.1]),), start=START):
    """Call the validator with the default robot; each test changes one thing."""
    return validate_trajectory(NAMES, joint_names, list(points), start, BOUNDS)


def test_valid_goal_returns_none():
    assert check() is None


def test_joint_order_may_differ():
    assert check(joint_names=['b', 'a'], points=[(1.0, [0.1, 0.2])]) is None


def test_wrong_joints():
    assert check(joint_names=['a', 'x'])[0] == INVALID_JOINTS


def test_no_points():
    assert check(points=[])[0] == INVALID_GOAL


def test_non_increasing_time():
    assert check(points=[(2.0, [0.2, 0.0]), (2.0, [0.3, 0.0])])[0] == INVALID_GOAL


def test_nan_position():
    assert check(points=[(1.0, [math.nan, 0.0])])[0] == INVALID_GOAL


def test_too_fast_from_start():
    # 0.5 rad in 1 s is 0.5 rad/s > MAX_SPEED: measured from START, not from the point
    assert 0.5 > MAX_SPEED
    assert check(points=[(1.0, [0.5, 0.0])])[0] == INVALID_GOAL


def test_outside_bounds_is_rejected_not_clamped():
    code, reason = check(points=[(20.0, [1.5, 0.0])])
    assert code == INVALID_GOAL and 'outside' in reason


WAY = [(0.0, [0.0, 1.0]), (4.0, [0.2, 1.0]), (8.0, [0.2, 0.0])]


def test_interpolate_quarter_of_first_segment():
    assert interpolate(WAY, 1.0) == pytest.approx([0.05, 1.0])


def test_interpolate_second_segment():
    assert interpolate(WAY, 6.0) == pytest.approx([0.2, 0.5])


def test_interpolate_ends():
    assert interpolate(WAY, 0.0) == [0.0, 1.0]
    assert interpolate(WAY, 99.0) == [0.2, 0.0]
    assert interpolate(WAY, -1.0) == [0.0, 1.0]


def test_tolerances_use_default_when_missing_or_zero():
    got = tolerances(['a', 'b', 'c'], [('a', 0.05), ('b', 0.0)])
    assert got == [0.05, DEFAULT_TOL, DEFAULT_TOL]


def test_tolerances_follow_the_joint_order_of_the_goal():
    assert tolerances(['b', 'a'], [('a', 0.05), ('b', 0.1)]) == [0.1, 0.05]
