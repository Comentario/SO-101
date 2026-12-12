"""Unit tests for validate_trajectory (no ROS, no hardware)."""
import math

import pytest

from so101_driver.trajectory import INVALID_GOAL, INVALID_JOINTS, MAX_SPEED
from so101_driver.trajectory import DEFAULT_TOL, drop_start_point, interpolate, tolerances
from so101_driver.trajectory import strip_held_joints
from so101_driver.trajectory import validate_trajectory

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


def test_unknown_joint_is_refused():
    assert check(joint_names=['a', 'x'])[0] == INVALID_JOINTS


def test_some_of_the_joints_are_enough():
    assert check(joint_names=['b'], points=[(1.0, [0.1])]) is None


def test_repeated_joint_is_refused():
    assert check(joint_names=['a', 'a'], points=[(1.0, [0.1, 0.1])])[0] == INVALID_JOINTS


def test_empty_joint_list_is_refused():
    assert check(joint_names=[], points=[(1.0, [])])[0] == INVALID_JOINTS


def test_no_points_is_a_goal_already_reached():
    assert check(points=[]) is None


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


def drop(points, start=START, joint_names=NAMES):
    """Call drop_start_point with the default robot."""
    return drop_start_point(NAMES, joint_names, list(points), start)


def test_start_point_at_the_arm_pose_is_dropped():
    points, problem = drop([(0.0, [0.01, 0.0]), (1.0, [0.2, 0.1])])
    assert problem is None and points == [(1.0, [0.2, 0.1])]
    assert check(points=points) is None


def test_start_point_in_another_joint_order_is_dropped():
    points, problem = drop([(0.0, [0.0, 0.0]), (1.0, [0.1, 0.2])], joint_names=['b', 'a'])
    assert problem is None and points == [(1.0, [0.1, 0.2])]


def test_start_point_away_from_the_arm_is_refused():
    points, problem = drop([(0.0, [0.5, 0.0]), (1.0, [0.2, 0.1])])
    assert problem[0] == INVALID_GOAL and 'first point at t=0' in problem[1]
    assert len(points) == 2


def test_nan_start_point_is_refused():
    _, problem = drop([(0.0, [math.nan, 0.0]), (1.0, [0.2, 0.1])])
    assert problem[0] == INVALID_GOAL


def test_no_start_point_changes_nothing():
    goal = [(1.0, [0.2, 0.1])]
    assert drop(goal) == (goal, None)


def test_goal_with_only_a_start_point_is_already_reached():
    points, problem = drop([(0.0, [0.0, 0.0])])
    assert problem is None and check(points=points) is None


def test_start_point_of_some_joints_is_compared_with_those_joints_only():
    start = [0.0, 0.9]  # b is far from 0, but the goal does not name it
    points, problem = drop_start_point(NAMES, ['a'], [(0.0, [0.01]), (1.0, [0.2])], start)
    assert problem is None and points == [(1.0, [0.2])]


def test_tolerance_default_per_joint_from_the_server():
    assert tolerances(['a', 'b'], [], {'a': 0.1, 'b': 0.2}) == [0.1, 0.2]


def test_client_tolerance_beats_the_server_default():
    assert tolerances(['a', 'b'], [('a', 0.5)], {'a': 0.1, 'b': 0.2}) == [0.5, 0.2]


def test_joint_without_a_server_default_uses_the_global_default():
    assert tolerances(['a', 'b'], [], {'a': 0.1}) == [0.1, DEFAULT_TOL]


def strip(joint_names, points, start=START):
    return strip_held_joints(NAMES, joint_names, points, start)


def test_joint_that_does_not_move_is_dropped_from_the_goal():
    names, points = strip(NAMES, [(1.0, [0.2, 0.005]), (2.0, [0.4, -0.004])])
    assert names == ['a'] and points == [(1.0, [0.2]), (2.0, [0.4])]


def test_joint_that_moves_midway_and_comes_back_is_kept():
    names, _ = strip(NAMES, [(1.0, [0.2, 0.3]), (2.0, [0.4, 0.0])])
    assert names == NAMES


def test_goal_that_moves_nothing_strips_to_nothing():
    assert strip(NAMES, [(1.0, [0.0, 0.0])]) == ([], [(1.0, [])])
    assert strip(NAMES, []) == ([], [])


def test_malformed_goals_are_left_for_the_validator():
    assert strip([], [(1.0, [])]) == ([], [(1.0, [])])
    assert strip(['a', 'a'], [(1.0, [0.0, 0.0])])[0] == ['a', 'a']
    assert strip(['x'], [(1.0, [0.0])])[0] == ['x']
    assert strip(NAMES, [(1.0, [0.0])])[0] == NAMES  # wrong number of positions


def test_nan_is_not_a_held_joint():
    assert strip(['a'], [(1.0, [math.nan])])[0] == ['a']


def test_arm_slightly_outside_a_bound_may_come_back_in():
    start = [0.0, 1.03]  # b is 0.03 over its high bound of 1.0
    points = [(1.0, [0.0, 1.02]), (4.0, [0.0, 0.5])]
    assert validate_trajectory(NAMES, NAMES, points, start, BOUNDS, slack=0.05) is None
    assert validate_trajectory(NAMES, NAMES, points, start, BOUNDS)[0] == INVALID_GOAL


def test_arm_outside_a_bound_may_not_go_farther_out_or_start_too_far_out():
    start = [0.0, 1.03]
    assert validate_trajectory(NAMES, NAMES, [(1.0, [0.0, 1.04])], start, BOUNDS, slack=0.05)
    far = [0.0, 1.2]
    assert validate_trajectory(NAMES, NAMES, [(2.0, [0.0, 1.15])], far, BOUNDS, slack=0.05)
