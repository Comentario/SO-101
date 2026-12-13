"""Unit tests for the gripper stall check (no ROS, no hardware)."""
from so101_driver.gripper import is_stalled

TOL = 26  # ticks


def still(start, end, ticks=2178, step=0.02):
    """Fresh reads of a jaw that does not move."""
    n = int(round((end - start) / step))
    return [(start + k * step, ticks) for k in range(n + 1)]


def test_blocked_jaw_outside_the_tolerance_is_stalled():
    s = still(0.0, 0.5)
    assert is_stalled(s, -124, 0.5, TOL)


def test_inside_the_tolerance_is_not_stalled():
    assert not is_stalled(still(0.0, 0.5), -10, 0.5, TOL)


def test_moving_jaw_is_not_stalled():
    s = [(k * 0.02, 2700 - 5 * k) for k in range(30)]  # the normal 5 ticks per cycle
    assert not is_stalled(s, -400, s[-1][0], TOL)


def test_less_than_a_window_of_history_is_not_stalled():
    assert not is_stalled(still(0.0, 0.1), -124, 0.1, TOL)


def test_old_reads_are_not_stalled():
    # no fresh read for 0.5 s: a dead bus must not look like "not moving"
    assert not is_stalled(still(0.0, 0.5), -124, 1.0, TOL)


def test_no_samples_is_not_stalled():
    assert not is_stalled([], -124, 1.0, TOL)


def test_a_creep_of_a_few_ticks_over_the_window_is_not_stalled():
    s = [(k * 0.02, 2178 + (k // 2)) for k in range(30)]  # 1 tick per 2 cycles = 5 ticks per 0.2 s
    assert not is_stalled(s, -124, s[-1][0], TOL)
