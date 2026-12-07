"""Unit tests for MockBus: it must behave like FeetechBus where the node depends on it."""
import pytest

from so101_driver.mock_bus import MockBus


def test_read_returns_the_start_pose():
    assert MockBus([10, 20, 30]).read_positions() == [10, 20, 30]


def test_failed_reads_are_all_none_then_recover():
    bus = MockBus([10, 20, 30])
    bus.fail_reads = 2
    assert bus.read_positions() == [None] * 3
    assert bus.read_positions() == [None] * 3
    assert bus.read_positions() == [10, 20, 30]


def test_goals_are_ignored_without_torque_and_applied_with_it():
    bus = MockBus([10, 20])
    bus.write_goals([50, 60])
    assert bus.read_positions() == [10, 20]
    bus.set_torque(True)
    bus.write_goals([50, 60])
    assert bus.read_positions() == [50, 60]


def test_torque_on_writes_present_position_before_enabling():
    bus = MockBus([10, 20])
    bus.set_torque(True)
    assert bus.calls == [('read',), ('write', [10, 20]), ('torque', True)]


def test_torque_on_fails_if_a_read_fails_and_stays_off():
    bus = MockBus([10, 20])
    bus.fail_reads = 1
    with pytest.raises(RuntimeError):
        bus.set_torque(True)
    assert bus.torque is False
