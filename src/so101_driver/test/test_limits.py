import math

import pytest

from so101_driver.limits import (
    CENTER_TICKS, clamp, rad_to_safe_ticks, rad_to_ticks, step_toward, ticks_to_rad)


def test_center_is_zero_rad():
    assert ticks_to_rad(CENTER_TICKS) == 0.0


def test_quarter_turn():
    assert ticks_to_rad(CENTER_TICKS + 1024) == pytest.approx(math.pi / 2)


@pytest.mark.parametrize('ticks', [0, 693, 2047, 3360, 4095])
def test_roundtrip(ticks):
    assert rad_to_ticks(ticks_to_rad(ticks)) == ticks


@pytest.mark.parametrize('value, expected', [(5, 5), (-1, 0), (99, 10), (0, 0), (10, 10)])
def test_clamp(value, expected):
    assert clamp(value, 0, 10) == expected


@pytest.mark.parametrize('rad, expected', [
    (0.0, (2047, False)),       # inside the range
    (2.0, (3310, True)),        # above: limited to high - margin
    (-3.0, (743, True)),        # below: limited to low + margin
])
def test_rad_to_safe_ticks_shoulder_pan(rad, expected):
    assert rad_to_safe_ticks(rad, 693, 3360, margin=50) == expected


@pytest.mark.parametrize('current, target, expected', [
    (2000, 1990, 1995),   # far: limited to max_step
    (1995, 1990, 1990),   # exactly max_step away
    (2000, 2003, 2003),   # closer than max_step: no overshoot
    (2000, 2000, 2000),   # already there
    (2000, 2500, 2005),   # upward
])
def test_step_toward(current, target, expected):
    assert step_toward(current, target, 5) == expected
