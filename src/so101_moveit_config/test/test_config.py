"""The MoveIt limits stay inside the driver's safe range; named poses inside the limits."""
import pathlib
import xml.etree.ElementTree as ET

import yaml

from so101_driver.limits import ticks_to_rad

HERE = pathlib.Path(__file__).resolve().parents[1]
DRIVER = yaml.safe_load((HERE.parent / 'so101_driver/config/so101.yaml').read_text())
DRIVER = DRIVER['so101_driver']['ros__parameters']
LIMITS = yaml.safe_load((HERE / 'config/joint_limits.yaml').read_text())['joint_limits']


def safe_range(name):
    i = DRIVER['joint_names'].index(name)
    margin = DRIVER['margin_ticks'][i]
    return (ticks_to_rad(DRIVER['range_min'][i] + margin),
            ticks_to_rad(DRIVER['range_max'][i] - margin))


def test_every_joint_has_limits_inside_the_safe_range_of_the_driver():
    assert set(LIMITS) == set(DRIVER['joint_names'])
    for name, lim in LIMITS.items():
        low, high = safe_range(name)
        assert low - 1e-3 <= lim['min_position'] < lim['max_position'] <= high + 1e-3, name


def test_speed_limit_is_under_the_cap_of_the_driver():
    for lim in LIMITS.values():
        assert 0 < lim['max_velocity'] <= 0.38  # the action refuses more than 0.38 rad/s


def test_named_poses_are_inside_the_limits():
    srdf = ET.parse(HERE / 'config/so101.srdf').getroot()
    states = srdf.findall('group_state')
    assert {s.get('name') for s in states} >= {'ready', 'open', 'closed'}
    for state in states:
        for joint in state.findall('joint'):
            lim = LIMITS[joint.get('name')]
            assert lim['min_position'] <= float(joint.get('value')) <= lim['max_position'], \
                (state.get('name'), joint.get('name'))
