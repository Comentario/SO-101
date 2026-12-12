"""DriverNode tests on a MockBus: no board, no serial port, no SDK."""
import threading
import time

import pytest
import rclpy
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration
from rclpy.parameter import Parameter
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectoryPoint

from so101_driver.driver_node import DriverNode
from so101_driver.limits import ticks_to_rad
from so101_driver.mock_bus import MockBus

START = [1000, 2000, 3000]  # all different: a swapped joint order would show up


class Sink:
    """Stands in for the publisher: keeps what the node would have published."""

    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node():
    n = DriverNode(parameter_overrides=[
        Parameter('use_mock', value=True),
        Parameter('joint_names', value=['a', 'b', 'c']),
        Parameter('joint_ids', value=[1, 2, 3]),
        Parameter('range_min', value=[0, 0, 0]),
        Parameter('range_max', value=[4095, 4095, 4095]),
    ])
    n.bus = MockBus(START)
    n.pub = Sink()
    yield n
    n.destroy_node()


def test_publish_state_converts_each_joint_in_order(node):
    node.publish_state()
    msg = node.pub.msgs[0]
    assert list(msg.name) == ['a', 'b', 'c']
    assert list(msg.position) == [ticks_to_rad(t) for t in START]


def test_failed_read_publishes_nothing_and_writes_nothing(node):
    node.bus.fail_reads = 1
    node.publish_state()
    assert node.pub.msgs == []
    assert [c for c in node.bus.calls if c[0] == 'write'] == []
    assert node.last_ticks is None


def test_enable_torque_writes_present_position_first(node):
    node.publish_state()  # the service needs one good read first
    res = node.on_enable_torque(SetBool.Request(data=True), SetBool.Response())
    assert res.success
    assert [c for c in node.bus.calls if c[0] != 'read'] == [
        ('write', START), ('torque', True)]


class FakeGoal:
    """Stands in for the action goal handle: a goal that never cancels and remembers its end."""

    is_cancel_requested = False

    def __init__(self, names, seconds, positions):
        point = JointTrajectoryPoint(positions=positions, time_from_start=Duration(sec=seconds))
        self.request = FollowJointTrajectory.Goal()
        self.request.trajectory.joint_names = names
        self.request.trajectory.points = [point]
        self.end = None

    def publish_feedback(self, feedback):
        pass

    def succeed(self):
        self.end = 'succeeded'

    def abort(self):
        self.end = 'aborted'


def test_goal_with_some_joints_moves_them_and_holds_the_others(node):
    node.publish_state()
    node.on_enable_torque(SetBool.Request(data=True), SetBool.Response())
    stop = threading.Event()

    def tick():  # the 50 Hz timer, which does not run without an executor
        while not stop.is_set():
            node.publish_state()
            time.sleep(0.02)

    ticker = threading.Thread(target=tick)
    ticker.start()
    try:
        want = [ticks_to_rad(START[0]) + 0.1, ticks_to_rad(START[1]) - 0.1]
        goal = FakeGoal(['a', 'b'], 1, want)
        result = node._run(goal)
    finally:
        stop.set()
        ticker.join()
    assert goal.end == 'succeeded' and result.error_code == 0
    assert node.bus.pos[0] > START[0] and node.bus.pos[1] < START[1]
    assert node.bus.pos[2] == START[2]  # the joint that was not in the goal stayed where it was


def test_goal_tolerance_default_has_one_value_per_joint(node):
    assert node.tol_default == {'a': 0.02, 'b': 0.02, 'c': 0.02}  # one value is used for all
    with pytest.raises(ValueError):
        DriverNode(parameter_overrides=[
            Parameter('use_mock', value=True),
            Parameter('joint_names', value=['a', 'b', 'c']),
            Parameter('goal_tolerance_default', value=[0.1, 0.2]),
        ])
