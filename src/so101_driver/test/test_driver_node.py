"""DriverNode tests on a MockBus: no board, no serial port, no SDK."""
import threading
import time

import pytest
import rclpy
from control_msgs.action import FollowJointTrajectory, GripperCommand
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


class SagBus(MockBus):
    """Like MockBus, but a joint settles `sag` ticks past its goal (the elbow under load)."""

    sag = [0, 0, 0]

    def write_goals(self, ticks):
        self.calls.append(('write', list(ticks)))
        if self.torque:
            self.pos = [t + s for t, s in zip(ticks, self.sag)]


def run_goal(node, goal):
    """Run `goal` with the 50 Hz timer ticking in a thread; return the goals last written."""
    stop = threading.Event()

    def tick():
        while not stop.is_set():
            node.publish_state()
            time.sleep(0.02)

    ticker = threading.Thread(target=tick)
    ticker.start()
    try:
        node._run(goal)
    finally:
        stop.set()
        ticker.join()
    return [c for c in node.bus.calls if c[0] == 'write'][-1][1]


def sagging_node(node):
    """Torque on, then joint c sags 60 ticks past its goal, as the real elbow does."""
    node.bus = SagBus(START)
    node.publish_state()
    node.on_enable_torque(SetBool.Request(data=True), SetBool.Response())
    node.bus.sag = [0, 0, 60]
    node.bus.pos[2] += 60
    node.publish_state()
    return ticks_to_rad(START[2] + 60)  # what a client reads from joint_states


def test_a_joint_the_goal_does_not_move_keeps_its_target_when_it_has_sagged(node):
    measured_c = sagging_node(node)
    goal = FakeGoal(['a', 'c'], 1, [ticks_to_rad(START[0]) + 0.1, measured_c])
    last = run_goal(node, goal)
    assert goal.end == 'succeeded'
    assert last[2] == START[2]  # not START[2] + 60: holding "where it is" would ratchet it


def test_a_goal_that_moves_nothing_succeeds_and_writes_nothing_new(node):
    measured_c = sagging_node(node)
    writes = len([c for c in node.bus.calls if c[0] == 'write'])
    goal = FakeGoal(['c'], 1, [measured_c])
    run_goal(node, goal)
    assert goal.end == 'succeeded'
    assert [c for c in node.bus.calls if c[0] == 'write'][writes:] == []


def test_margin_is_one_value_or_one_per_joint(node):
    assert node.margins == [50, 50, 50]  # the default: one value for all
    n = DriverNode(parameter_overrides=[
        Parameter('use_mock', value=True),
        Parameter('joint_names', value=['a', 'b', 'c']),
        Parameter('range_min', value=[0, 0, 0]),
        Parameter('range_max', value=[4095, 4095, 4095]),
        Parameter('margin_ticks', value=[50, 50, 20]),
    ])
    try:
        assert n.bounds[2][1] == ticks_to_rad(4095 - 20) and n.bounds[0][1] == ticks_to_rad(4045)
        assert 0 < n.slack[2] < n.slack[0]  # (20 + 15) ticks < (50 + 15) ticks
    finally:
        n.destroy_node()
    with pytest.raises(ValueError):
        DriverNode(parameter_overrides=[
            Parameter('use_mock', value=True),
            Parameter('joint_names', value=['a', 'b', 'c']),
            Parameter('margin_ticks', value=[50, 20]),
        ])


class FakeGripperGoal:
    """Stands in for the GripperCommand goal handle."""

    is_cancel_requested = False

    def __init__(self, rad):
        self.request = GripperCommand.Goal()
        self.request.command.position = rad
        self.end = None

    def publish_feedback(self, feedback):
        pass

    def succeed(self):
        self.end = 'succeeded'

    def abort(self):
        self.end = 'aborted'

    def canceled(self):
        self.end = 'canceled'


@pytest.fixture
def gnode():
    n = DriverNode(parameter_overrides=[
        Parameter('use_mock', value=True),
        Parameter('joint_names', value=['a', 'gripper']),
        Parameter('joint_ids', value=[1, 2]),
        Parameter('range_min', value=[0, 0]),
        Parameter('range_max', value=[4095, 4095]),
    ])
    n.bus = MockBus([1000, 3000])
    n.pub = Sink()
    n.publish_state()
    n.on_enable_torque(SetBool.Request(data=True), SetBool.Response())
    yield n
    n.destroy_node()


def run_gripper(node, rad, ticking=True):
    goal = FakeGripperGoal(rad)
    stop = threading.Event()

    def tick():
        while not stop.is_set():
            node.publish_state()
            time.sleep(0.02)

    ticker = threading.Thread(target=tick)
    if ticking:
        ticker.start()
    try:
        result = node._run_gripper(goal)
    finally:
        stop.set()
        if ticking:
            ticker.join()
    return goal, result


def test_gripper_closing_on_nothing_reaches_the_goal(gnode):
    goal, result = run_gripper(gnode, ticks_to_rad(2900))
    assert goal.end == 'succeeded' and result.reached_goal and not result.stalled


def test_gripper_blocked_by_an_object_stalls_and_holds_a_squeeze_past_the_contact(gnode):
    gnode.bus.floor = {1: 2950}  # the object: the jaws cannot go below 2950
    goal, result = run_gripper(gnode, ticks_to_rad(2800))
    assert goal.end == 'succeeded' and result.stalled and not result.reached_goal
    assert gnode.targets[1] == 2950 - gnode.squeeze  # not the goal 2800: no full push


def test_gripper_goal_with_torque_off_is_refused(gnode):
    gnode.on_enable_torque(SetBool.Request(data=False), SetBool.Response())
    goal, result = run_gripper(gnode, ticks_to_rad(2900))
    assert goal.end == 'aborted'


def test_gripper_goal_aborts_when_there_are_no_fresh_reads(gnode):
    gnode.bus.floor = {1: 2950}
    goal, result = run_gripper(gnode, ticks_to_rad(2800), ticking=False)
    assert goal.end == 'aborted' and not result.stalled  # a dead bus is not a stall
