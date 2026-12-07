"""DriverNode tests on a MockBus: no board, no serial port, no SDK."""
import pytest
import rclpy
from rclpy.parameter import Parameter
from std_srvs.srv import SetBool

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
