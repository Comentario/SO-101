"""ROS 2 node: publishes /joint_states and validates joint commands."""
import math

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

from so101_driver.feetech_bus import FeetechBus
from so101_driver.limits import rad_to_safe_ticks, step_toward, ticks_to_rad


class DriverNode(Node):
    """Thin node: reads the bus on a timer and publishes joint positions in rad."""

    def __init__(self):
        """Declare parameters, open the bus, create the publisher and the timer."""
        super().__init__('so101_driver')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 1000000)
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('joint_names', [''])
        self.declare_parameter('joint_ids', [0])
        self.declare_parameter('range_min', [0])
        self.declare_parameter('range_max', [4095])
        self.declare_parameter('margin_ticks', 50)
        self.declare_parameter('max_step_ticks', 5)
        self.names = self.get_parameter('joint_names').value
        self.lo = self.get_parameter('range_min').value
        self.hi = self.get_parameter('range_max').value
        self.margin = self.get_parameter('margin_ticks').value
        self.max_step = self.get_parameter('max_step_ticks').value
        self.torque = False  # torque starts OFF: commands are only checked, never sent
        self.last_ticks = None  # last good position read
        self.goals = None  # goals sent to the servos (only while torque is on)
        self.targets = None  # where the commands ask to go; goals ramp toward it
        self.bus = FeetechBus(self.get_parameter('port').value,
                              self.get_parameter('baudrate').value,
                              self.get_parameter('joint_ids').value)
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self.publish_state)
        self.create_subscription(JointState, 'so101/joint_commands', self.on_command, 10)
        self.create_service(SetBool, 'so101/enable_torque', self.on_enable_torque)

    def publish_state(self):
        """Read all positions and publish them; skip the cycle if any read failed."""
        ticks = self.bus.read_positions()
        if None in ticks:  # never publish a fake 0
            self.get_logger().warn('position read failed', throttle_duration_sec=2.0)
            return
        self.last_ticks = ticks
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        msg.position = [ticks_to_rad(t) for t in ticks]
        self.pub.publish(msg)
        if self.torque:  # ramp the goals toward the targets, at most max_step ticks per cycle
            new = [step_toward(g, t, self.max_step) for g, t in zip(self.goals, self.targets)]
            if new != self.goals:
                self.goals = new
                self.bus.write_goals(self.goals)

    def on_command(self, msg):
        """Validate and clamp a joint command; it becomes a target only while torque is on."""
        ok = len(msg.name) == len(msg.position) and set(msg.name) <= set(self.names)
        if not ok or not all(math.isfinite(p) for p in msg.position):
            self.get_logger().warn('bad command ignored', throttle_duration_sec=2.0)
            return
        wanted = {}
        for name, rad in zip(msg.name, msg.position):
            i = self.names.index(name)
            ticks, clamped = rad_to_safe_ticks(rad, self.lo[i], self.hi[i], self.margin)
            wanted[i] = ticks
            if clamped:
                self.get_logger().warn(f'{name}: {rad:.2f} rad out of range, clamped to {ticks}',
                                       throttle_duration_sec=1.0)
        if not self.torque:
            self.get_logger().info('torque off: command not sent', throttle_duration_sec=2.0)
            return
        self._set_targets(wanted)

    def _set_targets(self, wanted):
        """Set new targets from {joint index: ticks}; the one place targets change."""
        new = list(self.targets)  # replace the whole list: the timer never sees half an update
        for i, ticks in wanted.items():
            new[i] = ticks
        self.targets = new

    def on_enable_torque(self, request, response):
        """Turn torque on (holding the current pose) or off."""
        if request.data and self.last_ticks is None:
            response.success, response.message = False, 'no valid position read yet'
            return response
        try:
            self.bus.set_torque(request.data)
        except RuntimeError as err:
            response.success, response.message = False, str(err)
            return response
        self.torque = request.data
        self.goals = list(self.last_ticks) if request.data else None
        self.targets = list(self.goals) if request.data else None
        response.success = True
        response.message = 'torque on' if request.data else 'torque off: loaded joints may fall'
        return response


def main(args=None):
    """Run the node until Ctrl-C, then release the serial port."""
    rclpy.init(args=args)
    node = DriverNode()
    # Several threads, so a long action goal cannot block the 50 Hz timer.
    # The default callback group is mutually exclusive: timer, topic and service
    # still never run at the same time, so only one thread touches the bus.
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.bus.close()
        node.destroy_node()
        rclpy.try_shutdown()
