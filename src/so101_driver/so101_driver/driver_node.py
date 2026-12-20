"""ROS 2 node: publishes /joint_states and validates joint commands."""
import math
import time

from control_msgs.action import FollowJointTrajectory, GripperCommand
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

from so101_driver.gripper import GRACE_S, is_stalled
from so101_driver.limits import clamp, rad_to_safe_ticks, step_toward, ticks_to_rad
from so101_driver.mock_bus import MockBus
from so101_driver.trajectory import DEFAULT_TOL, DEFAULT_WAIT, INVALID_GOAL, interpolate
from so101_driver.trajectory import drop_start_point, strip_held_joints, tolerances
from so101_driver.trajectory import validate_trajectory

START_SLACK_TICKS = 15
GRIPPER_TIMEOUT_S = 15.0  # shortcut: one limit for a gripper goal, make it a parameter if needed


class DriverNode(Node):
    """Thin node: reads the bus on a timer and publishes joint positions in rad."""

    def __init__(self, **kwargs):
        """Declare parameters, open the bus, create the publisher and the timer."""
        super().__init__('so101_driver', **kwargs)
        self.declare_parameter('use_mock', False)
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 1000000)
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('joint_names', [''])
        self.declare_parameter('joint_ids', [0])
        self.declare_parameter('range_min', [0])
        self.declare_parameter('range_max', [4095])
        self.declare_parameter('margin_ticks', [50])  # one value, or one per joint
        self.declare_parameter('max_step_ticks', 5)
        self.declare_parameter('goal_tolerance_default', [DEFAULT_TOL])
        self.declare_parameter('gripper_squeeze_ticks', 20)
        self.declare_parameter('mock_object_ticks', 0)  # mock only: a block stops the gripper here
        self.names = self.get_parameter('joint_names').value
        self.lo = self.get_parameter('range_min').value
        self.hi = self.get_parameter('range_max').value
        self.max_step = self.get_parameter('max_step_ticks').value
        tol = list(self.get_parameter('goal_tolerance_default').value)
        if len(tol) == 1:  # one value for every joint
            tol *= len(self.names)
        if len(tol) != len(self.names):
            raise ValueError(f'goal_tolerance_default: expected {len(self.names)} values')
        self.tol_default = dict(zip(self.names, tol))
        self.margins = list(self.get_parameter('margin_ticks').value)
        if len(self.margins) == 1:
            self.margins *= len(self.names)
        if len(self.margins) != len(self.names):
            raise ValueError(f'margin_ticks: expected {len(self.names)} values')
        self.torque = False  # torque starts OFF: commands are only checked, never sent
        self.last_ticks = None  # last good position read
        self.read_count = 0  # good reads so far: a changed count means a fresh read
        self.goals = None  # goals sent to the servos (only while torque is on)
        self.targets = None  # where the commands ask to go; goals ramp toward it
        if self.get_parameter('use_mock').value:
            self.bus = MockBus(start=[2048] * len(self.names))
            if self.get_parameter('mock_object_ticks').value and 'gripper' in self.names:
                self.bus.floor[self.names.index('gripper')] = self.get_parameter(
                    'mock_object_ticks').value
        else:
            from so101_driver.feetech_bus import FeetechBus  # needs the SDK: real board only
            self.bus = FeetechBus(self.get_parameter('port').value,
                                  self.get_parameter('baudrate').value,
                                  self.get_parameter('joint_ids').value)
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self.publish_state)
        self.create_subscription(JointState, 'so101/joint_commands', self.on_command, 10)
        self.create_service(SetBool, 'so101/enable_torque', self.on_enable_torque)
        # Safe limits in rad: the same range rad_to_safe_ticks clamps to.
        self.bounds = [(ticks_to_rad(lo + m), ticks_to_rad(hi - m))
                       for lo, hi, m in zip(self.lo, self.hi, self.margins)]
        # An arm may start this far outside: its margin (the calibrated limit) plus a few ticks,
        # because a joint resting on its stop can read a tick or two past the calibrated value.
        self.slack = [(m + START_SLACK_TICKS) * 2 * math.pi / 4096 for m in self.margins]
        self._active = False  # shortcut: one goal at a time, a busy node rejects the next
        self.last_cmd_time = time.monotonic()  # groundwork for the M3 watchdog
        # Reentrant group: execute() runs for seconds and must not block the timer.
        self.action = ActionServer(
            self, FollowJointTrajectory, 'so101/follow_joint_trajectory',
            execute_callback=self.execute, goal_callback=self.on_goal,
            cancel_callback=self.on_cancel, callback_group=ReentrantCallbackGroup())
        if 'gripper' in self.names:  # the same lock (_active): not together with a trajectory
            self.gi = self.names.index('gripper')
            self.squeeze = self.get_parameter('gripper_squeeze_ticks').value
            self.gripper_action = ActionServer(
                self, GripperCommand, 'so101_gripper/gripper_command',
                execute_callback=self.execute_gripper, goal_callback=self.on_goal,
                cancel_callback=self.on_cancel, callback_group=ReentrantCallbackGroup())

    def on_goal(self, goal_request):
        """Accept a goal unless one is running; the content is checked in execute()."""
        if self._active:
            self.get_logger().warn('goal rejected: another trajectory is running')
            return GoalResponse.REJECT
        self._active = True
        return GoalResponse.ACCEPT

    def on_cancel(self, cancel_request):
        """Accept every cancel request (the rclpy default rejects them all)."""
        return CancelResponse.ACCEPT

    def execute(self, goal_handle):
        """Run one accepted goal and always free the node afterwards."""
        try:
            return self._run(goal_handle)
        finally:
            self._active = False

    def execute_gripper(self, goal_handle):
        """Run one accepted gripper goal and always free the node afterwards."""
        try:
            return self._run_gripper(goal_handle)
        finally:
            self._active = False

    def _run_gripper(self, goal_handle):
        """
        Close or open the gripper until it reaches the goal or stalls.

        A goal ends as `reached_goal`, or as `stalled` when the jaws stop outside the tolerance (an
        object): the target then moves to the contact plus a small squeeze, because pushing at full
        strength trips the servo's overload protection after about 2 s. A stalled goal still
        SUCCEEDS: that is what MoveIt's gripper handle takes as success.
        """
        goal, result, i = goal_handle.request.command, GripperCommand.Result(), self.gi
        if not math.isfinite(goal.position) or not self.torque or self.last_ticks is None:
            self.get_logger().warn('gripper goal refused: bad position, torque off or no read yet')
            goal_handle.abort()
            return result
        want, _ = rad_to_safe_ticks(goal.position, self.lo[i], self.hi[i], self.margins[i])
        tol = round(self.tol_default['gripper'] * 4096 / (2 * math.pi))
        self._set_targets({i: want})
        t0 = time.monotonic()
        samples, seen, last_fresh = [], self.read_count, t0
        while True:
            now = time.monotonic()
            ticks = self.last_ticks[i] if self.last_ticks else None
            if self.read_count != seen:  # a fresh read, not the same one again
                seen, last_fresh = self.read_count, now
                samples = [s for s in samples if s[0] > now - 1.0] + [(now, ticks)]
            result.position = ticks_to_rad(ticks) if ticks is not None else 0.0
            if goal_handle.is_cancel_requested:
                goals = self.goals
                if goals is not None:
                    self.targets = list(goals)
                goal_handle.canceled()
                return result
            if not self.torque or now - last_fresh > 1.0 or now - t0 > GRIPPER_TIMEOUT_S:
                self.get_logger().warn('gripper goal aborted: torque off, no fresh read, timeout')
                goal_handle.abort()
                return result
            error = want - ticks
            if abs(error) <= tol:
                result.reached_goal = True
                goal_handle.succeed()
                return result
            if now - t0 >= GRACE_S and is_stalled(samples, error, now, tol):
                hold = clamp(ticks + (self.squeeze if error > 0 else -self.squeeze),
                             self.lo[i] + self.margins[i], self.hi[i] - self.margins[i])
                self._set_targets({i: hold})
                result.stalled = True
                self.get_logger().info(f'gripper stalled at {ticks} ticks, holding at {hold}')
                goal_handle.succeed()
                return result
            fb = GripperCommand.Feedback()
            fb.position = result.position
            goal_handle.publish_feedback(fb)
            time.sleep(0.02)

    def _run(self, goal_handle):
        """Check the goal, then follow it (following comes in the next chunk)."""
        traj = goal_handle.request.trajectory
        points = [(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9, list(p.positions))
                  for p in traj.points]
        if not self.torque or self.last_ticks is None:
            return self._abort(goal_handle, INVALID_GOAL, 'torque is off or no position read yet')
        start = [ticks_to_rad(t) for t in self.last_ticks]
        points, problem = drop_start_point(self.names, traj.joint_names, points, start)
        joints = traj.joint_names
        if not problem:
            joints, points = strip_held_joints(self.names, joints, points, start)
            if traj.joint_names and not joints:  # nothing moves: the targets stay as they are
                goal_handle.succeed()
                return FollowJointTrajectory.Result()
            problem = validate_trajectory(self.names, joints, points, start, self.bounds,
                                          self.slack)
        if problem:
            return self._abort(goal_handle, *problem)
        return self._follow(goal_handle, joints, points, start)

    def _follow(self, goal_handle, joint_names, points, start):
        """Move the targets along the trajectory every 20 ms; never touches the bus."""
        idx = [self.names.index(n) for n in joint_names]
        way = [(0.0, [start[i] for i in idx])] + points  # the arm's own pose is time 0
        t0 = time.monotonic()
        while True:
            t = time.monotonic() - t0
            if goal_handle.is_cancel_requested:
                return self._cancel(goal_handle)
            if not self.torque:  # shortcut: no standard code for this, reuse INVALID_GOAL
                return self._abort(goal_handle, INVALID_GOAL, 'torque turned off mid-trajectory')
            want = interpolate(way, t)
            self._set_targets({i: rad_to_safe_ticks(r, self.lo[i], self.hi[i], self.margins[i])[0]
                               for i, r in zip(idx, want)})
            self.last_cmd_time = time.monotonic()
            self._send_feedback(goal_handle, joint_names, idx, want)
            if t >= way[-1][0]:
                break
            time.sleep(0.02)
        req = goal_handle.request
        tol = tolerances(joint_names, [(g.name, g.position) for g in req.goal_tolerance],
                         self.tol_default)
        self.get_logger().info(f'goal: {len(joint_names)} joints, '
                               f'{len(req.goal_tolerance)} tolerances from the client')
        extra = req.goal_time_tolerance
        wait = extra.sec + extra.nanosec * 1e-9 or DEFAULT_WAIT
        return self._arrive(goal_handle, joint_names, idx, way[-1][1], tol, wait)

    def _arrive(self, goal_handle, joint_names, idx, final, tol, wait):
        """Wait until every joint is inside its tolerance, or abort with -5."""
        deadline = time.monotonic() + wait
        while True:
            err = [abs(f - ticks_to_rad(self.last_ticks[i])) for f, i in zip(final, idx)]
            worst = max(range(len(err)), key=lambda k: err[k] - tol[k])
            if err[worst] <= tol[worst]:  # the worst joint is inside, so all are
                goal_handle.succeed()
                return FollowJointTrajectory.Result()
            if goal_handle.is_cancel_requested:
                return self._cancel(goal_handle)
            if not self.torque:
                return self._abort(goal_handle, INVALID_GOAL, 'torque turned off mid-trajectory')
            if time.monotonic() > deadline:
                return self._abort(
                    goal_handle, FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED,
                    f'{joint_names[worst]}: error {err[worst]:.3f} rad '
                    f'> tolerance {tol[worst]:.3f}')
            time.sleep(0.02)

    def _send_feedback(self, goal_handle, joint_names, idx, want):
        """Publish desired, actual and error positions in the goal's joint order."""
        actual = [ticks_to_rad(self.last_ticks[i]) for i in idx]
        fb = FollowJointTrajectory.Feedback()
        fb.joint_names = list(joint_names)
        fb.desired.positions = list(want)
        fb.actual.positions = actual
        fb.error.positions = [d - a for d, a in zip(want, actual)]
        goal_handle.publish_feedback(fb)

    def _cancel(self, goal_handle):
        """Freeze the arm where its goals are now (not where it was last read)."""
        goals = self.goals  # None once torque is off: read it once
        if goals is not None:
            self.targets = list(goals)
        goal_handle.canceled()
        return FollowJointTrajectory.Result()

    def _abort(self, goal_handle, code, reason):
        """Finish the goal as aborted, with the error code and text in the result."""
        self.get_logger().warn(f'trajectory aborted: {reason}')
        goal_handle.abort()
        result = FollowJointTrajectory.Result()
        result.error_code, result.error_string = code, reason
        return result

    def publish_state(self):
        """Read all positions and publish them; skip the cycle if any read failed."""
        ticks = self.bus.read_positions()
        if None in ticks:  # never publish a fake 0
            self.get_logger().warn('position read failed', throttle_duration_sec=2.0)
            return
        self.last_ticks = ticks
        self.read_count += 1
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
        if self._active:  # shortcut: a running trajectory owns the targets
            self.get_logger().info('trajectory running: command ignored',
                                   throttle_duration_sec=2.0)
            return
        ok = len(msg.name) == len(msg.position) and set(msg.name) <= set(self.names)
        if not ok or not all(math.isfinite(p) for p in msg.position):
            self.get_logger().warn('bad command ignored', throttle_duration_sec=2.0)
            return
        wanted = {}
        for name, rad in zip(msg.name, msg.position):
            i = self.names.index(name)
            ticks, clamped = rad_to_safe_ticks(rad, self.lo[i], self.hi[i], self.margins[i])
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
        if self.targets is None:  # torque was turned off from another thread
            return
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
