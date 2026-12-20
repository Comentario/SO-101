"""pick_place: pick one block seen by /blocks and put it down at a fixed point.

MoveIt plans the free moves (joint goals from our IK, so the gripper stays vertical and the
table is a collision object). The short vertical moves go straight to the driver as a joint
trajectory through IK waypoints. Run it with the arm parked and torque on.
"""
import os

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory, GripperCommand
from control_msgs.msg import JointTolerance
from geometry_msgs.msg import Pose, PoseArray
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint, MotionPlanRequest,
                             PlanningScene)
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

from so101_pick_place.kinematics import ARM, Arm, joint_limits

PARK = [0.0, -1.6, 1.35, 1.0, 0.0]  # the pose the arm rests in, out of the cameras' way
TILTS = np.radians([0, 10, 20, 30])  # the steepest approach that reaches wins
# Wrist camera, measured on the real arm with the lamp on (P_STAR 2026-12-14, JAC 2026-12-13):
# P_STAR is where the block sits in the image (u, v) with it between the open jaws, taught by
# hand, and the tip z in mm at that moment; JAC is the pixel change per mm of tip (rows dx, dy,
# dz; columns u, v). Keys are the height above the grasp in mm.
# shortcut: JAC was measured on the lit face in dim light; J at 0 reuses the 30 mm one.
P_STAR = {60: (723.6, 348.5, 51.0), 30: (744.6, 426.0, 23.9), 0: (776.2, 514.1, 6.2)}
JAC = {60: np.array([[-0.5, 4.87], [4.11, 1.2], [-0.7, -1.69]]),
       30: np.array([[-1.1, 3.81], [5.01, 0.83], [-0.24, -1.95]])}
LOOK_MAX = 0.02  # m: from 3 cm above the grasp down, the wrist may not move the aim more than this
HOVER_LOOK_MAX = 0.05  # m: at 6 cm the overhead camera was seen 20-35 mm off; the wrist was right
JOINT_SPEED = 0.25  # rad/s for the direct vertical moves (the driver caps at 0.38)


class PickPlace(Node):
    def __init__(self):
        super().__init__('pick_place')
        for name, default in (('block', 1), ('place_xy', [0.222, -0.051]), ('open_rad', 0.6),
                              ('approach_m', 0.06), ('table_top_z', -0.03),
                              ('place_z', -0.0048), ('gripper_close_rad', 0.0),
                              ('velocity_scaling', 0.3), ('block_size', 0.0255),
                              ('xy_gate_m', 0.008),
                              ('stage', 'full'),  # park, hover, settle, descend or full
                              ('hold_s', 2.0), ('teach_xy', [0.22, 0.067])):
            self.declare_parameter(name, default)
        share = get_package_share_directory
        self.arm = Arm(os.path.join(share('so101_description'), 'urdf', 'so101.urdf'))
        self.lo, self.hi = joint_limits(
            os.path.join(share('so101_driver'), 'config', 'so101.yaml'))
        self.q = {}
        self.blocks = []
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.create_subscription(PoseArray, 'blocks', lambda m: self.blocks.append(m), 10)
        self.wrist = []
        self.create_subscription(CompressedImage, '/wrist/image_raw/compressed',
                                 lambda m: self.wrist.append(m), 1)
        self.move_group = ActionClient(self, MoveGroup, 'move_action')
        self.fjt = ActionClient(self, FollowJointTrajectory, 'so101/follow_joint_trajectory')
        self.gripper = ActionClient(self, GripperCommand, 'so101_gripper/gripper_command')
        self.scene = self.create_client(ApplyPlanningScene, 'apply_planning_scene')

    # --- plumbing -------------------------------------------------------------------------
    def on_joints(self, msg):
        self.q = dict(zip(msg.name, msg.position))

    def wait(self, future, timeout=60.0):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError('timed out')
        return future.result()

    def send(self, client, goal):
        for _ in range(3):  # a goal is sometimes lost on the way (rclpy/DDS): ask again
            future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            if future.done():
                break
        handle = self.wait(future)
        if not handle.accepted:
            raise RuntimeError('goal rejected')
        return self.wait(handle.get_result_async()).result

    def spin_for(self, seconds):
        end = self.get_clock().now().nanoseconds + seconds * 1e9
        while self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wrist_px(self):
        """Pixel of the blue block in the wrist image (median of 5 frames).

        shortcut: the lamp must be on as when P_STAR was taught: in dim light only a lit face
        passes the colour test and the centroid moves by tens of px.
        """
        self.wrist.clear()
        found = []
        end = self.get_clock().now().nanoseconds + 5e9
        while len(found) < 5 and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            while self.wrist:
                img = cv2.imdecode(np.frombuffer(self.wrist.pop().data, np.uint8), 1)
                mask = cv2.morphologyEx(
                    cv2.inRange(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), (105, 80, 60),
                                (130, 255, 255)), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
                n, _, stats, cen = cv2.connectedComponentsWithStats(mask)
                big = [i for i in range(1, n) if 1500 <= stats[i, 4] <= 80000]
                if big:
                    found.append(cen[max(big, key=lambda i: stats[i, 4])])
        if len(found) < 5:
            raise RuntimeError('block not seen by the wrist camera')
        return np.median(found, axis=0)

    def wrist_offset(self, height):
        """mm in x, y the tip must move so the block sits in the wrist image as it did taught."""
        mm = round(height * 1000)
        u, v, z_taught = P_STAR[mm]
        jac = JAC.get(mm, JAC[30])
        want = np.array([u, v]) + (self.tip()[2] * 1000 - z_taught) * jac[2]
        return np.linalg.solve(jac[:2].T, want - self.wrist_px())

    def look(self, x, y, z, yaw, q, shift, height, limit=LOOK_MAX):
        """Move the aim (x, y) by what the wrist camera sees: (x, y, q, shift, residual in m).

        Offsets above `limit` are not followed (the caller decides): residual is the offset.
        """
        d = self.wrist_offset(height) / 1000
        self.get_logger().info(f'wrist camera: block {np.round(d * 1000, 1)} mm off at '
                               f'{height * 1000:.0f} mm above the grasp')
        if np.linalg.norm(d) > limit or np.linalg.norm(d) < 0.002:
            return x, y, q, shift, np.linalg.norm(d)
        x, y = x + d[0], y + d[1]
        q, _, shift = self.refine([x, y, z + height], yaw, q, shift)
        d = self.wrist_offset(height) / 1000
        self.get_logger().info(f'wrist camera after the correction: {np.round(d * 1000, 1)} mm')
        return x, y, q, shift, np.linalg.norm(d)

    def arm_q(self):
        return np.array([self.q[n] for n in ARM])

    def tip(self):
        return self.arm.fk(self.arm_q())[:3, 3]

    # --- the pieces of the motion --------------------------------------------------------
    def add_table(self):
        box = CollisionObject()
        box.header.frame_id, box.id = 'base_link', 'table'
        top = self.get_parameter('table_top_z').value
        box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[1.2, 1.2, 0.1])]
        pose = Pose()
        pose.position.x, pose.position.z, pose.orientation.w = 0.3, top - 0.05, 1.0
        box.primitive_poses = [pose]
        box.operation = CollisionObject.ADD
        request = ApplyPlanningScene.Request()
        request.scene = PlanningScene(is_diff=True)
        request.scene.world.collision_objects = [box]
        self.scene.wait_for_service(timeout_sec=10.0)
        if not self.wait(self.scene.call_async(request)).success:
            raise RuntimeError('planning scene refused the table')

    def move_to(self, q5):
        """MoveIt plans a collision-free path to these 5 joint angles."""
        c = Constraints()
        for name, value in zip(ARM, q5):
            c.joint_constraints.append(JointConstraint(
                joint_name=name, position=float(value), tolerance_above=0.01,
                tolerance_below=0.01, weight=1.0))
        goal = MoveGroup.Goal()
        r = goal.request = MotionPlanRequest()
        r.group_name, r.pipeline_id = 'arm', 'ompl'
        r.num_planning_attempts, r.allowed_planning_time = 5, 5.0
        r.max_velocity_scaling_factor = self.get_parameter('velocity_scaling').value
        r.max_acceleration_scaling_factor = self.get_parameter('velocity_scaling').value
        r.goal_constraints = [c]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        code = self.send(self.move_group, goal).error_code.val
        if code != 1:
            raise RuntimeError(f'MoveIt failed with code {code}')

    def straight(self, qs):
        """Send the joint waypoints qs (list of 5 angles) straight to the driver."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(ARM)
        # the arm settles off its goal by gravity and load; the tip is measured and re-aimed anyway
        goal.goal_tolerance = [JointTolerance(name=n, position=0.15) for n in ARM]
        goal.goal_time_tolerance.sec = 2
        t, prev = 0.0, self.arm_q()
        for q in qs:
            t += max(0.5, float(np.max(np.abs(np.asarray(q) - prev))) / JOINT_SPEED)
            point = JointTrajectoryPoint(positions=[float(v) for v in q])
            point.time_from_start.sec, point.time_from_start.nanosec = int(t), int(t % 1 * 1e9)
            goal.trajectory.points.append(point)
            prev = q
        result = self.send(self.fjt, goal)
        if result.error_code != 0:
            raise RuntimeError(f'driver refused the trajectory: {result.error_string}')

    def grip(self, rad):
        goal = GripperCommand.Goal()
        goal.command.position = float(rad)
        return self.send(self.gripper, goal)

    def solve(self, target, yaw, seed=None):
        """5 joint angles with the tool down on target (leaning only if it must), or raise."""
        for tilt in TILTS:
            found = self.arm.ik_vertical(target, self.lo[:4], self.hi[:4], tilt=tilt, seed=seed)
            if found:
                q4 = found[0]
                roll = self.arm.roll_for_yaw(q4, yaw)
                if self.lo[4] <= roll <= self.hi[4]:
                    return np.array([*q4, roll])
        raise RuntimeError(f'no vertical grasp reaches {np.round(target, 3)}')

    def settled_error(self, target):
        """Target minus the tip, read once the arm has stopped moving."""
        last = None
        for _ in range(12):
            self.spin_for(0.25)
            tip = self.tip()
            if last is not None and np.linalg.norm(tip - last) < 0.0007:
                break
            last = tip
        return np.asarray(target) - tip

    def refine(self, target, yaw, q, shift, tol=0.003, tries=3):
        """Re-aim until the measured tip is within tol of target: (q, final error, shift).

        The arm stops short of its goal by an offset that depends on the pose and on the
        direction of the last move (measured up to 31 mm), so the aim is shifted by the error.
        `shift` is the offset learned so far (aim - target); the rest of the move keeps it.
        """
        target, shift = np.asarray(target, float), np.asarray(shift, float)
        aim = target + shift
        for _ in range(tries):
            error = self.settled_error(target)
            self.get_logger().info(f'tip error {np.round(error * 1000, 1)} mm')
            if np.linalg.norm(error) < tol:
                return q, error, aim - target
            aim = aim + error
            q = self.solve(aim, yaw, seed=q[:4])
            self.straight([q])
        error = self.settled_error(target)
        self.get_logger().info(f'tip error {np.round(error * 1000, 1)} mm')
        return q, error, aim - target

    def descend(self, x, y, z, yaw, q, up, shift, gate=None, look=False):
        """Down to z in two stages (3 cm above, then z), correcting at each one: (q, shift, x, y).

        The offset learned at each stage is kept for the next waypoints and for the way up.
        With a gate, give up above the block when the tip is more than `gate` off in x, y.
        """
        z_now = z + up
        for height in (0.03, 0.0):
            qs = self.vertical(x, y, z_now, z + height, yaw, q, shift)
            self.straight(qs)
            q, error, shift = self.refine([x, y, z + height], yaw, qs[-1], shift)
            off = float(np.linalg.norm(error[:2]))
            if look:  # the camera says how far off the block is; at the grasp it only looks
                x, y, q, shift, off = self.look(x, y, z, yaw, q, shift, height,
                                                0.0 if height == 0 else LOOK_MAX)
            z_now = z + height
            if gate is not None and off > gate:
                self.straight(self.vertical(x, y, z_now, z + up, yaw, q, shift))
                raise RuntimeError(f'tip {off * 1000:.0f} mm off the block in x, y at '
                                   f'{height * 1000:.0f} mm above the grasp height: not closing')
        return q, shift, x, y

    def vertical(self, x, y, z0, z1, yaw, q, shift=(0, 0, 0)):
        """IK waypoints from z0 to z1 along the vertical through (x, y); the last is the goal."""
        qs = []
        for z in np.linspace(z0, z1, 5)[1:]:
            nxt = self.solve(np.array([x, y, z]) + shift, yaw, seed=q[:4])
            if np.max(np.abs(nxt - q)) > 0.4:
                raise RuntimeError('IK jumped to another solution on a vertical move')
            qs.append(q := nxt)
        return qs

    def detect(self):
        """Pose of the chosen block from /blocks: median of 10 readings that must agree.

        Waits up to 15 s. In dim light the overhead detector loses the block or sees a bright
        side face (the centroid then moves 10-25 mm), so a reading that is not stable is refused.
        """
        i = self.get_parameter('block').value - 1
        self.blocks.clear()
        end = self.get_clock().now().nanoseconds + 15e9
        while self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            seen = [m for m in self.blocks if len(m.poses) > i]
            if len(seen) >= 10:
                break
        if len(seen) < 10:
            raise RuntimeError(f'block {i + 1} seen in only {len(seen)} of {len(self.blocks)} '
                               'readings: not enough light for the overhead camera?')
        data = np.array([[q.position.x, q.position.y, q.position.z,
                          2 * np.arctan2(q.orientation.z, q.orientation.w)]
                         for q in (m.poses[i] for m in seen)])
        med = np.median(data, axis=0)
        close = data[np.linalg.norm(data[:, :2] - med[:2], axis=1) < 0.005]
        if len(close) < 0.8 * len(data):
            raise RuntimeError(f'block {i + 1} jumps between readings: only {len(close)} of '
                               f'{len(data)} agree within 5 mm')
        return np.median(close, axis=0)

    # --- the sequence ---------------------------------------------------------------------
    def run(self):
        p = self.get_parameter
        self.spin_for(1.0)
        for client in (self.move_group, self.fjt, self.gripper):  # an early goal is lost
            if not client.wait_for_server(timeout_sec=10.0):
                raise RuntimeError('an action server is not up')
        if p('stage').value == 'park':
            self.move_to(PARK)
            return
        up = p('approach_m').value
        if p('stage').value == 'teach':  # no block: it is put between the open jaws by hand
            (x, y), z, yaw = p('teach_xy').value, -0.001, 0.0
        else:
            x, y, z, yaw = self.detect()
        px, py = p('place_xy').value
        self.get_logger().info(f'picking at {np.round([x, y, z], 3)}, yaw {np.degrees(yaw):.0f}'
                               f' deg; placing at ({px}, {py})')
        # plan everything first: nothing moves unless the whole sequence is reachable
        q_pre = self.solve([x, y, z + up], yaw)
        down = self.vertical(x, y, z + up, z, yaw, q_pre)
        q_place_pre = self.solve([px, py, p('place_z').value + up], 0.0)
        self.vertical(px, py, p('place_z').value + up, p('place_z').value, 0.0, q_place_pre)
        self.add_table()
        self.grip(p('open_rad').value)
        self.move_to(q_pre)
        q_hover, _, shift = self.refine([x, y, z + up], yaw, q_pre, np.zeros(3))
        if p('stage').value in ('hover', 'descend', 'full'):
            x, y, q_hover, shift, off = self.look(x, y, z, yaw, q_hover, shift, up, HOVER_LOOK_MAX)
            if off > HOVER_LOOK_MAX and p('stage').value != 'hover':  # hover only looks
                raise RuntimeError('the wrist and overhead cameras disagree by more than 50 mm')
        if p('stage').value == 'settle':
            # does the arm still move after a vertical move, or does it keep a fixed offset?
            target = np.array([x, y, z])
            for name, qs in (('down', down), ('up', self.vertical(x, y, z, z + up, yaw, down[-1])),
                             ('down again', down)):
                self.straight(qs)
                for k in range(16):
                    self.spin_for(0.25)
                    want = target + [0, 0, up if name == 'up' else 0]
                    err = np.round((want - self.tip()) * 1000, 1)
                    self.get_logger().info(f'{name} +{(k + 1) * 0.25:.2f}s tip error {err} mm')
            self.straight(self.vertical(x, y, z, z + up, yaw, down[-1]))
            self.move_to(PARK)
            return
        if p('stage').value == 'jac':  # how the block moves in the wrist image per mm of tip
            for height in (0.06, 0.03):
                if height < up:
                    q_hover = self.vertical(x, y, z + up, z + height, yaw, q_hover, shift)[-1]
                    self.straight([q_hover])
                for dx, dy in ((0, 0), (0.01, 0), (0, 0.01), (-0.01, 0), (0, -0.01)):
                    q = self.solve(np.array([x + dx, y + dy, z + height]) + shift, yaw,
                                   seed=q_hover[:4])
                    self.straight([q])
                    self.settled_error([x, y, z])
                    tip, px = self.tip() * 1000, self.wrist_px()
                    self.get_logger().info(f'JAC {height * 1000:.0f} tip {np.round(tip, 1)} '
                                           f'px {np.round(px, 1)}')
            self.move_to(PARK)
            return
        if p('stage').value == 'teach':
            q, shift, _, _ = self.descend(x, y, z, yaw, q_hover, up, shift)
            for height in (0.0, 0.03, 0.06):
                if height:
                    q = self.vertical(x, y, z + height - 0.03, z + height, yaw, q, shift)[-1]
                    self.straight([q])
                self.get_logger().info(f'HOLD {height * 1000:.0f} mm')
                self.spin_for(p('hold_s').value if height == 0.0 else 10.0)
            self.move_to(PARK)
            return
        if p('stage').value == 'hover':
            self.spin_for(p('hold_s').value)  # time to photograph the hover pose
            self.move_to(PARK)
            return
        q, shift, x, y = self.descend(x, y, z, yaw, q_hover, up, shift, p('xy_gate_m').value,
                                      look=True)
        if p('stage').value == 'descend':
            self.straight(self.vertical(x, y, z, z + up, yaw, q, shift))
            self.move_to(PARK)
            return
        result = self.grip(p('gripper_close_rad').value)
        self.straight(self.vertical(x, y, z, z + up, yaw, q, shift))
        if not result.stalled:
            self.grip(p('open_rad').value)
            raise RuntimeError('the gripper closed on nothing: the block was missed')
        self.move_to(q_place_pre)
        pz = p('place_z').value
        q, shift, _, _ = self.descend(px, py, pz, 0.0, q_place_pre, up, np.zeros(3))
        self.grip(p('open_rad').value)
        self.straight(self.vertical(px, py, pz, pz + up, 0.0, q, shift))
        self.move_to(PARK)
        self.get_logger().info('done')


def main():
    rclpy.init()
    node = PickPlace()
    try:
        node.run()
    except RuntimeError as err:
        node.get_logger().error(str(err))
        try:
            node.move_to(PARK)
        except RuntimeError as again:
            node.get_logger().error(f'could not park either: {again}')
    rclpy.shutdown()
