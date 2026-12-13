"""Forward and inverse kinematics of the SO-101, read from the URDF (numpy only).

Five arm joints (pan, lift, elbow, wrist_flex, wrist_roll). The grasp is vertical: the tool axis
(z of gripper_frame_link, pointing from the wrist to the fingertips) points straight down, and
wrist_roll turns the jaws about it. A 5-joint arm cannot do arbitrary orientations, so the IK
solves pan, lift, elbow and wrist_flex for a position plus 'vertical' and sets roll from the yaw.
"""
import xml.etree.ElementTree as ET

import numpy as np

ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']


def rot_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
            @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def rot_axis(axis, angle):
    x, y, z = axis / np.linalg.norm(axis)
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
                     [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
                     [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)]])


class Arm:
    def __init__(self, urdf_path, tip='gripper_frame_link'):
        joints = {}
        for j in ET.parse(urdf_path).getroot().findall('joint'):
            o = j.find('origin')
            a = j.find('axis')
            joints[j.find('child').get('link')] = {
                'name': j.get('name'), 'parent': j.find('parent').get('link'),
                'xyz': np.array([float(v) for v in o.get('xyz').split()]),
                'rpy': [float(v) for v in o.get('rpy').split()],
                'axis': np.array([float(v) for v in a.get('xyz').split()]) if a is not None
                and j.get('type') == 'revolute' else None}
        chain, link = [], tip
        while link in joints:
            chain.append(joints[link])
            link = joints[link]['parent']
        self.chain = chain[::-1]
        self.origins = []
        for j in self.chain:
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = rot_rpy(*j['rpy']), j['xyz']
            self.origins.append(T)

    def fk(self, q):
        """4x4 pose of the tip in base_link for the 5 arm joint angles q."""
        T, i = np.eye(4), 0
        for j, O in zip(self.chain, self.origins):
            T = T @ O
            if j['axis'] is not None:
                R = np.eye(4)
                R[:3, :3] = rot_axis(j['axis'], q[i])
                T, i = T @ R, i + 1
        return T

    def _residual(self, q4, target, tilt=0.0):
        T = self.fk([*q4, 0.0])
        radial = np.array([np.cos(q4[0]), np.sin(q4[0]), 0.0])
        # tip on the target, and the tool axis leaning `tilt` from the vertical in the arm's plane
        return np.append(T[:3, 3] - target, T[:3, 2] @ radial - np.sin(tilt))

    def ik_vertical(self, target, lower, upper, tol=1e-4, tilt=0.0, seed=None):
        """(q pan..wrist_flex, error m) with the tool pointing down on `target`, or None.

        `tilt` (rad) leans the tool forward from the vertical, to reach farther. `seed` is tried
        first (the previous waypoint, to stay on the same solution branch).
        Gauss-Newton from several seeds; the first solution inside the joint limits that has
        the tool pointing down wins. lower/upper: the 4 limits of pan, lift, elbow, wrist_flex.
        """
        target = np.asarray(target, float)
        lower, upper = np.asarray(lower, float), np.asarray(upper, float)
        pan0 = np.arctan2(target[1], target[0])
        seeds = [(pan0, lift, elbow, 0.5) for lift in (-1.0, -0.4, -1.5, 0.2)
                 for elbow in (1.0, 0.3, 1.4)]
        if seed is not None:
            seeds.insert(0, tuple(seed))
        for start in seeds:
            q = np.array(start, float)
            for _ in range(60):
                r = self._residual(q, target, tilt)
                if np.linalg.norm(r) < tol * 0.1:
                    break
                J = np.empty((4, 4))
                for k in range(4):
                    dq = np.zeros(4)
                    dq[k] = 1e-6
                    J[:, k] = (self._residual(q + dq, target, tilt) - r) / 1e-6
                q = q - np.linalg.lstsq(J, r, rcond=None)[0] * 0.8
            T = self.fk([*q, 0.0])
            err = np.linalg.norm(T[:3, 3] - target)
            if (err < tol and T[2, 2] < -np.cos(tilt) + 0.01
                    and np.all(q >= lower) and np.all(q <= upper)):
                return q, err
        return None

    def roll_for_yaw(self, q4, yaw):
        """wrist_roll that makes the jaws close across a cube of the given yaw (modulo 90 deg).

        The jaws close along x of the tip frame; with the tool vertical, rolling turns that axis.
        """
        def closing(roll):
            x = self.fk([*q4, roll])[:3, 0]
            return np.arctan2(x[1], x[0])
        c0 = closing(0.0)
        sign = np.sign(np.angle(np.exp(1j * (closing(0.1) - c0))))
        # the jaws close across a face: target is the block's edge direction (yaw), mod 90 degrees
        d = np.angle(np.exp(1j * 4 * (yaw - c0))) / 4
        return float(sign * d)


def joint_limits(driver_yaml):
    """(lower, upper) in rad of the 5 arm joints: calibrated range minus the driver's margin."""
    import yaml
    with open(driver_yaml) as f:
        p = yaml.safe_load(f)['so101_driver']['ros__parameters']
    ticks = lambda t: (np.asarray(t, float) - 2047) * 2 * np.pi / 4096  # noqa: E731
    lo = ticks(np.array(p['range_min']) + p['margin_ticks'])
    hi = ticks(np.array(p['range_max']) - p['margin_ticks'])
    return lo[:5], hi[:5]
