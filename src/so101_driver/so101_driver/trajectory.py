"""Pure checks for a joint trajectory goal (no ROS, so they are unit-testable)."""
import math

INVALID_GOAL = -1    # same values as FollowJointTrajectory.Result
INVALID_JOINTS = -2
MAX_SPEED = 0.38     # rad/s: 5 ticks per 20 ms cycle is the driver's speed limit


START_TOL = 0.05  # rad: how far a t=0 first point may be from the arm's real pose
HOLD_TOL = 0.01   # rad: a joint that moves less than this in the goal is only being held


def drop_start_point(names, joint_names, points, start, tol=START_TOL):
    """
    Return (points, None) without a first point at t=0, or (points, (error_code, reason)).

    MoveIt starts every trajectory with the current pose at t=0. The driver adds the arm's own
    pose as time 0 itself, so that point is a duplicate and is dropped. If it is not where the arm
    really is, the client has a wrong idea of the arm and the goal is refused.
    """
    if not points or points[0][0] != 0.0 or any(n not in names for n in joint_names):
        return points, None  # nothing to drop, or malformed: validate_trajectory reports it
    pos = points[0][1]
    if len(pos) != len(joint_names):
        return points, None
    far = max(abs(p - start[names.index(n)]) for n, p in zip(joint_names, pos))
    if not far <= tol:  # written this way so a NaN counts as "far"
        return points, (INVALID_GOAL, f'first point at t=0 is {far:.2f} rad from the arm')
    return points[1:], None


def strip_held_joints(names, joint_names, points, start, tol=HOLD_TOL):
    """
    Return (joint_names, points) without the joints the goal does not move.

    A client that says "stay" sends the pose it read, and a loaded servo sits a bit off its goal.
    Taking that pose as the new goal would let the error grow with every goal (a ratchet), so a
    joint within `tol` of the arm's pose at every point keeps the target it already has. If no
    joint moves, both lists come back empty. A malformed goal comes back unchanged, for
    validate_trajectory to report.
    """
    if not joint_names or len(set(joint_names)) != len(joint_names) \
            or any(n not in names for n in joint_names) \
            or any(len(pos) != len(joint_names) for _, pos in points):
        return joint_names, points
    # NaN is not <= tol, so it counts as moving and validate_trajectory refuses it
    moving = [k for k, n in enumerate(joint_names)
              if not all(abs(pos[k] - start[names.index(n)]) <= tol for _, pos in points)]
    return ([joint_names[k] for k in moving],
            [(t, [pos[k] for k in moving]) for t, pos in points])


def validate_trajectory(names, joint_names, points, start, bounds, slack=0.0):
    """
    Return None if the goal is acceptable, else (error_code, reason).

    A goal may name only some of the joints: the others keep their goal. A name that is unknown,
    repeated or missing (an empty list) is refused.

    points: list of (time_s, [rad, ...]) in joint_names order.
    start: current position in rad, in `names` order.
    bounds: safe (low_rad, high_rad) per joint, in `names` order.
    slack: an arm that is already outside a bound by at most this much (rad, one value or one per
    joint in `names` order) may start there; its points may not go farther out than it is. This
    lets a sagged joint come back in on its own.
    """
    if not joint_names or len(set(joint_names)) != len(joint_names) \
            or any(n not in names for n in joint_names):
        return INVALID_JOINTS, f'expected distinct joints from {names}, got {list(joint_names)}'
    prev_t = 0.0  # shortcut: a first point at t=0 is rejected, extend if a client needs it
    prev = [start[names.index(n)] for n in joint_names]
    for t, pos in points:
        if len(pos) != len(joint_names) or not all(math.isfinite(p) for p in pos):
            return INVALID_GOAL, f'bad positions at t={t}'
        for n, p in zip(joint_names, pos):
            low, high = bounds[names.index(n)]
            s = start[names.index(n)]
            sl = slack[names.index(n)] if isinstance(slack, (list, tuple)) else slack
            if low - sl <= s < low:
                low = s
            elif high < s <= high + sl:
                high = s
            if not low - 1e-6 <= p <= high + 1e-6:  # 1e-6: float noise at the exact limit
                return INVALID_GOAL, f'{n}: {p:.2f} rad outside [{low:.2f}, {high:.2f}]'
        if t <= prev_t:
            return INVALID_GOAL, f'time_from_start not increasing at t={t}'
        speed = max(abs(a - b) for a, b in zip(pos, prev)) / (t - prev_t)
        if speed > MAX_SPEED:
            return INVALID_GOAL, f'too fast: {speed:.2f} rad/s > {MAX_SPEED}'
        prev_t, prev = t, pos
    return None


def interpolate(way, t):
    """
    Return the linear position at time t along way = [(time_s, [rad, ...]), ...].

    The first waypoint is the start (time 0); after the last one it stays there.
    """
    t = max(t, way[0][0])
    if t >= way[-1][0]:
        return list(way[-1][1])
    for (t0, p0), (t1, p1) in zip(way, way[1:]):
        if t < t1:
            f = (t - t0) / (t1 - t0)
            return [a + f * (b - a) for a, b in zip(p0, p1)]


DEFAULT_TOL = 0.02   # rad: well above the 3-5 tick dead band (about 0.007 rad)
DEFAULT_WAIT = 1.0   # s allowed after the trajectory ends to get inside the tolerance


def tolerances(joint_names, goal_tolerance, defaults=None):
    """
    Return the position tolerance in rad for each joint, in joint_names order.

    goal_tolerance is a list of (name, position) pairs from the client; a missing or zero
    entry means "use the server default", as the action interface says. The server default is
    defaults[name] (a dict) or, failing that, DEFAULT_TOL.
    """
    given = dict(goal_tolerance)
    defaults = defaults or {}
    return [given.get(n) or defaults.get(n) or DEFAULT_TOL for n in joint_names]
