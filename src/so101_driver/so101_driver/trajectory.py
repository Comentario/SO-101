"""Pure checks for a joint trajectory goal (no ROS, so they are unit-testable)."""
import math

INVALID_GOAL = -1    # same values as FollowJointTrajectory.Result
INVALID_JOINTS = -2
MAX_SPEED = 0.38     # rad/s: 5 ticks per 20 ms cycle is the driver's speed limit


def validate_trajectory(names, joint_names, points, start, bounds):
    """
    Return None if the goal is acceptable, else (error_code, reason).

    points: list of (time_s, [rad, ...]) in joint_names order.
    start: current position in rad, in `names` order.
    bounds: safe (low_rad, high_rad) per joint, in `names` order.
    """
    if sorted(joint_names) != sorted(names):
        return INVALID_JOINTS, f'expected joints {names}, got {list(joint_names)}'
    if not points:
        return INVALID_GOAL, 'trajectory has no points'
    prev_t = 0.0  # shortcut: a first point at t=0 is rejected, extend if a client needs it
    prev = [start[names.index(n)] for n in joint_names]
    for t, pos in points:
        if len(pos) != len(joint_names) or not all(math.isfinite(p) for p in pos):
            return INVALID_GOAL, f'bad positions at t={t}'
        for n, p in zip(joint_names, pos):
            low, high = bounds[names.index(n)]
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


def tolerances(joint_names, goal_tolerance):
    """
    Return the position tolerance in rad for each joint, in joint_names order.

    goal_tolerance is a list of (name, position) pairs; a missing or zero
    entry means "use the server default", as the action interface says.
    """
    given = dict(goal_tolerance)
    return [given.get(n) or DEFAULT_TOL for n in joint_names]
