"""Pure stall check for the gripper (no ROS, so it is unit-testable)."""

GRACE_S = 0.3        # s after the goal starts: the servo has not begun to move yet
WINDOW_S = 0.2       # s of fresh reads that must show no movement
MAX_MOVE_TICKS = 2   # a jaw that moves at most this much over the window is not moving
STALE_S = 0.1        # the newest read may not be older than this


def is_stalled(samples, error_ticks, now, min_error_ticks):
    """
    Say whether the jaws are blocked: still outside the goal tolerance and not moving.

    samples: [(time_s, ticks)] of FRESH reads, oldest first (a failed or repeated read is not a
    sample, so a dead bus never looks like "not moving").
    error_ticks: goal minus present. min_error_ticks: the goal tolerance in ticks.
    """
    if abs(error_ticks) <= min_error_ticks or not samples:
        return False
    newest = samples[-1][0]
    if now - newest > STALE_S or samples[0][0] > newest - WINDOW_S:
        return False  # stale reads, or less than a full window of history
    recent = [ticks for t, ticks in samples if t >= newest - WINDOW_S]
    return max(recent) - min(recent) <= MAX_MOVE_TICKS
