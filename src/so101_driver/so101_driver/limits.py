"""Pure helpers: servo ticks <-> radians, and clamping. No ROS, no hardware."""
import math

TICKS_PER_REV = 4096
CENTER_TICKS = 2047  # after lerobot-calibrate, mid-range of every joint reads ~2047


def ticks_to_rad(ticks: int) -> float:
    """Convert servo ticks to radians, with the calibrated center as 0 rad."""
    return (ticks - CENTER_TICKS) * 2 * math.pi / TICKS_PER_REV


def rad_to_ticks(rad: float) -> int:
    """Convert radians to the nearest servo tick (inverse of ticks_to_rad)."""
    return round(rad * TICKS_PER_REV / (2 * math.pi)) + CENTER_TICKS


def clamp(value, low, high):
    """Return value limited to the closed interval [low, high]."""
    return max(low, min(high, value))


def rad_to_safe_ticks(rad, low, high, margin=50):
    """Convert rad to ticks limited to the safe range; also say if it was limited."""
    ticks = rad_to_ticks(rad)
    safe = clamp(ticks, low + margin, high - margin)
    return safe, safe != ticks


def step_toward(current, target, max_step):
    """Move current toward target by at most max_step."""
    return current + clamp(target - current, -max_step, max_step)
