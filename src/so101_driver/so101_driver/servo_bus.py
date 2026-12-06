"""Abstract servo bus: the contract between the driver node and real or mock servos."""
from abc import ABC, abstractmethod


class ServoBus(ABC):
    """What the driver needs from a servo bus, real or mock."""

    @abstractmethod
    def read_positions(self):
        """Return a list of ticks, one per joint; None for a joint whose read failed."""

    @abstractmethod
    def write_goals(self, ticks):
        """Send one goal in ticks per joint."""

    @abstractmethod
    def set_torque(self, enabled):
        """Turn the torque of all joints on or off."""

    def close(self):
        """Release the port (optional)."""
