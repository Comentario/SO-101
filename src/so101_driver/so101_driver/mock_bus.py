"""Simulated servo bus for tests and CI: no serial port and no scservo_sdk."""
from so101_driver.servo_bus import ServoBus


class MockBus(ServoBus):
    """An ideal arm: a joint sits at its last goal (shortcut: no dead band, no lag)."""

    def __init__(self, start):
        """Start with the joints at `start` ticks."""
        self.pos = list(start)
        self.torque = False
        self.fail_reads = 0  # the next N reads fail, like servos that do not answer
        self.calls = []  # ('read',), ('write', ticks), ('torque', on): the order matters
        self.floor = {}  # joint index -> lowest tick it can reach (an object between the jaws)

    def read_positions(self):
        """Return the positions, or all None while a failure is injected (as the real bus)."""
        self.calls.append(('read',))
        if self.fail_reads > 0:
            self.fail_reads -= 1
            return [None] * len(self.pos)
        return list(self.pos)

    def write_goals(self, ticks):
        """Record the goals; a joint only moves while torque is on."""
        self.calls.append(('write', list(ticks)))
        if self.torque:
            self.pos = [max(t, self.floor.get(i, t)) for i, t in enumerate(ticks)]

    def set_torque(self, enabled):
        """Like the real bus: turning torque on first writes goal = present, or raises."""
        if enabled:
            present = self.read_positions()
            if None in present:
                raise RuntimeError('cannot enable torque: a position read failed')
            self.write_goals(present)
        self.calls.append(('torque', bool(enabled)))
        self.torque = bool(enabled)
