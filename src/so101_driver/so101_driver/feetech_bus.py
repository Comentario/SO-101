"""Real servo bus: Feetech STS3215 on one serial port, through scservo_sdk."""
from scservo_sdk import COMM_SUCCESS, GroupSyncRead, GroupSyncWrite, PacketHandler, PortHandler

from so101_driver.servo_bus import ServoBus

TORQUE_ENABLE, GOAL_POSITION, PRESENT_POSITION = 40, 42, 56  # STS3215 control table


class FeetechBus(ServoBus):
    """STS3215 servos on one serial bus; `ids` are given in joint order."""

    def __init__(self, port, baudrate, ids):
        """Open the port and prepare the group read of all positions."""
        self.ids = list(ids)
        self._port = PortHandler(port)
        if not self._port.openPort():
            raise OSError(f'cannot open {port}')
        self._port.setBaudRate(baudrate)
        self._ph = PacketHandler(0)  # 0 = little-endian
        self._read = GroupSyncRead(self._port, self._ph, PRESENT_POSITION, 2)
        for sid in self.ids:
            self._read.addParam(sid)

    def read_positions(self):
        """Return ticks per joint, or all None if the cycle failed (never a fake 0)."""
        # shortcut: the SDK stops at the first failed servo, so one failure marks the whole cycle
        if self._read.txRxPacket() != COMM_SUCCESS:
            return [None] * len(self.ids)
        return [self._read.getData(sid, PRESENT_POSITION, 2)
                if self._read.isAvailable(sid, PRESENT_POSITION, 2) else None
                for sid in self.ids]

    def _sync_write(self, address, values):
        """Write one list of bytes per servo to `address` in a single packet."""
        group = GroupSyncWrite(self._port, self._ph, address, len(values[0]))
        for sid, data in zip(self.ids, values):
            group.addParam(sid, data)
        group.txPacket()  # shortcut: write errors are not reported yet, count them in the node

    def write_goals(self, ticks):
        """Send one goal in ticks per joint (low byte first)."""
        self._sync_write(GOAL_POSITION, [[t & 0xFF, (t >> 8) & 0xFF] for t in ticks])

    def set_torque(self, enabled):
        """Turn torque on or off; turning it on first sets goal = present, so nothing jumps."""
        if enabled:
            present = self.read_positions()
            if None in present:
                raise RuntimeError('cannot enable torque: a position read failed')
            self.write_goals(present)
        self._sync_write(TORQUE_ENABLE, [[int(enabled)]] * len(self.ids))

    def close(self):
        """Close the serial port."""
        self._port.closePort()
