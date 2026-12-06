"""Read the 6 joint positions (ticks, 0-4095) for N seconds, read-only. Usage: read_positions.py [seconds]"""
import sys
import time

from scservo_sdk import COMM_SUCCESS, GroupSyncRead, PacketHandler, PortHandler

PORT, BAUD = "/dev/ttyACM0", 1_000_000
PRESENT_POSITION, VOLTAGE, TEMPERATURE = 56, 62, 63  # STS3215 control table
JOINTS = {1: "shoulder_pan", 2: "shoulder_lift", 3: "elbow_flex",
          4: "wrist_flex", 5: "wrist_roll", 6: "gripper"}

port = PortHandler(PORT)
if not port.openPort():
    sys.exit(f"cannot open {PORT}")
port.setBaudRate(BAUD)
ph = PacketHandler(0)  # little-endian, STS series

for sid, name in JOINTS.items():  # sanity check once: voltage is in 0.1 V units
    volt, r1, _ = ph.read1ByteTxRx(port, sid, VOLTAGE)
    temp, r2, _ = ph.read1ByteTxRx(port, sid, TEMPERATURE)
    ok = r1 == COMM_SUCCESS and r2 == COMM_SUCCESS
    print(f"{sid} {name}: {volt / 10:.1f} V, {temp} C" if ok else f"{sid} {name}: read failed")

group = GroupSyncRead(port, ph, PRESENT_POSITION, 2)
for sid in JOINTS:
    group.addParam(sid)

end = time.time() + (float(sys.argv[1]) if len(sys.argv) > 1 else 0)
while True:
    if group.txRxPacket() != COMM_SUCCESS:
        print("sync read failed")
    else:
        print("  ".join(f"{name}={group.getData(sid, PRESENT_POSITION, 2)}" for sid, name in JOINTS.items()))
    if time.time() >= end:
        break
    time.sleep(0.5)
port.closePort()
