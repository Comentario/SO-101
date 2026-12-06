"""Move ONE joint +-DELTA ticks smoothly and back. Usage: move_one_joint.py [servo_id] (default 5 = wrist_roll)."""
import sys
import time

from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler

PORT, BAUD = "/dev/ttyACM0", 1_000_000
TORQUE_ENABLE, GOAL_POSITION, PRESENT_POSITION = 40, 42, 56  # STS3215 control table
SID = int(sys.argv[1]) if len(sys.argv) > 1 else 5
DELTA, STEPS, DT = 150, 40, 0.05  # 150 ticks (~13 deg) in 40 steps x 50 ms = 2 s

port = PortHandler(PORT)
if not port.openPort():
    sys.exit(f"cannot open {PORT}")
port.setBaudRate(BAUD)
ph = PacketHandler(0)

start, result, _ = ph.read2ByteTxRx(port, SID, PRESENT_POSITION)
if result != COMM_SUCCESS or not 300 < start < 3800:  # stay away from the 0/4095 wrap
    sys.exit(f"unsafe or unreadable start position: {start} (result {result})")

ph.write2ByteTxRx(port, SID, GOAL_POSITION, start)   # goal = where we are, so torque-on does not jump
ph.write1ByteTxRx(port, SID, TORQUE_ENABLE, 1)
prev = start  # last commanded goal; never re-read mid-move (a failed read returns 0 -> huge jump)
try:
    for target in (start + DELTA, start):            # go, then come back
        for i in range(1, STEPS + 1):
            ph.write2ByteTxRx(port, SID, GOAL_POSITION, round(prev + (target - prev) * i / STEPS))
            time.sleep(DT)
        prev = target
        time.sleep(0.5)
        pos, result, _ = ph.read2ByteTxRx(port, SID, PRESENT_POSITION)
        print(f"target {target}, reached {pos}" if result == COMM_SUCCESS else f"target {target}, read failed ({result})")
finally:
    ph.write1ByteTxRx(port, SID, TORQUE_ENABLE, 0)   # always release the joint
    port.closePort()
