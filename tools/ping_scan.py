"""Ping IDs 0-20 on the servo bus and print which ones answer (read-only)."""
import sys

from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
BAUD = int(sys.argv[2]) if len(sys.argv) > 2 else 1_000_000

port = PortHandler(PORT)
if not port.openPort():
    sys.exit(f"cannot open {PORT}")
port.setBaudRate(BAUD)
ph = PacketHandler(0)  # 0 = little-endian, the STS series byte order

found = []
for servo_id in range(21):
    model, result, _err = ph.ping(port, servo_id)
    if result == COMM_SUCCESS:
        found.append(servo_id)
        print(f"ID {servo_id}: model number {model}")
port.closePort()
print(f"found {len(found)} servo(s): {found}")
