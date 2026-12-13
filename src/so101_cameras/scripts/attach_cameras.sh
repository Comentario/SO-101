#!/bin/bash
# Attach the two cameras (VID:PID 0c45:6366) to WSL in a fixed order: the wrist first, so it gets the
# lower USB/IP port. The busids change whenever the hub is replugged, so they are looked up:
# the lower busid is the wrist. Pass them to override: attach_cameras.sh WRIST OVERHEAD
if [ $# -eq 2 ]; then WRIST=$1; OVERHEAD=$2; else
  IDS=($(usbipd.exe list | tr -d '\r' | awk '$2=="0c45:6366"{print $1}' | sort -t- -k1,1n -k2,2n))
  [ ${#IDS[@]} -eq 2 ] || { echo "expected 2 cameras 0c45:6366, found ${#IDS[@]}"; exit 1; }
  WRIST=${IDS[0]}; OVERHEAD=${IDS[1]}
fi
echo "wrist $WRIST, overhead $OVERHEAD"
usbipd.exe detach --busid "$WRIST" 2>/dev/null; usbipd.exe detach --busid "$OVERHEAD" 2>/dev/null
sleep 2
usbipd.exe attach --wsl --busid "$WRIST" && sleep 2 && usbipd.exe attach --wsl --busid "$OVERHEAD"
