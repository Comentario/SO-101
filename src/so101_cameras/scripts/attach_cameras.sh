#!/bin/bash
# Attach the two cameras to WSL in a fixed order: the wrist first, so it gets the lower USB/IP port.
# Busids change if the cables move to another USB port: check `usbipd.exe list` and pass them.
WRIST=${1:-9-1}; OVERHEAD=${2:-9-4}
usbipd.exe detach --busid "$WRIST" 2>/dev/null; usbipd.exe detach --busid "$OVERHEAD" 2>/dev/null
sleep 2
usbipd.exe attach --wsl --busid "$WRIST" && sleep 2 && usbipd.exe attach --wsl --busid "$OVERHEAD"
