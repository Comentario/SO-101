"""Tell the two Innomaker cameras apart.

Both report the same serial (SN0001), so by-id names collide. What differs is the USB/IP
virtual port (usb-0:N), which follows the attach order: attach_cameras.sh attaches the wrist
camera first, so the lower port is the wrist and the next one the overhead.
"""
import glob
import os
import re

PATTERN = '/dev/v4l/by-path/platform-vhci_hcd.0-usb-0:*:1.0-video-index0'


def pick_devices(paths):
    """Return (wrist, overhead) from the by-path capture nodes, lowest port first."""
    def port(path):
        return int(re.search(r'usb-0:(\d+):', path).group(1))
    found = sorted(paths, key=port)[-2:]  # ghost ports can linger after a re-attach
    if len(found) != 2:
        raise RuntimeError(f'expected 2 cameras on USB/IP, found {len(found)}: {found}. '
                           'Run attach_cameras.sh.')
    return found[0], found[1]


def find_devices():
    # usb_cam cannot open a relative symlink such as ../../video0, so hand it /dev/videoN
    return tuple(os.path.realpath(d) for d in pick_devices(glob.glob(PATTERN)))
