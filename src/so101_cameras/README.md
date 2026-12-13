# so101_cameras

Wrist and overhead cameras (Innomaker, `usb_cam`): `/wrist/image_raw` and `/overhead/image_raw`
(1280x720 MJPG, 15 Hz; the `fps` launch argument changes the rate).

    scripts/attach_cameras.sh [wrist_busid] [overhead_busid]   # defaults 9-1 and 9-4: check `usbipd.exe list`, they change when the hub is replugged
    ros2 launch so101_cameras cameras.launch.py

- Both cameras report the serial `SN0001`, so by-id names collide. They are told apart by the USB/IP
  port, which follows the attach order: the script attaches the wrist first and the launch takes the
  lower port as the wrist. Busids change if a cable moves to another USB port (`usbipd.exe list`).
- `/dev/videoN` numbers change when a camera drops and comes back; the launch looks them up at start.
- Start them one at a time: both at the same instant made the wrist camera drop off USB/IP, so the
  launch starts the wrist 3 s after the overhead. Stop with Ctrl+C; a leftover `usb_cam_node_exe`
  keeps the device open and the next launch aborts with `terminate called ... 'char*'`.
- `config/overhead_calibration.yaml` is the overhead intrinsics (1280x720, 9x6 board, 25 mm, 60 views, rms 0.92 px); the launch loads `config/<name>_calibration.yaml` if it exists. The wrist has none yet.
