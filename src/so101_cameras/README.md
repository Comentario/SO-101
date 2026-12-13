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
- `config/overhead_extrinsics.yaml` is the pose of the overhead camera in `base_link`; the launch publishes it as a static TF
  (`base_link` -> `overhead_camera`, the optical frame `usb_cam` stamps its images with). Measured with the board flat on the
  table: the gripper tip (`gripper_frame_link`) was moved by hand to its 4 inner corners (torque off) and `solvePnP` gave the
  board in the image. Fit residual 2-5 mm, reprojection 3-7 px. Redo it if the camera or the board moves (the board is taped
  in place). It holds for the arm posed by hand with torque off; under commanded moves the elbow settles 0.07-0.11 rad
  high, which can shift the tip by about a centimetre, so compare the real tip pose with the target before trusting a grasp.
