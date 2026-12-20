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
- `config/overhead_calibration.yaml` is the overhead intrinsics (1280x720, 9x6 board, 25 mm, 60 views, rms 0.92 px); the launch loads `config/<name>_calibration.yaml` if it exists. The wrist has `config/wrist_calibration.yaml` (rms about 1.3 px, board moved by hand).
- `config/overhead_extrinsics.yaml` is the pose of the overhead camera in `base_link`; the launch publishes it as a static TF
  (`base_link` -> `overhead_camera`, the optical frame `usb_cam` stamps its images with). Measured with the board flat on the
  table: the gripper tip (`gripper_frame_link`) was moved by hand to its 4 inner corners (torque off) and `solvePnP` gave the
  board in the image. Fit residual 2-5 mm, reprojection 3-7 px. Redo it if the camera or the board moves (the board is taped
  in place). It holds for the arm posed by hand with torque off; under commanded moves the elbow settles 0.07-0.11 rad
  high, which can shift the tip by about a centimetre, so compare the real tip pose with the target before trusting a grasp.

## block_detector

Starts with the cameras (`detect:=false` turns it off). Blue blobs in `/overhead/image_raw/compressed` become
`/blocks` (PoseArray in `base_link`) and TF `block_1`, `block_2`, named by distance to the base (no tracking, so the
names swap if the blocks do). Steps: HSV blue (the arm's base is the same blue, so colour is not enough), blob area
600-3000 px and a fill ratio, undistort the centroid, intersect the ray with the table plane raised by half the block
(25.5 mm), keep it only inside the `workspace` box (x 0.12-0.45, y -0.25-0.25 m). Run it with the arm parked away
from the table: the arm's blue parts in view would be seen as blocks if they fall inside the workspace.

Checked against the arm: with torque off, the gripper tip was put on the centre of each block's top face (4 touches,
2 positions of the blocks) and compared with the detector:

| touch | detector x, y (mm) | tip - detector dx, dy (mm) |
|---|---|---|
| 1 block_1 | 294.3, 43.1 | +1.5, +2.0 |
| 1 block_2 | 280.3, 114.5 | -1.9, +1.5 |
| 2 block_1 | 218.8, 53.8 | -2.3, +4.0 |
| 2 block_2 | 334.2, -29.3 | -2.7, +3.7 |

Error 2.4-4.6 mm, mostly +y (mean dy +2.8 mm, dx -1.4 mm). Hand placement is about 1-3 mm of that, so this is an upper
bound. Still open: the fitted table plane is tilted 4.9 degrees from the vertical (hand-touch noise in z or real, not
decided; a horizontal plane was not tried), the yaw jitters by 1-9 degrees (the box includes the cube's side faces, worst
next to a black square), and the check was static: the elbow offset under commanded moves is not in it.

## When WSL gets stuck

Symptoms: `ros2` commands hang, `Failed init_port fastrtps_port…` in the log, `usb_cam` nodes alive
but not publishing, a driver that never publishes `/joint_states`.

- Check `usbipd list`: `Shared` means the device is not attached to WSL any more (a Windows
  sleep or USB reset does that). Re-attach it (`attach_cameras.sh`, `usbipd attach --wsl`).
- A process that dies on a camera or serial port can leave a defunct (`Z`) process, ghost
  `/dev/video*` and `/dev/ttyACM0` entries and stale `/dev/shm/*fastrtps*` files. The re-attached
  arm then shows up as `/dev/ttyACM1` (launch with `port:=/dev/ttyACM1`) and the cameras take
  the next USB/IP ports (the newest two are used). Delete the stale shm files with no ROS node up.
- If the cameras still do not start, `wsl --shutdown` from Windows is the clean reset.
