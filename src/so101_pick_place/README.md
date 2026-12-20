# so101_pick_place

`ros2 run so101_pick_place pick_place` picks one block seen on `/blocks` (see `so101_cameras`) and puts it
down at a fixed point. Run it with the arm parked, torque on and `move_group` running.

- **Kinematics** (`kinematics.py`): FK read from the URDF (checked against the real TF to 0.1 mm) and an IK that puts
  the tip on a point with the tool pointing down, tilting forward only if it must (0, 10, 20, 30 degrees). wrist_roll
  turns the jaws to the block's yaw. MoveIt's own IK (`position_only_ik`) cannot keep the gripper vertical.
- **Reach with the gripper vertical** (tip at mid-height of a block, from the IK, with the driver's joint limits):
  x 0.10-0.30 m for |y| <= 80 mm, 0.18-0.26 m at |y| = 120 mm, nothing beyond. Past x = 0.30 only leaning 10-40 degrees and
  |y| <= 40 mm. Keep blocks in x 0.14-0.30, |y| <= 0.08.
- **Sequence:** plan the whole thing first (nothing moves if a point is unreachable), table as a collision box, open the
  gripper (0.6 rad, about 70 mm between the jaws), MoveIt joint goal to 6 cm above the block, re-aim until the measured tip
  is within 3 mm (the elbow settles high), straight vertical descent through IK waypoints sent to the driver, close:
  `stalled` = holding, `reached_goal` = closed on nothing, so it lifts and stops. Then up, MoveIt to 6 cm above the place
  point (`place_xy`, default the board's corner C), down, open, up, park.
- Parameters: `block` (1 = nearest the base), `place_xy`, `open_rad`, `approach_m`, `table_top_z`, `place_z`,
  `velocity_scaling`.
- Mock: `move_group.launch.py use_mock:=true mock_object_ticks:=2190` puts a "block" in the gripper.
  Run on the mock with a fake `/blocks`: picks, places and parks; with no block it stops with "the block was
  missed"; a block at x 0.45 is refused before moving.
- Not checked on the real arm yet. The first real run: hover only, compare the measured tip with the target.
