# so101_description

URDF of the SO-101 and a launch file that shows the arm in RViz.

```bash
src/so101_description/scripts/fetch_meshes.sh        # once: downloads the 13 STL (16 MB) and checks them
colcon build --packages-select so101_description && source install/setup.bash
ros2 launch so101_description view.launch.py          # use_mock:=true for no arm, rviz:=false for no window
```

The driver feeds `robot_state_publisher` with `joint_states`; RViz draws the model. Without the meshes
RViz shows errors for the missing STL files. Credits and license: see `NOTICE` and `LICENSE`.
