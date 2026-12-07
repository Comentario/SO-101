# SO-101 test bench

A ROS 2 driver and test bench for the low-cost SO-101 robot arm (Feetech STS3215 servos on a Waveshare serial board).
The goal is not a fancy demo: it is a driver that is safe by default, plus tests that run **without the arm**.

> Work in progress. The status table below says what is done, what is verified on the real arm, and what is not.

## What it does

| Interface | Name | Purpose |
|---|---|---|
| Topic (out) | `/joint_states` | Six joint positions in rad at 50 Hz (a failed read is skipped, never published as 0) |
| Topic (in) | `/so101/joint_commands` | Joint targets; checked and clamped inside the safe range |
| Service | `/so101/enable_torque` | Torque on holds the current pose (no jump); off leaves the joints loose |
| Action | `/so101/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory`: timed waypoints, feedback, cancel, result |

Safety rules in the code:

- Torque starts **off**. Commands are checked but not sent until torque is enabled.
- Safe range per joint = calibrated range minus a 50-tick margin. Trajectory goals outside it are **rejected**, not clamped.
- Goals ramp toward the target at most 5 ticks per 20 ms cycle (about 0.38 rad/s).
- The action rejects wrong joints, non-increasing times and goals faster than 0.38 rad/s, and aborts with `-5` if the arm does not arrive within tolerance.

## Layout

```
src/so101_driver/
  so101_driver/
    servo_bus.py     ServoBus: the small interface the node depends on
    feetech_bus.py   real bus (needs the Feetech SDK and the arm)
    mock_bus.py      in-memory bus for tests: no board, no serial port
    limits.py        tick/rad conversion, safe range, speed ramp (pure functions)
    trajectory.py    validation, interpolation, tolerances (pure functions)
    driver_node.py   the ROS 2 node; `use_mock: true` selects MockBus
  test/              pytest: limits, trajectory, MockBus, node on the mock
  config/so101.yaml  ports, joint ids, calibrated ranges, limits
tools/               small scripts used during bring-up (ping, read, move one joint)
docs/bug_log.md      every bug found, how it was found, what it taught
docs/hardware_notes.md
```

## Run

```bash
colcon build --packages-select so101_driver && source install/setup.bash

# real arm (port in config/so101.yaml)
ros2 run so101_driver driver_node --ros-args --params-file src/so101_driver/config/so101.yaml

# no arm: unit tests and the node on MockBus
cd src/so101_driver && python3 -m pytest test -q
```

## Status

| Step | State |
|---|---|
| Driver: joint states, safe commands, torque service | Done, verified on the arm (49.9 Hz, worst gap 45 ms) |
| `FollowJointTrajectory` action | Done, verified on the arm: feedback, cancel, rejections (`-1`, `-2`), `-5`, and a six-joint run that ends `SUCCEEDED` |
| `MockBus` and node tests without the arm | Part 1 done: 43 tests pass, 1 skipped |
| Watchdog (stop if commands go silent) | Designed, **not implemented** |
| Integration tests (`launch_testing`), CI, Docker | Planned |
| MoveIt / kinematics | Not started. The action already speaks `FollowJointTrajectory`, which is what MoveIt would connect to |

## Known limits (measured, not hidden)

- The arm stops short of its goal: the error is steady (ten readings one second apart were identical), between 0.006 and 0.14 rad depending on the joint. The elbow is the worst. Cause not confirmed; the supply is about 5 V and low torque is the main suspect.
- Because of that, the six-joint demo passes only with per-joint tolerances taken from measurement (elbow 0.15 rad, wrist_flex 0.05 rad). The margins are thin, so a pass is not guaranteed on every run.
- `_follow` and `_arrive` (the trajectory loop) have no automated test yet.
- One trajectory at a time: a second goal is rejected while one is running.

The full story, including the bugs and what each one taught, is in [docs/bug_log.md](docs/bug_log.md).
