# SO-101 test bench

A ROS 2 Humble stack for the low-cost SO-101 robot arm (Feetech STS3215 servos on a Waveshare serial board): a driver that is **safe by default**, tests that run **without the arm**, MoveIt, two cameras, a block detector and an autonomous pick and place of two small blue blocks (25.5 mm).

> Work in progress. The status table says what is done, what is verified on the real arm, and what is not. The pick and place has worked **once** end to end on the real arm (2026-12-14): that is one success, not a success rate.

## The whole system: three processes

One picture per process (PNG and vector PDF in [docs/](docs/); regenerate with `python3 docs/graphs.py`).
Boxes are nodes, ovals are topics, actions and services are drawn as request / answer arrows, gray dashed boxes belong to another process.

| Process | Starts | What it holds | Graph |
|---|---|---|---|
| 1 | `move_group.launch.py` | `so101_driver`, `robot_state_publisher`, `move_group` (MoveIt) | [process1.png](docs/process1.png) |
| 2 | `cameras.launch.py` | two `usb_cam`, the static camera TF, `block_detector` | [process2.png](docs/process2.png) |
| 3 | `pick_place` | the pick and place node: client of MoveIt, the driver and the gripper | [process3.png](docs/process3.png) |

How a pick goes: the overhead camera finds the block (`/blocks`), `pick_place` moves above it with MoveIt, the wrist camera aligns the gripper over the block, a staged vertical descent, the gripper closes (`stalled` = a block is held), MoveIt carries it, and it is placed from the encoders.

The rest of this page describes the driver (package `so101_driver`) in detail.

## How it fits together

```mermaid
flowchart LR
    subgraph IN["Inputs"]
        T["topic<br/>/so101/joint_commands"]
        A["action<br/>/so101/follow_joint_trajectory"]
        S["service<br/>/so101/enable_torque"]
    end
    subgraph NODE["driver_node"]
        V["check + clamp<br/>to safe range"]
        TR["follow waypoints<br/>every 20 ms"]
        TQ["torque<br/>on / off"]
        TG[("targets")]
        TM["timer 50 Hz<br/>ramp goals, max 5 ticks"]
    end
    BUS{{"ServoBus<br/>(interface)"}}
    F["FeetechBus<br/>real arm, USB serial"]
    M["MockBus<br/>tests, no board"]
    ARM["6 x STS3215 servos"]
    JS["topic<br/>/joint_states 50 Hz"]

    T --> V --> TG
    A --> TR --> TG
    S --> TQ --> TM
    TG --> TM
    TM -- "write goals" --> BUS
    BUS -- "read positions" --> TM
    TM --> JS
    BUS -.-> F --> ARM
    BUS -.-> M
```

The node only talks to the `ServoBus` interface. The same node runs on the real arm (`FeetechBus`) or on `MockBus`, chosen with the parameter `use_mock`. That is what lets the tests run without hardware.

## What happens to a trajectory goal

```mermaid
flowchart TD
    G["goal received"] --> C{"torque on and<br/>position known?"}
    C -- no --> E1["ABORTED -1"]
    C -- yes --> W{"valid?<br/>joints, limits, times,<br/>speed up to 0.38 rad/s"}
    W -- no --> E2["ABORTED -1 or -2"]
    W -- yes --> F["follow waypoints<br/>feedback every 20 ms"]
    F -- "cancel" --> X["CANCELED<br/>arm holds position"]
    F -- "torque turned off" --> E3["ABORTED -1"]
    F --> AR{"arrived within tolerance?<br/>waits up to 1 s"}
    AR -- yes --> OK["SUCCEEDED"]
    AR -- no --> E4["ABORTED -5<br/>names the worst joint"]
```

Bad goals are **rejected, not clamped**: a client that asks for something outside the safe range should hear about it.

## Safety rules in the code

| Rule | Why |
|---|---|
| Torque starts **off** | Commands are checked but nothing moves until torque is enabled |
| Enabling torque first writes goal = present pose | The servo remembers its last goal; without this the arm would jump to it |
| Safe range = calibrated range minus 50 ticks | Keeps away from the mechanical stops |
| Goals move at most 5 ticks per 20 ms (about 0.38 rad/s) | Speed limit |
| A failed read is skipped, never published as 0 | A fake 0 would look like a real position |

## Status

| | Step | State |
|---|---|---|
| ✅ | Driver: joint states, safe commands, torque service | Verified on the arm: 49.9 Hz, worst gap 45 ms |
| ✅ | `FollowJointTrajectory` and `GripperCommand` actions | Verified on the arm: feedback, cancel, rejections, `-5`; the gripper ends `stalled` when it holds a block |
| ✅ | `MockBus` and node tests without the arm | Driver 78 tests pass (1 skipped); cameras 8, pick and place 6, MoveIt config 3 |
| ✅ | MoveIt (OMPL, joint goals) | Used on the real arm for the free moves |
| ✅ | Cameras (overhead + wrist), calibration, block detector | With the lamp on: 400 of 400 frames, std 0.4 mm. In dim light it was unreliable |
| 🟡 | Pick and place | **One** full autonomous run on the real arm (2026-12-14): block at (0.22, 0.055), placed within 1.2 mm of the target and left standing. Repeatability not measured |
| ⬜ | Watchdog (stop if commands go silent) | Designed, **not implemented** (the parameter exists but nothing reads it) |
| ⬜ | Evaluation (success rate over several positions), integration tests, CI, Docker | Planned |

## Run

```bash
colcon build && source install/setup.bash

# Process 1: driver + MoveIt (use_mock:=true runs without the arm)
ros2 launch so101_moveit_config move_group.launch.py use_mock:=false rviz:=false

# Process 2: cameras + block detector (needs the cameras attached to WSL, see so101_cameras/README.md)
ros2 launch so101_cameras cameras.launch.py

# Process 3: torque on, then the pick and place (the numpy in ~/.local breaks cv2: keep it out)
ros2 service call /so101/enable_torque std_srvs/srv/SetBool "{data: true}"
PYTHONNOUSERSITE=1 ros2 run so101_pick_place pick_place --ros-args -p stage:=full

# no arm: unit tests
cd src/so101_driver && python3 -m pytest test -q
```

The arm must be clear and someone present before the last command: it moves. Package details: [so101_cameras](src/so101_cameras/README.md), [so101_moveit_config](src/so101_moveit_config/README.md), [so101_pick_place](src/so101_pick_place/README.md).

## Repo map

```
src/so101_driver/        driver node, ServoBus (real and mock), pure helpers, config, tests
src/so101_description/   URDF and meshes
src/so101_moveit_config/ MoveIt config and launch
src/so101_cameras/       usb_cam launch, camera calibration, block detector
src/so101_pick_place/    pick_place node, own FK / IK
tools/                   small bring-up scripts (ping, read, move one joint)
docs/                    node graphs (graphs.py, process1-3), bug_log.md
```

## Known limits (measured, not hidden)

- The arm **stops short** of its goal by a steady, direction-dependent amount (0.006 to 0.14 rad, the elbow is the worst), so goal tolerances are per joint and measured. Cause not confirmed: the supply is about 5 V for 7.4 V servos.
- After a free MoveIt move the tip is 13 to 19 mm off; the pick and place corrects it from the encoders and the wrist camera. The place has no visual correction (about 5 mm).
- The wrist camera pixel was taught **with the lamp on**: if the light changes, run `-p stage:=teach` again.
- Reach with the gripper vertical is practically x 0.18 to 0.24 m, |y| up to about 0.08 m.
- The two blocks are named by distance to the base, with no tracking.
- One goal at a time in the driver (trajectory and gripper share a lock); the trajectory loop is tested only through the node on the mock.

The full story, with each bug and what it taught, is in [docs/bug_log.md](docs/bug_log.md).
