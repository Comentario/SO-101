# SO-101 test bench

A ROS 2 driver and test bench for the low-cost SO-101 robot arm (Feetech STS3215 servos on a Waveshare serial board).
The goal is not a fancy demo: it is a driver that is **safe by default**, plus tests that run **without the arm**.

> Work in progress. The status table says what is done, what is verified on the real arm, and what is not.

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
| ✅ | `FollowJointTrajectory` action | Verified on the arm: feedback, cancel, rejections, `-5`, a six-joint run that ends `SUCCEEDED` |
| 🟡 | `MockBus` and node tests without the arm | Part 1 done: 43 tests pass, 1 skipped |
| ⬜ | Watchdog (stop if commands go silent) | Designed, **not implemented** |
| ⬜ | Integration tests, CI, Docker | Planned |
| ⬜ | MoveIt | Not started. The action already speaks `FollowJointTrajectory`, which is what MoveIt connects to |

## Run

```bash
colcon build --packages-select so101_driver && source install/setup.bash

# real arm (port and joint ids in config/so101.yaml)
ros2 run so101_driver driver_node --ros-args --params-file src/so101_driver/config/so101.yaml

# no arm: unit tests and the node on MockBus
cd src/so101_driver && python3 -m pytest test -q
```

## Repo map

```
src/so101_driver/
  so101_driver/   servo_bus.py (interface), feetech_bus.py (real), mock_bus.py (tests),
                  limits.py and trajectory.py (pure functions), driver_node.py (the node)
  test/           limits, trajectory, MockBus, node on the mock
  config/         ports, joint ids, calibrated ranges, limits
tools/            small bring-up scripts (ping, read, move one joint)
docs/bug_log.md   every bug found, how it was found, what it taught
```

## Known limits (measured, not hidden)

- The arm **stops short** of its goal. The error is steady (ten readings one second apart were identical) and goes from 0.006 to 0.14 rad depending on the joint; the elbow is the worst. Cause not confirmed: the supply is about 5 V and low torque is the main suspect.
- So the six-joint demo passes only with per-joint tolerances taken from measurement (elbow 0.15 rad, wrist_flex 0.05 rad). The margins are thin, so a pass is **not guaranteed on every run**.
- The trajectory loop has no automated test yet. One trajectory at a time.

The full story, with each bug and what it taught, is in [docs/bug_log.md](docs/bug_log.md).
