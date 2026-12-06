# Bug & lessons timeline (SO-101 test bench)

One line per problem, in the order they happened. Add new ones at the bottom.

| # | When | Symptom | Root cause | How we found it | Lesson |
|---|------|---------|------------|-----------------|--------|
| 1 | 05/12 | `/dev/ttyACM0` disappears (about 5 times) | USB board detached from WSL when power/USB cable moved | `dmesg` shows `USB disconnect` | Re-run `usbipd attach`. Check `ls /dev/ttyACM*` before blaming code |
| 2 | 05/12 | Ping finds 0 servos at every baudrate | The 5 V supply was not plugged in. USB only powers the board chip | Raw ping returned no bytes at all | Port exists but silence -> check power first |
| 3 | 05/12 | Ping to ID 1 returns `-7` (bad packet), raw bytes `ff 40 20 fc` | All 6 servos still had the factory ID 1 and answered at once (bus collision) | Result code `-7` = something answered but corrupted; ID 2 gave `-6` (silence) | Read the result code, not just "found/not found". Fix: set IDs one at a time |
| 4 | 05/12 | LeRobot needs Python >= 3.12, ROS Humble uses 3.10 | Two incompatible Python worlds | Install guide + `python3 --version` | Isolated conda env; run it with `env -u PYTHONPATH` so ROS's PYTHONPATH does not leak in |
| 5 | 05/12 | Position jumps 29 -> 3921 for a small move | Encoder wraps at 0/4095; 4 of 6 joints cross zero | Moved each joint by hand while reading | Unwrap around a per-joint center in `limits.py` and unit-test it (M2) |
| 6 | 05/12 | Neighbour joint moves +-17 ticks when another is moved | Mechanical coupling / backlash | Read all 6 columns while moving one | Real noise source for repeatability tests (M5) |
| 7 | 05/12 | (latent, never triggered) mid-move re-read | `read2ByteTxRx` returns 0 when the read fails -> goal ~tick 50, a ~180 deg jump | Daniel found it by computing the first goal by hand | Never feed a read into a move without checking `result`. Interpolate from the last commanded goal |
| 8 | 05/12 | Decision 'we will not calibrate' was wrong | Made before we knew 4 of 6 joints cross 0/4095; a goal that crosses zero can send the servo the long way round | Reading the LeRobot source (`set_half_turn_homings`) after the wrap showed up | Revisit earlier decisions when a new fact appears. Calibration moved zero to mid-range (homing offset in the servo) |
| 9 | 05/12 | Homing offset reads as 3962 but calibration JSON says -1914 | Servo stores negatives as sign-magnitude (bit 11 = sign), not two's complement | Compared JSON with raw register 31: 2048 + 1914 = 3962 | Know the encoding of every register before decoding it; worth a unit test when the driver reads it |
| 10 | 05/12 | Calibrated ranges are only what the hand reached | Calibration records the min/max seen while moving by hand, not the true mechanical stops | Reading the calibration flow in the LeRobot source | Keep a 50-tick safety margin inside each range; real limits are measured in M5 |
| 11 | 05/12 | wrist_roll has range 0-4095 (full turn) so it can still wrap | LeRobot treats it as a full-turn joint | Calibration table (min 0, max 4095) | Margin clamps it to 50..4045, avoiding the zero crossing (known shortcut, a few degrees lost) |
| 12 | 05/12 | Gripper range is +0.01..+2.07 rad, not symmetric | 0 rad is the closed gripper, it only opens one way | Converted the calibrated ranges to radians | A negative gripper command is always clamped; do not assume joints are symmetric |
| 13 | 05/12 | Planted bug in `rad_to_ticks`: `/ math.pi` instead of `/ (2 * math.pi)` | Missing factor 2 | 4 tests failed; pdb showed rad_to_ticks(-3.14) = -2047 instead of 0 | The center value (2047) hides a scale error because 0 x anything = 0: test several positions and the extremes |
| 14 | 05/12 | I claimed `roundtrip[2047]` passed, but the output only showed the last lines | I deduced it instead of reading it (`tail -3`) | Daniel asked where it said so | Quote what the output shows; verify an inference before stating it as fact |
| 15 | 05/12 | `ros2 topic hz /joint_states`: avg 49.2 Hz (OK) but `max` gap 0.654 s in ~7200 msgs, node logged `position read failed` while the arm was moved by hand | A failed SDK read waits ~34 ms (LATENCY_TIMER*2+2), so 0.65 s is ~12 failed cycles in a row: a servo was deaf for >0.5 s (hypothesis: intermittent 3-pin connector, or noise from hand-moved servos; NOT confirmed) | Compared `hz` min/max/std dev with the node's WARN log; read the SDK timeout code | Judge a rate by its max gap, not only its mean: a 0.65 s gap would have tripped the 0.5 s watchdog. Reseat connectors and repeat; this is a natural fault-injection case for M6 (STALE and recovery). 06/12 follow-up: 3000 reads at 50 Hz with the arm still = 0 failed, longest gap 41 ms; 2000 reads while moving it by hand = 0 failed, longest gap 45 ms (no ROS). Daniel then recalled he had unplugged a cable for a moment during that run: that is the most likely cause (not a bug). The node survived: it warned, kept running, and recovered |
| 16 | 06/12 | `position read failed` appeared again in the node log, ~140 s after a clamp test; the node kept running | Intermittent; happened while the gripper was moved by hand. A 2000-read test moving other joints by hand gave 0 failures | Node log; no gap measurement this time | Intermittent read failures are normal on a hand-moved arm: the node must count and report them (diagnostics/STALE), not just log. Daniel confirmed he was moving the gripper by hand at that moment. Hypothesis (unconfirmed): the gripper is the last servo in the chain and its cable/connector is stressed when moved; reseat it and retest |
| 17 | 06/12 | Predicted `echo` = 0 for a goal of 2051 ticks; the arm read exactly 0.0 (= 2047 ticks) | 0 rad is the center 2047, not 2051 (2051 = +0.006 rad). And the servo stopped 4 ticks short of the goal (dead band) | Compared the predicted value with `echo` | Dead band confirmed 3 times (-2.8, +4.6, -4 ticks): the servo stops 3-5 ticks short. Ticks are absolute (0-4095): 0.5 rad = 326 ticks of displacement, so 2047-326 = 1721, never -326 |

## Open issues (found in review, not yet fixed)
- A lost final goal write is never retried: `write_goals` only runs when the goal changes. Plan: write every cycle while torque is on (with the watchdog work).
- Node and servos can disagree about torque after a crash: read register 40 at startup (M6, crash/recovery test).
- Read/write errors are logged but not counted yet (diagnostics, later).

## Implementation timeline (what was built, in order)
| When | What | Evidence |
|------|------|----------|
| 04/12 night | M0: ROS 2 + colcon workspace, empty package `so101_driver`, board attached with usbipd | `/dev/ttyACM0`, `ros2 pkg list` |
| 05/12 | `tools/ping_scan.py`, `read_positions.py`, `move_one_joint.py`, `set_motor_id.py` (hardware scripts) | IDs 1-6 found; wrist_roll moved +-150 ticks |
| 05/12 | LeRobot env (Miniforge, Python 3.12) used only to assign IDs; `lerobot-calibrate` run | `calibration/follower.json`, registers verified |
| 05/12 | `limits.py` (ticks <-> rad, clamp, safe ticks, step_toward) + `test_limits.py` | 20 tests green; planted bug caught with pdb |
| 05/12 | `servo_bus.py` (contract), `feetech_bus.py` (real bus, no fake zeros), `config/so101.yaml` | read of 6 positions, 570 Hz bus rate |
| 05/12 | `driver_node.py`: publishes `/joint_states` | `ros2 topic hz` ~49.2 Hz |
| 06/12 | `driver_node.py`: command subscriber (validate, clamp, WARN), 5-input manual test | log matched all predictions |
| 06/12 | `enable_torque` service (goal = present before torque) | on/off without a jump, joints held rigid |
| 06/12 | Speed limiter (5 ticks/cycle ~22 deg/s) and first motion by command | wrist_roll +0.2 rad smooth; gripper clamp moves it to the limit |
| 06/12 | flake8 and pep257 pass on the package | `pytest test/test_flake8.py test/test_pep257.py` |
| 06/12 | Rate re-measured on the full node (50.000 Hz, max gap 45 ms); M2 closed. `git init`, `.gitignore`, first commit `55aeec8` and push to `Comentario/SO-101` (public); `colcon test`: 23 tests, 0 failures | `git ls-remote origin` matches local HEAD |
