# SO-101 hardware notes (measured, 05/12/2026)

## Bus / setup
- Waveshare board: both jumpers on **B** (USB ~ SERVO). Supply 5 V; servos read 5.1-5.2 V.
- Servo IDs (STS3215, model number 777): 1 shoulder_pan, 2 shoulder_lift, 3 elbow_flex,
  4 wrist_flex, 5 wrist_roll, 6 gripper. Baudrate 1 000 000. Assigned with LeRobot (`tools/set_motor_id.py`).
- Registers (confirmed from rustypot's STS3215 table): torque_enable 40, goal_position 42,
  present_position 56, present_load 60, present_voltage 62 (0.1 V), present_temperature 63.

## [PRE-CALIBRATION, superseded below] Position wrap-around
- Position is 0-4095 ticks per turn. A joint crossing the zero makes the raw reading jump
  (seen on shoulder_pan: 29 -> 3921 -> ... -> 3453 -> ... 661 -> 35 -> 3952).
- shoulder_pan range seen by hand: ~3450 .. ~660 through 0 (about 1300 ticks, ~115 deg).
- Rest readings are close to 0 for shoulder_pan (65), shoulder_lift (131), gripper (10).
- To do: unwrap the reading around a per-joint center (so the full range is continuous)
  and unit-test it. Full movement range is wanted, so do not clip at 0.

## ID -> joint mapping verified by hand (read_positions.py, torque off)
Moving one joint changed only its own column (small coupling noise on neighbours: ~+-17 ticks).
| ID | joint | range seen by hand (ticks) | crosses 0? |
|----|-------|----------------------------|-----------|
| 1 | shoulder_pan | ~3450 .. ~660 (~1300) | yes |
| 2 | shoulder_lift | 129 .. 1032 (~900) | no |
| 3 | elbow_flex | 3968 .. 1172 (~1300) | yes |
| 4 | wrist_flex | 374 .. 2142 (~1770) | no |
| 5 | wrist_roll | 1154 .. 4023+ (~2900+) | probably (was still rising) |
| 6 | gripper | ~3975 .. 1171 (~1300) | yes |
Ranges are what the hand reached, NOT the measured mechanical limits (that is M5).

## Move test (tools/move_one_joint.py, wrist_roll ID 5, +-150 ticks in 2 s)
- target 2144 -> reached 2142 (-2); target 1994 -> reached 1995 (+1). Motion judged smooth by hand.
- Bug found and fixed: re-reading the position mid-move. `read2ByteTxRx` returns 0 when the read fails,
  which would command a ~180 deg jump. Rule: never feed a read into a move without checking `result`.
- finally: torque off is fine for wrist_roll only. Do NOT use it on elbow_flex / wrist_flex (loaded joints fall).

## Environment
- LeRobot (only for ID setup) lives in ~/miniforge3, env `lerobot`, Python 3.12. Run it with `env -u PYTHONPATH`
  so ROS's PYTHONPATH does not leak in. No `conda init` in .bashrc. ROS keeps system Python 3.10.
- Supply is 5 V (servos read 5.1-5.2 V). The handoff said 7.4 V; the board silkscreen says DC 9-12.6 V.

## Troubleshooting seen today
- Port exists but every ping is silent -> check the 5 V supply first (USB only powers the board chip).
- `/dev/ttyACM0` disappears -> `usbipd attach --wsl --busid 1-2` again (about 5 times today).
- Waveshare jumpers: both on B = USB~SERVO (A = UART~SERVO). Board silkscreen, not memory.

## Calibration (lerobot-calibrate, 05/12 ~16:00) -> calibration/follower.json
Writes homing_offset (reg 31) and min/max limits (regs 9/11) into each servo's EEPROM; zero moves to mid-range.
| ID | joint | homing_offset | range_min | range_max |
|----|-------|---------------|-----------|-----------|
| 1 | shoulder_pan | -1914 | 693 | 3360 |
| 2 | shoulder_lift | -779 | 900 | 3266 |
| 3 | elbow_flex | -1879 | 856 | 3057 |
| 4 | wrist_flex | -693 | 1071 | 3222 |
| 5 | wrist_roll | -52 | 0 | 4095 (full turn) |
| 6 | gripper | +1958 | 2001 | 3447 |
- No joint touches 0/4095 any more except wrist_roll (full turn): only wrist_roll may still wrap.
- Homing offset is sign-magnitude (bit 11 = sign): -1914 reads as raw 3962 (= 2048 + 1914). Verified on the servos.
- Ranges are what the hand reached, not measured mechanical limits (M5). Use them with a margin in so101.yaml.
- Folded rest pose after calibration: pan 1979, lift 912, elbow 3053, wrist_flex 2140, roll 3041, gripper 2032.
- Bus speed: 200 sync reads of 6 servos in 0.35 s (~570 Hz, 1.7 ms each) -> 50 Hz is not a bottleneck.

## First move through the node (06/12, wrist_roll, via /so101/joint_commands, 5 ticks/cycle)
- Command 1.73 rad -> read 1.7257 (-2.8 ticks); command 1.53 -> read 1.5370 (+4.6 ticks).
- Together with move_one_joint.py (-2 / +1 ticks): the servo stops 1-5 ticks short of the goal in both
  directions (dead band). Use ~5 ticks (~0.44 deg) as the baseline for the repeatability test (M5).
- Other joints held position within +-1 tick while torque was on. Torque on/off via service: no jump.
- Gripper rests at ~2035 ticks, below its safe minimum (2051): a clamped command moves it ~16 ticks.

## Gripper on a block (12/12, servo 6, 5.1-5.2 V supply)
- Closing on the block: the jaws stop at about 2177-2199 ticks (~0.20-0.23 rad); empty they stop at 2058 (0.017 rad).
- Pushing at full strength: load pins at 500 and the supply sags to 4.8 V. After about 2 s the servo sets the
  overload bit (error byte 32; the LED blinks). Temperature stayed at 27 C. Sending a new position clears it.
  The datasheet (ST-3215-C047, 12 V variant) says: stalled above 80 % for 2 s -> overload protection, a new
  position command clears it; over-current 2 A for 2 s; under-voltage below 4 V; over-heat above 70 C.
  The datasheet has no register table; the status packet's error byte (scservo_sdk: voltage 1, angle 2, overheat 4,
  over-current 8, overload 32) tells which alarm fired.
- So a stalled gripper must not keep pushing: the driver holds the contact plus `gripper_squeeze_ticks` (20).
  Held for 57 s at 20 ticks: load 112 steady, no alarm. At 10 ticks: load 84, firm, but the block could turn.
- Single reads of voltage/temperature sometimes jump (one sample of 4.0 V or 38 C among hundreds): read noise, not confirmed.

## Repeatability with the block held (12/12, squeeze 20, 15 random goals per joint, full speed)
- Error = settled - goal, rad (mean / sd / min / max): pan 0.003 / 0.014 / -0.014 / 0.022; lift 0.006 / 0.011 / -0.015 / 0.022;
  elbow 0.069 / 0.045 / 0.013 / 0.113; wrist_flex 0.016 / 0.020 / -0.009 / 0.040; wrist_roll -0.001 / 0.008 / -0.013 / 0.012.
  Same as without the block and inside the tolerances, so they stay.
- The gripper did not move in any of the 75 moves (change 0.0000): the block stayed held.
- Servos read with the driver stopped after the series: alarm 0 on all six, 5.1-5.2 V; temperatures 25-31 C
  (elbow +3, gripper +1 over the start). The alarm is not visible during the moves, only after.
- The block is light; a heavier object needs this repeated.
