# Heading (yaw) pool tests

These tests narrow down why the yaw estimate drifts. The EKF has no heading source other
than the BNO08x, so EKF yaw follows the IMU's fused yaw, which comes from the BNO08x's
magnetometer-corrected rotation vector (`SH2_ROTATION_VECTOR`). Each test separates one
possible cause:

| Test       | Question                                         | Points at                          |
| ---------- | ------------------------------------------------ | ---------------------------------- |
| `static`   | Does heading drift with nothing moving?          | gyro bias, settling, local field   |
| `thruster` | Does heading change when the thrusters run?      | motor current / magnet interference |
| `position` | Does heading change with location in the pool?   | environment (rebar, ladders)       |
| `rotation` | Does heading come back after a full turn?        | magnetometer calibration           |

Every test also checks the IMU against the Navigator's compass (ArduSub `ATTITUDE`), which
sits in a different enclosure, and that the EKF follows the IMU.

## Setup

The scripts are temporary and aren't installed. Run them from the scripts directory on
the `autonomy_pi`:

```bash
sudo apt-get install -y python3-numpy python3-matplotlib
cd ~/RDML_BlueROV2_Deployment/modules/autonomy_pi/scripts
```

The core and estimation services need to be running (`/vehicle/imu01`,
`/vehicle/odometry/filtered`, and `/uas1/mavlink_source` from MAVROS on the `bluerov_pi`).

## Running

Each run records a bag to `~/pool_tests/<date>/<time>_<test>/`, walks you through the
protocol with a live readout, and evaluates the bag when it finishes. The readout shows
each source's yaw change since the start of the test:

```text
IMU  +1.2  gyro  +0.3  IMU-gyro  +0.9  ArduSub  +0.4  EKF  +1.2 deg
```

`IMU-gyro` is the part of the heading change the gyro can't explain. If it grows while
the vehicle isn't turning, the magnetometer is pulling the heading.

Common options: `--notes "..."` (saved with the bag), `--plot` (saves `pool_test.png`),
`--no-eval`, `--output DIR`, and `--imu-mode` (a label for the Teensy's fusion mode,
`rotation_vector` by default, so results can be compared after firmware changes).

Suggested order (about 30-40 min in total):

1. **Static** (5 min): vehicle resting on the bottom, disarmed, nobody touching it.

   ```bash
   ./pool_test.py static --notes "deep end, on bottom"
   ```

2. **Thruster** (~4 min): vehicle armed and held in place by a handler, or pinned to the
   bottom. The pilot follows the APPLY / RELEASE callouts (10 s on, 15 s neutral).

   ```bash
   ./pool_test.py thruster
   # or per thruster, using the BlueOS/QGC motor test for each callout
   ./pool_test.py thruster --steps motor1 motor2 motor3 motor4 motor5 motor6 motor7 motor8
   ```

3. **Position** (~10 min): pick a reference heading (lane line or wall) and line the
   vehicle up with it at 4-6 stations: center, near each wall, near the ladders/lights,
   and a couple of depths. Finish at the first station with the same name.

   ```bash
   ./pool_test.py position
   ```

4. **Rotation** (~3 min): line up with the reference, turn one full turn clockwise at a
   steady rate (10-30 s per turn), line back up, then repeat counterclockwise. Do this in
   open water away from the walls.

   ```bash
   ./pool_test.py rotation
   ```

To re-evaluate bags later (e.g., on a laptop with ROS 2, MAVROS messages, and numpy):

```bash
./evaluate_pool_test.py ~/pool_tests/2026-12-02/* --plot
```

Results are also saved to `pool_test_summary.json` in each bag directory.

## Reading the results

- **Static**: IMU drift over 0.5 deg/min while still is a problem. The `gyro` row is the
  calibrated gyro's leftover bias. That's roughly how fast a gyro-only heading would drift
  (see the follow-up below).
- **Thruster**: `IMU step` is the yaw error that appears during each input, after removing
  real rotation measured by the gyro. Steps over 2 deg mean thruster currents disturb the
  magnetometer. Software calibration can't fix this; the fix is routing/twisting the
  high-current leads or moving the IMU away from them. `active ch` shows which thrusters
  were running. If ArduSub doesn't step while the IMU does, the problem is local to the
  autonomy bottle.
- **Position**: spread over 4 deg across stations at the same physical heading means a
  distorted field. If ArduSub shows the same pattern, it's the pool, not the vehicle. Expect
  the same near harbor pilings, docks, and hulls.
- **Rotation**: closure is the heading error after returning to the reference. `1x`/`2x`
  is the yaw error that repeats once/twice per turn. That comes from a vehicle-fixed field
  the calibration doesn't match (hard-/soft-iron), so recalibrate with the vehicle exactly
  as it dives. Distortion fixed to the pool shows up as a constant offset, not as `1x`/`2x`.
- **EKF follows IMU** (every test): if this fails, the EKF itself is adding error.

## Planned follow-up: Thursday, 2026-12-03 (not implemented yet)

Depending on the results, test a magnetometer-free heading:

- Switch the Teensy's orientation report from `SH2_ROTATION_VECTOR` to
  `SH2_GAME_ROTATION_VECTOR` (`modules/teensy/lib/bno085/bno085.cpp`, `set_reports()` and
  `read()`). The datasheet specifies 0.5 deg/min heading drift, without magnetic jumps.
- Consider disabling dynamic gyro calibration during dives (`CAL_MASK_DEFAULT` is currently
  `SH2_CAL_GYRO`). The datasheet (section 3.1.3) warns that slow rotations about vertical
  can mis-calibrate the gyro bias when there's no hand tremor, which matches a hovering ROV.
  Let the vehicle sit still on deck first so the bias converges.
- Rerun the same tests with `--imu-mode game_rotation_vector` and compare the summaries.
  The static test's `gyro` drift rate predicts how this mode will behave.
- Ideally make the mode selectable rather than hard-coded, since open water in the harbor
  may still favor the magnetometer-corrected heading.
