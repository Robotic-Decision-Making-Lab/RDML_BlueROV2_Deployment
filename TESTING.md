# Testing

## Heading (yaw) pool tests

The pool test scripts (`pool_test.py` and `evaluate_pool_test.py` in
[`modules/autonomy_pi/scripts`](modules/autonomy_pi/scripts)) record and evaluate a set of
tests that narrow down why the yaw estimate drifts. The full protocol and how to read the
results are in [`modules/autonomy_pi/docs/yaw_pool_tests.md`](modules/autonomy_pi/docs/yaw_pool_tests.md).

The analysis has only been checked against synthetic data, so do a dry run on the
`autonomy_pi` before heading to the pool.

### Quick dry run

Run this on the `autonomy_pi` to check that the pool test scripts work end to end:

```bash
sudo apt-get install -y python3-numpy python3-matplotlib
cd ~/RDML_BlueROV2_Deployment/modules/autonomy_pi/scripts
./pool_test.py static --duration 30 --plot
```

The steps below cover the same check in more detail, plus the pool session itself. All of
the commands are run from `~/RDML_BlueROV2_Deployment/modules/autonomy_pi/scripts`.

### 1. Install the dependencies

```bash
sudo apt-get install -y python3-numpy python3-matplotlib
```

matplotlib is only used for the optional `--plot` output.

### 2. Check the MAVLink stream

The thruster test and the compass cross-check need ArduSub's `ATTITUDE` (ID 30) and
`SERVO_OUTPUT_RAW` (ID 36) messages on `/uas1/mavlink_source`. With MAVROS running on the
`bluerov_pi`, each of these should print a count above zero:

```bash
timeout 5 ros2 topic echo /uas1/mavlink_source --field msgid | grep -cx 30  # ATTITUDE
timeout 5 ros2 topic echo /uas1/mavlink_source --field msgid | grep -cx 36  # SERVO_OUTPUT_RAW
```

If either one is missing, raise its stream rate in BlueOS (the `SR*` parameters for the
MAVLink port feeding the router).

### 3. Dry run on deck

With the core and estimation services running and the vehicle sitting still:

```bash
./pool_test.py static --duration 30 --plot --notes "dry run"
```

Check that:

- [ ] the live readout shows IMU, gyro, ArduSub, and EKF values (no `-` or `[NO IMU]`)
- [ ] recording starts (otherwise, see the `.record.log` file next to the bag)
- [ ] the evaluation prints a report without `no EKF data`, `no ArduSub ATTITUDE`, or
      `no SERVO_OUTPUT_RAW` warnings
- [ ] the bag folder in `~/pool_tests/<date>/` contains `pool_test.json`,
      `pool_test_summary.json`, and `pool_test.png`
- [ ] `ros2 bag info <bag folder>` shows messages on `/vehicle/imu01`,
      `/vehicle/odometry/filtered`, `/uas1/mavlink_source`, and `/pool_test/marker`

A short static run on deck may fail the drift check while the IMU settles. That's fine;
the dry run is only to confirm that the tools work end to end.

### 4. At the pool

Run the tests in this order (about 30-40 min in total). The
[protocol](modules/autonomy_pi/docs/yaw_pool_tests.md#running) has the details for each one.

```bash
./pool_test.py static --notes "deep end, on bottom"   # 5 min, disarmed, nobody touching
./pool_test.py thruster                               # ~4 min, armed, held in place
./pool_test.py position                               # ~10 min, 4-6 stations, same heading
./pool_test.py rotation                               # ~3 min, one turn each way
```

Add `--plot` to any run to save a plot, and use `--notes` to record where and how it was
run. To re-evaluate everything afterwards:

```bash
./evaluate_pool_test.py ~/pool_tests/<date>/* --plot
```

### 5. Follow-up (Thursday, 2026-12-03)

Depending on the results, try a magnetometer-free heading (`SH2_GAME_ROTATION_VECTOR`) and
turn off dynamic gyro calibration during dives, then rerun the same tests with
`--imu-mode game_rotation_vector` to compare. See the
[planned follow-up](modules/autonomy_pi/docs/yaw_pool_tests.md#planned-follow-up-thursday-2026-12-03-not-implemented-yet).
