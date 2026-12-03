#!/usr/bin/python3
"""Evaluate the heading (yaw) pool tests recorded by `pool_test.py`.

Every yaw source is compared as a change from the start of the test, since each one has
its own reference heading:

- imu: the BNO08x's fused yaw (/vehicle/imu01 orientation)
- gyro: the BNO08x's calibrated gyro, rotated into the world frame and integrated. Over a
  few minutes this is a good measure of how far the vehicle actually turned, independent
  of the magnetometer
- imu-gyro: the part of the IMU's yaw change that the gyro can't explain, i.e., the
  heading error being pulled in by the magnetometer (plus a slow ramp from gyro bias)
- ardusub: the Navigator's heading (ATTITUDE over /uas1/mavlink_source), an independent
  compass in a different enclosure
- ekf: the robot_localization estimate (/vehicle/odometry/filtered)

See modules/autonomy_pi/docs/yaw_pool_tests.md for the test protocols.
"""

import json
import math
import struct
import sys
from argparse import ArgumentParser, Namespace
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

TOPIC_IMU = "/vehicle/imu01"
TOPIC_EKF = "/vehicle/odometry/filtered"
TOPIC_MAVLINK = "/uas1/mavlink_source"
TOPIC_MARKER = "/pool_test/marker"

TESTS = ("static", "thruster", "position", "rotation")

MSG_ATTITUDE = 30
MSG_SERVO_OUTPUT_RAW = 36
AUTOPILOT_COMPONENT = 1

THRUSTERS = 8
PWM_NEUTRAL = 1500
PWM_ACTIVE = 25  # us away from neutral before a thruster counts as active

# pass/check limits. the BNO08x datasheet specifies the rotation vector's heading accuracy
# as 2.0 deg static and 3.5 deg dynamic, and the game rotation vector's drift as 0.5 deg/min
STATIC_DRIFT_LIMIT = 0.5  # deg/min
STATIC_SPREAD_LIMIT = 2.0  # deg, peak-to-peak
THRUSTER_STEP_LIMIT = 2.0  # deg
POSITION_SPREAD_LIMIT = 4.0  # deg
CLOSURE_LIMIT = 3.0  # deg
HARMONIC_LIMIT = 2.0  # deg
EKF_TRACKING_LIMIT = 1.0  # deg

# windows (s) used to measure a quantity while the vehicle is still around an event
BASELINE_WINDOW = 5.0
SETTLE_TIME = 3.0
STILL_WINDOW = 3.0


# ---------------------------------------------------------------------------------------
# message decoding
# ---------------------------------------------------------------------------------------


def mavlink_payload(msg, size: int) -> bytes:
    raw = struct.pack(f"<{len(msg.payload64)}Q", *msg.payload64)[: msg.len]
    # MAVLink 2 trims trailing zero bytes from the payload, so pad back to the full size.
    # Extension fields can also make it longer than the base fields, so drop those.
    return raw.ljust(size, b"\x00")[:size]


def decode_attitude(msg) -> float | None:
    """Get the autopilot's yaw (rad, NED) from an ATTITUDE message."""
    if msg.msgid != MSG_ATTITUDE or msg.compid != AUTOPILOT_COMPONENT:
        return None
    # time_boot_ms, roll, pitch, yaw, rollspeed, pitchspeed, yawspeed
    return struct.unpack("<I6f", mavlink_payload(msg, 28))[3]


def decode_servo_outputs(msg) -> list[int] | None:
    """Get the PWM outputs (us) of servos 1-8 from a SERVO_OUTPUT_RAW message."""
    if msg.msgid != MSG_SERVO_OUTPUT_RAW or msg.compid != AUTOPILOT_COMPONENT:
        return None
    # time_usec, servo1-8, port (servo9-16 extensions follow, but aren't thrusters)
    fields = struct.unpack("<I8HB", mavlink_payload(msg, 21))
    if fields[9] != 0:
        return None
    return list(fields[1:9])


def quat_yaw(q: np.ndarray) -> np.ndarray:
    """Get the yaw (rad) of an (n, 4) array of x, y, z, w quaternions."""
    x, y, z, w = q.T
    return np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def world_yaw_rate(q: np.ndarray, omega: np.ndarray) -> np.ndarray:
    """Rotate body angular velocities into the world frame and keep the z component."""
    x, y, z, w = q.T
    r20 = 2.0 * (x * z - w * y)
    r21 = 2.0 * (y * z + w * x)
    r22 = 1.0 - 2.0 * (x * x + y * y)
    return r20 * omega[:, 0] + r21 * omega[:, 1] + r22 * omega[:, 2]


def unwrap_deg(angles_rad: np.ndarray) -> np.ndarray:
    return np.degrees(np.unwrap(angles_rad)) if len(angles_rad) else np.empty(0)


# ---------------------------------------------------------------------------------------
# recording
# ---------------------------------------------------------------------------------------


@dataclass
class Series:
    t: np.ndarray
    y: np.ndarray

    def __bool__(self) -> bool:
        return len(self.t) > 0

    def at(self, t):
        return np.interp(t, self.t, self.y)

    def window(self, t0: float, t1: float) -> "Series":
        keep = (self.t >= t0) & (self.t <= t1)
        return Series(self.t[keep], self.y[keep])

    def median(self, t0: float, t1: float) -> float:
        """Median over [t0, t1], falling back to interpolation if the window is empty."""
        if not self:
            return math.nan
        values = self.window(t0, t1).y
        return (
            float(np.median(values)) if len(values) else float(self.at(0.5 * (t0 + t1)))
        )


@dataclass
class Recording:
    path: Path
    test: str
    meta: dict
    imu: Series  # fused yaw (deg)
    gyro: Series  # integrated world-frame yaw rate (deg), sampled with the IMU
    ekf: Series  # deg
    ardusub: Series  # deg, sign-matched to the IMU
    ardusub_sign: float
    servo_t: np.ndarray
    servo: np.ndarray  # (n, THRUSTERS) PWM
    markers: list[tuple[float, str]]
    warnings: list[str] = field(default_factory=list)

    @property
    def residual(self) -> Series:
        return Series(self.imu.t, self.imu.y - self.gyro.y)

    @property
    def ardusub_residual(self) -> Series:
        if not self.ardusub or not self.gyro:
            return Series(np.empty(0), np.empty(0))
        return Series(self.ardusub.t, self.ardusub.y - self.gyro.at(self.ardusub.t))

    def marker_times(self, prefix: str) -> list[tuple[float, str]]:
        """Get (time, suffix) for every marker equal to or starting with `prefix:`."""
        found = []
        for t, text in self.markers:
            if text == prefix:
                found.append((t, ""))
            elif text.startswith(prefix + ":"):
                found.append((t, text[len(prefix) + 1 :]))
        return found

    def span(self) -> tuple[float, float]:
        starts, ends = self.marker_times("start"), self.marker_times("end")
        t0 = starts[0][0] if starts else float(self.imu.t[0])
        t1 = ends[-1][0] if ends else float(self.imu.t[-1])
        return t0, t1


def make_recording(
    path: Path,
    meta: dict,
    imu_t: np.ndarray,
    imu_q: np.ndarray,
    imu_omega: np.ndarray,
    ekf_t: np.ndarray,
    ekf_q: np.ndarray,
    attitude_t: np.ndarray,
    attitude_yaw: np.ndarray,
    servo_t: np.ndarray,
    servo: np.ndarray,
    markers: list[tuple[float, str]],
    test: str | None = None,
) -> Recording:
    """Build a Recording from raw arrays (times in s, quaternions as x, y, z, w)."""
    warnings = []
    if len(imu_t) < 2:
        raise ValueError(f"{path}: no IMU data on {TOPIC_IMU}")

    t0 = float(imu_t[0])
    imu_t = imu_t - t0

    rate = world_yaw_rate(imu_q, imu_omega)
    gyro = np.concatenate(
        ([0.0], np.cumsum(0.5 * (rate[1:] + rate[:-1]) * np.diff(imu_t)))
    )

    imu = Series(imu_t, unwrap_deg(quat_yaw(imu_q)))
    gyro = Series(imu_t, np.degrees(gyro))
    ekf = Series(ekf_t - t0, unwrap_deg(quat_yaw(ekf_q)) if len(ekf_t) else np.empty(0))

    if not len(ekf_t):
        warnings.append(f"no EKF data on {TOPIC_EKF}")
    if not len(attitude_t):
        warnings.append(
            "no ArduSub ATTITUDE messages, so there is no compass cross-check"
        )
    if not len(servo_t):
        warnings.append("no SERVO_OUTPUT_RAW messages, so thruster activity is unknown")

    # ArduSub reports NED yaw (clockwise positive), while the BNO08x's world frame is
    # z-up. rather than trusting that, fit the sign against the gyro when the vehicle
    # turned enough to tell
    ardusub_raw = Series(attitude_t - t0, unwrap_deg(np.asarray(attitude_yaw)))
    sign = -1.0
    if ardusub_raw and np.ptp(gyro.y) > 30.0:
        a = ardusub_raw.y - ardusub_raw.y[0]
        g = gyro.at(ardusub_raw.t) - gyro.at(ardusub_raw.t[0])
        sign = 1.0 if np.dot(a, g) > 0 else -1.0
    ardusub = Series(ardusub_raw.t, sign * ardusub_raw.y)

    markers = sorted((t - t0, text) for t, text in markers)
    test = test or meta.get("test") or infer_test(markers)
    if test not in TESTS:
        raise ValueError(
            f"{path}: unknown test type {test!r}; pass --test {{{','.join(TESTS)}}}"
        )

    servo = np.asarray(servo, dtype=float).reshape(-1, THRUSTERS)
    return Recording(
        path,
        test,
        meta,
        imu,
        gyro,
        ekf,
        ardusub,
        sign,
        servo_t - t0,
        servo,
        markers,
        warnings,
    )


def infer_test(markers: list[tuple[float, str]]) -> str | None:
    texts = [text for _, text in markers]
    if any(text.startswith("station:") for text in texts):
        return "position"
    if any(text.startswith("turn_start") for text in texts):
        return "rotation"
    if any(text.startswith("on:") for text in texts):
        return "thruster"
    return None


def load_recording(path: Path, test: str | None = None) -> Recording:
    # imported here so that the analysis can be used without a ROS installation
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    meta_file = path / "pool_test.json"
    meta = json.loads(meta_file.read_text()) if meta_file.exists() else {}

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path)),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    topics = [
        t for t in (TOPIC_IMU, TOPIC_EKF, TOPIC_MAVLINK, TOPIC_MARKER) if t in types
    ]
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    classes = {topic: get_message(types[topic]) for topic in topics}

    imu_t, imu_q, imu_omega, ekf_t, ekf_q = [], [], [], [], []
    attitude_t, attitude_yaw, servo_t, servo, markers = [], [], [], [], []

    while reader.has_next():
        topic, data, stamp = reader.read_next()
        t = stamp * 1e-9
        msg = deserialize_message(data, classes[topic])

        if topic == TOPIC_IMU:
            o, w = msg.orientation, msg.angular_velocity
            imu_t.append(t)
            imu_q.append((o.x, o.y, o.z, o.w))
            imu_omega.append((w.x, w.y, w.z))
        elif topic == TOPIC_EKF:
            o = msg.pose.pose.orientation
            ekf_t.append(t)
            ekf_q.append((o.x, o.y, o.z, o.w))
        elif topic == TOPIC_MAVLINK:
            if (yaw := decode_attitude(msg)) is not None:
                attitude_t.append(t)
                attitude_yaw.append(yaw)
            elif (pwm := decode_servo_outputs(msg)) is not None:
                servo_t.append(t)
                servo.append(pwm)
        elif topic == TOPIC_MARKER:
            markers.append((t, msg.data))

    return make_recording(
        path,
        meta,
        np.asarray(imu_t),
        np.asarray(imu_q).reshape(-1, 4),
        np.asarray(imu_omega).reshape(-1, 3),
        np.asarray(ekf_t),
        np.asarray(ekf_q).reshape(-1, 4),
        np.asarray(attitude_t),
        np.asarray(attitude_yaw),
        np.asarray(servo_t),
        np.asarray(servo),
        markers,
        test,
    )


# ---------------------------------------------------------------------------------------
# analysis
# ---------------------------------------------------------------------------------------


@dataclass
class Report:
    title: str
    lines: list[str] = field(default_factory=list)
    checks: list[tuple[str, bool, str]] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)
    metrics: dict = field(default_factory=dict)

    def check(self, name: str, ok: bool, detail: str) -> bool:
        self.checks.append((name, ok, detail))
        return ok

    def table(self, header: list[str], rows: list[list]) -> None:
        cells = [header] + [[fmt(value) for value in row] for row in rows]
        widths = [max(len(row[i]) for row in cells) for i in range(len(header))]
        for i, row in enumerate(cells):
            self.lines.append("  " + "  ".join(c.rjust(w) for c, w in zip(row, widths)))
            if i == 0:
                self.lines.append("  " + "  ".join("-" * w for w in widths))


def fmt(value) -> str:
    if isinstance(value, float):
        return "-" if math.isnan(value) else f"{value:+.2f}"
    return str(value)


def slope_per_min(series: Series) -> float:
    if len(series.t) < 2 or np.ptp(series.t) <= 0:
        return math.nan
    return float(np.polyfit(series.t, series.y, 1)[0] * 60.0)


def relative(series: Series, t0: float, t1: float) -> Series:
    """Get the window [t0, t1], relative to its value at t0."""
    window = series.window(t0, t1)
    return Series(window.t, window.y - series.at(t0)) if window else window


def active_channels(rec: Recording, t0: float, t1: float) -> list[int]:
    keep = (rec.servo_t >= t0) & (rec.servo_t <= t1)
    if not keep.any():
        return []
    deflection = np.abs(rec.servo[keep] - PWM_NEUTRAL).max(axis=0)
    return [i + 1 for i in np.flatnonzero(deflection > PWM_ACTIVE)]


def detect_thrust_segments(
    rec: Recording, t0: float, t1: float
) -> list[tuple[str, float, float]]:
    """Find periods of thruster activity when the test wasn't marked up."""
    keep = (rec.servo_t >= t0) & (rec.servo_t <= t1)
    t = rec.servo_t[keep]
    active = (np.abs(rec.servo[keep] - PWM_NEUTRAL) > PWM_ACTIVE).any(axis=1)

    segments, start = [], None
    for ti, on in zip(t, active):
        if on and start is None:
            start = ti
        elif not on and start is not None:
            if segments and start - segments[-1][1] < 1.0:
                start = segments.pop()[0]
            segments.append((start, ti))
            start = None

    labelled = []
    for on, off in segments:
        if off - on >= 2.0:
            channels = ",".join(str(c) for c in active_channels(rec, on, off))
            labelled.append((f"ch{channels}", on, off))
    return labelled


def common_checks(rec: Recording, report: Report, t0: float, t1: float) -> None:
    imu = relative(rec.imu, t0, t1)

    if rec.ekf:
        ekf = rec.ekf.window(t0, t1)
        error = (ekf.y - rec.ekf.at(t0)) - (rec.imu.at(ekf.t) - rec.imu.at(t0))
        worst = float(np.abs(error).max()) if len(error) else math.nan
        report.metrics["ekf_tracking_error_deg"] = worst
        report.check(
            "EKF follows IMU",
            worst <= EKF_TRACKING_LIMIT,
            f"max |EKF change - IMU change| = {worst:.2f} deg"
            + (
                ""
                if worst <= EKF_TRACKING_LIMIT
                else " (the EKF itself is adding error)"
            ),
        )

    if rec.ardusub:
        ardusub = relative(rec.ardusub, t0, t1)
        if len(ardusub.t) > 2:
            imu_at = rec.imu.at(ardusub.t) - rec.imu.at(t0)
            gap = float(np.abs(imu_at - ardusub.y).max())
            report.metrics["imu_vs_ardusub_max_gap_deg"] = gap
            report.lines.append(
                f"  IMU vs ArduSub: max disagreement {gap:.2f} deg over the test"
                f" (ArduSub sign {rec.ardusub_sign:+.0f})"
            )

    report.metrics["imu_peak_to_peak_deg"] = float(np.ptp(imu.y)) if imu else math.nan


def evaluate_static(rec: Recording) -> Report:
    report = Report("Static test (still, disarmed)")
    t0, t1 = rec.span()
    duration = t1 - t0

    slopes = {
        "imu": slope_per_min(relative(rec.imu, t0, t1)),
        "gyro": slope_per_min(relative(rec.gyro, t0, t1)),
        "ardusub": slope_per_min(relative(rec.ardusub, t0, t1))
        if rec.ardusub
        else math.nan,
        "ekf": slope_per_min(relative(rec.ekf, t0, t1)) if rec.ekf else math.nan,
    }
    imu = relative(rec.imu, t0, t1)
    spread = float(np.ptp(imu.y))
    final = {
        name: float(series.at(t1) - series.at(t0)) if series else math.nan
        for name, series in (
            ("imu", rec.imu),
            ("gyro", rec.gyro),
            ("ardusub", rec.ardusub),
            ("ekf", rec.ekf),
        )
    }

    report.lines.append(f"  duration {duration:.0f} s")
    report.table(
        ["source", "drift (deg/min)", "net change (deg)"],
        [[name, slopes[name], final[name]] for name in slopes],
    )
    report.metrics.update(
        duration_s=duration,
        drift_deg_per_min=slopes,
        net_change_deg=final,
        imu_spread_deg=spread,
    )

    report.check(
        "IMU yaw drift",
        abs(slopes["imu"]) <= STATIC_DRIFT_LIMIT,
        f"{slopes['imu']:+.2f} deg/min (limit {STATIC_DRIFT_LIMIT})",
    )
    report.check(
        "IMU yaw spread",
        spread <= STATIC_SPREAD_LIMIT,
        f"{spread:.2f} deg peak-to-peak (limit {STATIC_SPREAD_LIMIT})",
    )
    gyro_ok = report.check(
        "Gyro bias (heading drift if the magnetometer were removed)",
        abs(slopes["gyro"]) <= STATIC_DRIFT_LIMIT,
        f"{slopes['gyro']:+.2f} deg/min (limit {STATIC_DRIFT_LIMIT})",
    )

    if abs(slopes["imu"]) > STATIC_DRIFT_LIMIT:
        if (
            not math.isnan(slopes["ardusub"])
            and abs(slopes["ardusub"]) <= STATIC_DRIFT_LIMIT
        ):
            report.notes.append(
                "The BNO08x drifts while sitting still but the Navigator's compass doesn't:"
                " look for a cause local to the autonomy bottle, or the IMU still settling"
                " toward magnetic north after power-on or a large move."
            )
        else:
            report.notes.append(
                "Both compasses drift while still: likely a slowly changing magnetic"
                " environment, or the vehicle wasn't actually still (check the gyro column)."
            )
    if not gyro_ok:
        report.notes.append(
            "The calibrated gyro still has a noticeable bias. This is what a gyro-only"
            " heading (game rotation vector, the candidate change for Thursday) would drift"
            " at, and is a sign that dynamic gyro calibration may be mis-estimating the bias."
        )

    common_checks(rec, report, t0, t1)
    return report


def thrust_step(series: Series, t_on: float, t_off: float) -> tuple[float, float]:
    """Get the change in `series` during the second half of a thrust period, and after it.

    Both are relative to the baseline just before the thrust started.
    """
    if not series:
        return math.nan, math.nan
    base = series.median(t_on - BASELINE_WINDOW, t_on - 0.5)
    during = series.median(t_on + 0.5 * (t_off - t_on), t_off) - base
    after = series.median(t_off + SETTLE_TIME, t_off + SETTLE_TIME + BASELINE_WINDOW)
    return during, after - base


def evaluate_thruster(rec: Recording) -> Report:
    report = Report("Thruster interference test")
    t0, t1 = rec.span()

    ons = rec.marker_times("on")
    offs = rec.marker_times("off")
    if ons:
        segments = []
        for t_on, label in ons:
            t_off = next((t for t, name in offs if t > t_on and name == label), None)
            if t_off is not None:
                segments.append((label, t_on, t_off))
    else:
        segments = detect_thrust_segments(rec, t0, t1)
        report.lines.append(
            "  (no on/off markers, so thrust periods were detected from PWM)"
        )

    if not segments:
        report.check("Thrust periods found", False, "no thrust periods to evaluate")
        return report

    residual, ardusub_residual = rec.residual, rec.ardusub_residual
    rows, steps = [], []
    for label, t_on, t_off in segments:
        imu_step, imu_after = thrust_step(residual, t_on, t_off)
        ardusub_step, _ = thrust_step(ardusub_residual, t_on, t_off)
        turned = rec.gyro.at(t_off) - rec.gyro.at(t_on)
        channels = ",".join(str(c) for c in active_channels(rec, t_on, t_off)) or "-"

        rows.append([label, imu_step, imu_after, ardusub_step, turned, channels])
        steps.append(
            {
                "label": label,
                "imu_step_deg": imu_step,
                "imu_after_deg": imu_after,
                "ardusub_step_deg": ardusub_step,
                "gyro_turned_deg": turned,
                "channels": channels,
            }
        )

    report.lines.append(
        "  step = change in yaw error (yaw change minus gyro-measured turn) while thrusting"
    )
    report.table(
        [
            "input",
            "IMU step",
            "IMU after",
            "ArduSub step",
            "actually turned",
            "active ch",
        ],
        rows,
    )
    report.metrics["steps"] = steps

    worst = max(
        steps,
        key=lambda s: (
            abs(s["imu_step_deg"]) if not math.isnan(s["imu_step_deg"]) else 0
        ),
    )
    ok = report.check(
        "IMU yaw unaffected by thrust",
        abs(worst["imu_step_deg"]) <= THRUSTER_STEP_LIMIT,
        f"largest step {worst['imu_step_deg']:+.2f} deg on {worst['label']}"
        f" (limit {THRUSTER_STEP_LIMIT})",
    )
    if not ok:
        bad = [s for s in steps if abs(s["imu_step_deg"]) > THRUSTER_STEP_LIMIT]
        local = [s for s in bad if abs(s["ardusub_step_deg"]) <= THRUSTER_STEP_LIMIT]
        report.notes.append(
            "Yaw error appears while thrusting: thruster currents (or the moving magnets)"
            " are disturbing the magnetometer. This can't be calibrated out; the fixes are"
            " routing/twisting the high-current leads or moving the IMU away from them."
        )
        if local:
            names = ", ".join(s["label"] for s in local)
            report.notes.append(
                f"Only the BNO08x is disturbed for: {names}. Compare the active channels to"
                " find which thrusters' wiring passes closest to the autonomy bottle."
            )
        if any(abs(s["imu_after_deg"]) > THRUSTER_STEP_LIMIT for s in bad):
            report.notes.append(
                "The error doesn't fully recover after thrust stops, which points at the"
                " fusion being slow to reject a disturbance once it has absorbed it."
            )

    common_checks(rec, report, t0, t1)
    return report


def evaluate_position(rec: Recording) -> Report:
    report = Report("Position test (fixed heading, different spots)")
    t0, t1 = rec.span()

    stations = []
    ends = [t for t, _ in rec.marker_times("station_end")]
    for t_start, name in rec.marker_times("station"):
        t_end = next((t for t in ends if t > t_start), t_start + 10.0)
        stations.append((name, t_start, t_end))

    if len(stations) < 2:
        report.check(
            "Stations found", False, f"{len(stations)} station(s); need at least 2"
        )
        return report

    def value(series: Series, a: float, b: float) -> float:
        return series.median(a, b) if series else math.nan

    first = stations[0]
    reference = {
        "imu": value(rec.imu, first[1], first[2]),
        "gyro": value(rec.gyro, first[1], first[2]),
        "residual": value(rec.residual, first[1], first[2]),
        "ardusub": value(rec.ardusub, first[1], first[2]),
    }

    rows, results = [], []
    for name, a, b in stations:
        result = {
            "station": name,
            "imu_deg": value(rec.imu, a, b) - reference["imu"],
            "gyro_deg": value(rec.gyro, a, b) - reference["gyro"],
            "residual_deg": value(rec.residual, a, b) - reference["residual"],
            "ardusub_deg": value(rec.ardusub, a, b) - reference["ardusub"],
            "time_s": a - first[1],
        }
        results.append(result)
        rows.append(
            [
                name,
                f"{result['time_s']:.0f}",
                result["imu_deg"],
                result["gyro_deg"],
                result["residual_deg"],
                result["ardusub_deg"],
            ]
        )

    report.lines.append("  every value is the change from the first station")
    report.table(["station", "t (s)", "IMU", "gyro", "IMU-gyro", "ArduSub"], rows)

    imu_spread = float(np.ptp([r["imu_deg"] for r in results]))
    residual_spread = float(np.ptp([r["residual_deg"] for r in results]))
    report.metrics.update(stations=results, imu_spread_deg=imu_spread)
    report.metrics["residual_spread_deg"] = residual_spread

    ok = report.check(
        "IMU heading consistent across the pool",
        imu_spread <= POSITION_SPREAD_LIMIT,
        f"{imu_spread:.2f} deg spread, {residual_spread:.2f} deg after removing gyro-measured"
        f" turns (limit {POSITION_SPREAD_LIMIT})",
    )

    # a station visited twice shows how repeatable the error is at one spot
    by_name: dict[str, list[dict]] = {}
    for result in results:
        by_name.setdefault(result["station"], []).append(result)
    for name, visits in by_name.items():
        if len(visits) > 1:
            change = visits[-1]["imu_deg"] - visits[0]["imu_deg"]
            report.lines.append(
                f"  revisit {name}: IMU changed {change:+.2f} deg over"
                f" {visits[-1]['time_s'] - visits[0]['time_s']:.0f} s at the same spot"
            )
            report.metrics.setdefault("revisits", {})[name] = change

    if not ok:
        ardusub_spread = np.ptp([r["ardusub_deg"] for r in results])
        if not math.isnan(ardusub_spread) and ardusub_spread > POSITION_SPREAD_LIMIT:
            report.notes.append(
                "Both compasses change with position: the pool's magnetic field is distorted"
                " (rebar, ladders, lights). Expect the same near harbor pilings, docks, and"
                " hulls. A magnetometer-free heading would avoid this."
            )
        else:
            report.notes.append(
                "Only the BNO08x changes with position. Check its calibration (rotation test)"
                " and whether the vehicle was really held at the same heading (gyro column)."
            )

    common_checks(rec, report, t0, t1)
    return report


def fit_harmonics(rec: Recording, t0: float, t1: float) -> dict | None:
    """Fit the yaw error over a turn as a function of heading.

    An error that repeats once per turn comes from a vehicle-fixed (hard-iron) field the
    calibration missed, and twice per turn from soft-iron distortion. Distortion fixed to
    the world (e.g., the pool) only produces a constant offset.
    """
    imu = rec.imu.window(t0, t1)
    if len(imu.t) < 20 or np.ptp(imu.y) < 330.0:
        return None

    psi = np.radians(imu.y)
    error = rec.residual.at(imu.t)
    design = np.column_stack(
        [
            np.ones_like(psi),
            imu.t - t0,  # gyro bias and scale-factor error
            np.cos(psi),
            np.sin(psi),
            np.cos(2 * psi),
            np.sin(2 * psi),
        ]
    )
    coeffs, *_ = np.linalg.lstsq(design, error, rcond=None)
    fit_error = error - design @ coeffs
    return {
        "once_per_turn_deg": float(math.hypot(coeffs[2], coeffs[3])),
        "twice_per_turn_deg": float(math.hypot(coeffs[4], coeffs[5])),
        "fit_rms_deg": float(np.sqrt(np.mean(fit_error**2))),
    }


def evaluate_rotation(rec: Recording) -> Report:
    report = Report("Rotation test (full turns back to a reference heading)")
    t0, t1 = rec.span()

    ends = [t for t, _ in rec.marker_times("turn_end")]
    turns = []
    for t_start, label in rec.marker_times("turn_start"):
        t_end = next((t for t in ends if t > t_start), None)
        if t_end is not None:
            turns.append((label or "turn", t_start, t_end))

    if not turns:
        report.check("Turns found", False, "no turn_start/turn_end markers")
        return report

    def change(series: Series, a: float, b: float) -> float:
        if not series:
            return math.nan
        return series.median(b, b + STILL_WINDOW) - series.median(a - STILL_WINDOW, a)

    rows, results = [], []
    for label, a, b in turns:
        gyro = change(rec.gyro, a, b)
        n = round(gyro / 360.0)
        result = {
            "turn": label,
            "turns": n,
            "imu_closure_deg": change(rec.imu, a, b) - 360.0 * n,
            "gyro_closure_deg": gyro - 360.0 * n,
            "ardusub_closure_deg": change(rec.ardusub, a, b) - 360.0 * n,
            "harmonics": fit_harmonics(rec, a, b),
        }
        results.append(result)
        harmonics = result["harmonics"] or {}
        rows.append(
            [
                label,
                n,
                result["imu_closure_deg"],
                result["gyro_closure_deg"],
                result["ardusub_closure_deg"],
                harmonics.get("once_per_turn_deg", math.nan),
                harmonics.get("twice_per_turn_deg", math.nan),
            ]
        )

    report.lines.append(
        "  closure = heading error after returning to the reference; 1x/2x = yaw error"
        " amplitude repeating once/twice per turn"
    )
    report.table(
        ["turn", "n", "IMU closure", "gyro closure", "ArduSub closure", "1x", "2x"],
        rows,
    )
    report.metrics["turns"] = results

    if any(r["turns"] == 0 for r in results):
        report.check(
            "Full turns detected",
            False,
            "a turn rotated less than 180 deg according to the gyro",
        )

    worst = max(abs(r["imu_closure_deg"]) for r in results)
    report.check(
        "IMU returns to the reference heading",
        worst <= CLOSURE_LIMIT,
        f"worst closure {worst:.2f} deg (limit {CLOSURE_LIMIT})",
    )

    fits = [r["harmonics"] for r in results if r["harmonics"]]
    if fits:
        once = max(f["once_per_turn_deg"] for f in fits)
        twice = max(f["twice_per_turn_deg"] for f in fits)
        ok = report.check(
            "No heading-dependent error (calibration)",
            once <= HARMONIC_LIMIT and twice <= HARMONIC_LIMIT,
            f"once-per-turn {once:.2f} deg, twice-per-turn {twice:.2f} deg"
            f" (limit {HARMONIC_LIMIT})",
        )
        if not ok:
            report.notes.append(
                "The yaw error depends on heading, which comes from a vehicle-fixed field"
                " the calibration doesn't match (e.g., the calibration was done with a"
                " different battery, bottle, or payload configuration). Recalibrate with the"
                " vehicle exactly as it dives, away from steel."
            )
    else:
        report.lines.append(
            "  (turns too small or too sparse to fit heading-dependent error; need >330 deg)"
        )

    gyro_worst = max(abs(r["gyro_closure_deg"]) for r in results)
    if gyro_worst > CLOSURE_LIMIT:
        report.notes.append(
            f"The integrated gyro misses by {gyro_worst:.1f} deg per turn: either the turn"
            " didn't end at the reference heading, or the gyro has a bias/scale error"
            " (relevant to a gyro-only heading)."
        )

    common_checks(rec, report, t0, t1)
    return report


EVALUATORS = {
    "static": evaluate_static,
    "thruster": evaluate_thruster,
    "position": evaluate_position,
    "rotation": evaluate_rotation,
}


# ---------------------------------------------------------------------------------------
# output
# ---------------------------------------------------------------------------------------


def paint(text: str, code: int) -> str:
    return f"\x1b[{code}m{text}\x1b[0m" if sys.stdout.isatty() else text


def print_report(rec: Recording, report: Report) -> None:
    print()
    print(paint(f"{report.title} — {rec.path}", 1))
    mode = rec.meta.get("imu_mode")
    if mode:
        print(f"  IMU mode: {mode}")
    if rec.meta.get("notes"):
        print(f"  notes: {rec.meta['notes']}")
    for warning in rec.warnings:
        print(paint(f"  warning: {warning}", 33))
    for line in report.lines:
        print(line)
    print()
    for name, ok, detail in report.checks:
        status = paint("  OK  ", 32) if ok else paint("CHECK ", 31)
        print(f"  [{status}] {name}: {detail}")
    for note in report.notes:
        print(f"  -> {note}")


def plot(rec: Recording, report: Report, output: Path) -> Path | None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("  (matplotlib is not installed, so no plot was saved)")
        return None

    t0, t1 = rec.span()
    pad = 5.0
    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)

    ax = axes[0]
    for name, series in (
        ("IMU", rec.imu),
        ("gyro (integrated)", rec.gyro),
        ("ArduSub", rec.ardusub),
        ("EKF", rec.ekf),
    ):
        if series:
            window = series.window(t0 - pad, t1 + pad)
            ax.plot(window.t, window.y - series.at(t0), label=name)
    ax.set_ylabel("yaw change (deg)")
    ax.legend(loc="best")

    ax = axes[1]
    for name, series in (
        ("IMU - gyro", rec.residual),
        ("ArduSub - gyro", rec.ardusub_residual),
    ):
        if series:
            window = series.window(t0 - pad, t1 + pad)
            ax.plot(window.t, window.y - series.at(t0), label=name)
    ax.set_ylabel("yaw error (deg)")
    ax.legend(loc="best")

    ax = axes[2]
    keep = (rec.servo_t >= t0 - pad) & (rec.servo_t <= t1 + pad)
    for i in range(THRUSTERS):
        if keep.any():
            ax.plot(
                rec.servo_t[keep], rec.servo[keep, i] - PWM_NEUTRAL, label=f"ch{i + 1}"
            )
    ax.set_ylabel("PWM - 1500 (us)")
    ax.set_xlabel("time (s)")
    if keep.any():
        ax.legend(loc="best", ncol=4, fontsize="small")

    for ax in axes:
        for t, _ in rec.markers:
            ax.axvline(t, color="0.6", linestyle=":", linewidth=0.8)
        ax.grid(alpha=0.3)
    for t, text in rec.markers:
        axes[0].annotate(
            text,
            (t, 1.0),
            xycoords=("data", "axes fraction"),
            rotation=90,
            fontsize=7,
            va="top",
            ha="right",
            color="0.4",
        )

    fig.suptitle(f"{report.title}\n{rec.path.name}")
    fig.tight_layout()
    fig.savefig(output, dpi=120)
    plt.close(fig)
    return output


def to_json(value):
    if isinstance(value, float) and math.isnan(value):
        return None
    if isinstance(value, dict):
        return {k: to_json(v) for k, v in value.items()}
    if isinstance(value, list | tuple):
        return [to_json(v) for v in value]
    if isinstance(value, np.generic):
        return to_json(value.item())
    return value


def evaluate(rec: Recording, make_plot: bool = False) -> Report:
    report = EVALUATORS[rec.test](rec)
    print_report(rec, report)

    summary = {
        "test": rec.test,
        "meta": rec.meta,
        "warnings": rec.warnings,
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in report.checks],
        "notes": report.notes,
        "metrics": report.metrics,
    }
    if rec.path.is_dir():
        summary_file = rec.path / "pool_test_summary.json"
        summary_file.write_text(json.dumps(to_json(summary), indent=2) + "\n")
        print(f"\n  summary: {summary_file}")
        if make_plot and (image := plot(rec, report, rec.path / "pool_test.png")):
            print(f"  plot:    {image}")
    return report


def parse_args(argv: list[str] | None = None) -> Namespace:
    parser = ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("bags", nargs="+", type=Path, help="pool test bag directories")
    parser.add_argument(
        "--test", choices=TESTS, help="test type, if the bag has no pool_test.json"
    )
    parser.add_argument(
        "--plot", action="store_true", help="save pool_test.png in each bag"
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    failed = 0
    for bag in args.bags:
        try:
            rec = load_recording(bag.expanduser(), args.test)
        except (ValueError, RuntimeError) as e:
            print(paint(f"\n{bag}: {e}", 31))
            failed += 1
            continue
        report = evaluate(rec, args.plot)
        failed += not all(ok for _, ok, _ in report.checks)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
