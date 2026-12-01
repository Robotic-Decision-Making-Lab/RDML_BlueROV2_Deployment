#!/usr/bin/python3
"""Run a heading (yaw) pool test, record it to a rosbag, and evaluate it.

Each test walks the operator through its protocol and publishes markers on
/pool_test/marker so that the evaluation knows what happened when. See
modules/autonomy_pi/docs/yaw_pool_tests.md for the full procedure.
"""

import json
import math
import os
import select
import signal
import socket
import subprocess
import sys
import threading
import time
from argparse import ArgumentParser, Namespace
from datetime import datetime
from pathlib import Path
from typing import Self

import evaluate_pool_test as evaluation
import numpy as np
import rclpy
from mavros_msgs.msg import Mavlink
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import String

RECORDED_TOPICS = [
    evaluation.TOPIC_IMU,
    evaluation.TOPIC_EKF,
    evaluation.TOPIC_MAVLINK,
    evaluation.TOPIC_MARKER,
    "/teensy_driver/calibration_status",
    "/mavros/rc/override",
    "/vehicle/depth",
]

THRUSTER_STEPS = [
    "forward",
    "reverse",
    "strafe_left",
    "strafe_right",
    "descend",
    "ascend",
    "yaw_left",
    "yaw_right",
]


class Unwrapper:
    """Track an angle (rad) as a continuous value in degrees."""

    def __init__(self) -> None:
        self.last: float | None = None
        self.value = math.nan

    def __call__(self, angle: float) -> float:
        if self.last is None:
            self.value = math.degrees(angle)
        else:
            delta = math.remainder(angle - self.last, math.tau)
            self.value += math.degrees(delta)
        self.last = angle
        return self.value


class PoolTest(Node):
    """Live yaw readout and marker publisher for the pool tests."""

    def __init__(self) -> None:
        super().__init__(f"pool_test_{os.getpid()}")

        self.imu_yaw = Unwrapper()
        self.ekf_yaw = Unwrapper()
        self.ardusub_yaw = Unwrapper()
        self.gyro = 0.0
        self.last_imu_time: float | None = None
        self.last_imu_wall = -math.inf
        self.last_ardusub_wall = -math.inf
        self.reference: dict[str, float] = {}
        self.markers: list[tuple[str, str]] = []

        self.marker_pub = self.create_publisher(String, evaluation.TOPIC_MARKER, 10)

        qos = qos_profile_sensor_data
        self.create_subscription(Imu, evaluation.TOPIC_IMU, self.on_imu, qos)
        self.create_subscription(Odometry, evaluation.TOPIC_EKF, self.on_odometry, qos)
        self.create_subscription(
            Mavlink, evaluation.TOPIC_MAVLINK, self.on_mavlink, qos
        )

    def on_imu(self, msg: Imu) -> None:
        o, w = msg.orientation, msg.angular_velocity
        q = np.array([[o.x, o.y, o.z, o.w]])
        self.imu_yaw(float(evaluation.quat_yaw(q)[0]))

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        rate = evaluation.world_yaw_rate(q, np.array([[w.x, w.y, w.z]]))[0]
        if self.last_imu_time is not None and 0.0 < t - self.last_imu_time < 0.5:
            self.gyro += math.degrees(rate) * (t - self.last_imu_time)
        self.last_imu_time = t
        self.last_imu_wall = time.monotonic()

    def on_odometry(self, msg: Odometry) -> None:
        o = msg.pose.pose.orientation
        self.ekf_yaw(float(evaluation.quat_yaw(np.array([[o.x, o.y, o.z, o.w]]))[0]))

    def on_mavlink(self, msg: Mavlink) -> None:
        yaw = evaluation.decode_attitude(msg)
        if yaw is not None:
            # NED -> z-up, matching the IMU (the evaluation double-checks this sign)
            self.ardusub_yaw(-yaw)
            self.last_ardusub_wall = time.monotonic()

    def readings(self) -> dict[str, float]:
        return {
            "imu": self.imu_yaw.value,
            "gyro": self.gyro,
            "ardusub": self.ardusub_yaw.value,
            "ekf": self.ekf_yaw.value,
        }

    def zero(self) -> None:
        self.reference = self.readings()

    def live(self) -> str:
        now = self.readings()
        delta = {k: now[k] - self.reference.get(k, now[k]) for k in now}
        parts = [
            f"IMU {delta['imu']:+6.1f}",
            f"gyro {delta['gyro']:+6.1f}",
            f"IMU-gyro {delta['imu'] - delta['gyro']:+5.1f}",
            f"ArduSub {delta['ardusub']:+6.1f}",
            f"EKF {delta['ekf']:+6.1f}",
        ]
        line = "  ".join(p.replace("nan", " - ") for p in parts) + " deg"
        if time.monotonic() - self.last_imu_wall > 1.0:
            line += "  \x1b[31m[NO IMU]\x1b[0m"
        return line

    def mark(self, text: str) -> None:
        self.marker_pub.publish(String(data=text))
        self.markers.append((datetime.now().isoformat(timespec="milliseconds"), text))


class Recorder:
    """Run `ros2 bag record` in the background for the duration of a test."""

    def __init__(self, path: Path, topics: list[str]) -> None:
        self.path = path
        self.topics = topics
        self.log = path.with_name(path.name + ".record.log")
        self.process: subprocess.Popen | None = None

    def __enter__(self) -> Self:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.log.open("w") as log:
            # start a new session so that Ctrl+C reaches only this script, which then
            # finishes the bag cleanly
            self.process = subprocess.Popen(
                [
                    "ros2",
                    "bag",
                    "record",
                    "--output",
                    str(self.path),
                    "--topics",
                    *self.topics,
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        return self

    def running(self) -> bool:
        return self.process is not None and self.process.poll() is None

    def __exit__(self, *_) -> None:
        if not self.running():
            return
        self.process.send_signal(signal.SIGINT)
        try:
            self.process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            self.process.kill()
            print(f"\nThe recorder didn't stop cleanly; see {self.log}")


def wait(
    node: PoolTest, message: str, seconds: float | None = None, enter: bool = True
) -> bool:
    """Show the live readout until ENTER (if allowed) or the timeout. True on ENTER."""
    deadline = None if seconds is None else time.monotonic() + seconds
    while True:
        status = message
        if deadline is not None:
            status += f" [{max(deadline - time.monotonic(), 0.0):4.0f} s]"
        print(f"\r{status}  |  {node.live()}\x1b[K", end="", flush=True)

        if deadline is not None and time.monotonic() >= deadline:
            print()
            return False
        ready, _, _ = select.select([sys.stdin], [], [], 0.2)
        if ready:
            # read the raw descriptor so that nothing is left buffered behind select()
            os.read(sys.stdin.fileno(), 4096)
            if enter:
                return True


def press_enter(node: PoolTest, message: str) -> None:
    wait(node, f"{message} (ENTER)")


def callout(node: PoolTest, message: str, seconds: float) -> None:
    """Timed step that the operator can't skip, with a bell to get their attention."""
    print("\a", end="")
    wait(node, f"\x1b[1m{message}\x1b[0m", seconds, enter=False)


def wait_for_data(node: PoolTest, timeout: float = 10.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if time.monotonic() - node.last_imu_wall < 1.0:
            if time.monotonic() - node.last_ardusub_wall > 1.0:
                print(
                    "Warning: no ArduSub ATTITUDE messages on /uas1/mavlink_source, so there"
                    " won't be a compass cross-check."
                )
            return True
        time.sleep(0.2)
    return False


def wait_for_recorder(
    node: PoolTest, recorder: Recorder, timeout: float = 20.0
) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and recorder.running():
        if node.marker_pub.get_subscription_count() > 0:
            # give the recorder a moment to subscribe to the remaining topics
            time.sleep(1.0)
            return True
        time.sleep(0.2)
    return False


def instructions(*lines: str) -> None:
    print()
    for line in lines:
        print(f"  {line}")
    print()


# ---------------------------------------------------------------------------------------
# protocols
# ---------------------------------------------------------------------------------------


def run_static(node: PoolTest, args: Namespace) -> None:
    instructions(
        "STATIC TEST: does heading drift with nothing moving?",
        "1. Vehicle resting on the pool bottom (or held still), DISARMED.",
        "2. Nobody touching it, tether slack, nobody walking past with metal.",
        f"3. Recording lasts {args.duration:.0f} s; press ENTER to end early.",
    )
    press_enter(node, "Ready to start")
    node.zero()
    node.mark("start")
    wait(node, "Recording, keep still", args.duration)
    node.mark("end")


def run_thruster(node: PoolTest, args: Namespace) -> None:
    instructions(
        "THRUSTER TEST: does heading change when the thrusters run?",
        "1. Vehicle ARMED, held in place by a handler or pinned to the bottom.",
        "2. The pilot follows the callouts: apply the input when it says APPLY, and return",
        "   to neutral when it says RELEASE. Keep the vehicle's heading as steady as possible.",
        f"3. Inputs: {', '.join(args.steps)}",
        f"   ({args.on:.0f} s on, {args.rest:.0f} s neutral between, ~"
        f"{len(args.steps) * (args.on + args.rest + 3) / 60:.0f} min total)",
    )
    press_enter(node, "Ready to start")
    node.zero()
    node.mark("start")
    callout(node, "NEUTRAL (baseline)", args.rest)
    for step in args.steps:
        callout(node, f"get ready: {step}", 3.0)
        node.mark(f"on:{step}")
        callout(node, f"APPLY {step.upper()}", args.on)
        node.mark(f"off:{step}")
        callout(node, "RELEASE (neutral)", args.rest)
    node.mark("end")


def run_position(node: PoolTest, args: Namespace) -> None:
    instructions(
        "POSITION TEST: does heading change with location in the pool?",
        "1. Pick a reference heading you can line up against (lane line, wall).",
        "2. Move the vehicle between stations (e.g., deep-center, shallow-center,",
        "   near-ladder, near-wall, different depths), lining it up with the reference",
        "   at each one. The thrusters can be disarmed.",
        "3. Finish back at the first station, with the same name, to check repeatability.",
        "4. Leave the station name blank to finish.",
    )
    started = False
    while True:
        print("\r\x1b[K", end="")
        name = input("Station name (blank to finish): ").strip().replace(" ", "_")
        if not name:
            break
        press_enter(node, f"Line up {name} with the reference heading and hold still")
        if not started:
            node.zero()
            node.mark("start")
            started = True
        node.mark(f"station:{name}")
        wait(node, f"Sampling {name}, hold still", args.hold, enter=False)
        node.mark("station_end")
        print("\a", end="")
    if started:
        node.mark("end")


def run_rotation(node: PoolTest, args: Namespace) -> None:
    instructions(
        "ROTATION TEST: does heading come back after a full turn?",
        "1. Pick a reference heading you can line up against precisely (lane line, wall).",
        f"2. For each direction ({', '.join(args.directions)}): line up, hold still, turn"
        f" {args.turns} full turn(s),",
        "   line back up with the reference, hold still, and press ENTER.",
        "3. Turn at a steady rate, roughly 10-30 s per turn. Keep the vehicle level and in",
        "   one spot; by hand or by the pilot is fine.",
    )
    node.zero()
    node.mark("start")
    for direction in args.directions:
        press_enter(node, f"Line up with the reference for the {direction} turn")
        callout(node, "hold still", 5.0)
        node.mark(f"turn_start:{direction}")
        press_enter(
            node,
            f"\a\x1b[1mTURN {args.turns}x {direction.upper()}\x1b[0m, line back up, hold still",
        )
        node.mark("turn_end")
        callout(node, "hold still", 5.0)
    node.mark("end")


PROTOCOLS = {
    "static": run_static,
    "thruster": run_thruster,
    "position": run_position,
    "rotation": run_rotation,
}


def git_commit() -> str | None:
    try:
        return subprocess.run(
            [
                "git",
                "-C",
                str(Path(__file__).resolve().parent),
                "rev-parse",
                "--short",
                "HEAD",
            ],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def parse_args() -> Namespace:
    common = ArgumentParser(add_help=False)
    common.add_argument(
        "--output",
        type=Path,
        default=Path("~/pool_tests").expanduser(),
        help="directory to save bags under (default: ~/pool_tests)",
    )
    common.add_argument(
        "--notes", default="", help="free-form notes saved with the bag"
    )
    common.add_argument(
        "--imu-mode",
        default="rotation_vector",
        help="IMU fusion mode on the Teensy, saved for comparisons (default: rotation_vector)",
    )
    common.add_argument("--no-eval", action="store_true", help="skip the evaluation")
    common.add_argument(
        "--plot", action="store_true", help="save a plot with the evaluation"
    )

    parser = ArgumentParser(description=__doc__.split("\n")[0])
    tests = parser.add_subparsers(dest="test", required=True)

    static = tests.add_parser("static", parents=[common], help="still and disarmed")
    static.add_argument(
        "--duration", type=float, default=300.0, help="seconds (default: 300)"
    )

    thruster = tests.add_parser(
        "thruster", parents=[common], help="held while thrusting"
    )
    thruster.add_argument(
        "--steps",
        nargs="+",
        default=THRUSTER_STEPS,
        help="pilot inputs in order, e.g., 'motor1 motor2 ...' for per-thruster motor tests",
    )
    thruster.add_argument("--on", type=float, default=10.0, help="seconds per input")
    thruster.add_argument(
        "--rest", type=float, default=15.0, help="seconds between inputs"
    )

    position = tests.add_parser(
        "position", parents=[common], help="same heading, many spots"
    )
    position.add_argument(
        "--hold", type=float, default=10.0, help="seconds per station"
    )

    rotation = tests.add_parser("rotation", parents=[common], help="full turns")
    rotation.add_argument(
        "--turns", type=int, default=1, help="full turns per direction"
    )
    rotation.add_argument(
        "--directions", nargs="+", default=["cw", "ccw"], help="turn labels, in order"
    )

    return parser.parse_args()


def main() -> int:
    args = parse_args()

    started = datetime.now()
    bag = args.output / started.strftime("%Y-%m-%d") / f"{started:%H%M%S}_{args.test}"

    # keep Python's own SIGINT handling, so that Ctrl+C raises KeyboardInterrupt without
    # shutting down the context we still need to publish the final markers
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PoolTest()
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()

    recorded = False
    try:
        if not wait_for_data(node):
            print(f"No IMU data on {evaluation.TOPIC_IMU}; is ros-estimation running?")
            return 1

        topics = RECORDED_TOPICS + sorted(
            name
            for name, _ in node.get_topic_names_and_types()
            if name.startswith("/nucleus_driver/")
        )

        with Recorder(bag, topics) as recorder:
            if not wait_for_recorder(node, recorder):
                print(f"The recorder didn't start; see {recorder.log}")
                return 1
            print(f"Recording to {bag}")
            recorded = True
            try:
                PROTOCOLS[args.test](node, args)
            except KeyboardInterrupt:
                print("\nInterrupted; saving what was recorded.")
                node.mark("end")
                node.mark("aborted")
            time.sleep(1.0)  # let the last markers reach the recorder
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if not recorded or not bag.exists():
        return 1

    meta = {
        "test": args.test,
        "started": started.isoformat(timespec="seconds"),
        "imu_mode": args.imu_mode,
        "notes": args.notes,
        "host": socket.gethostname(),
        "commit": git_commit(),
        "args": {
            k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()
        },
        "markers": node.markers,
    }
    (bag / "pool_test.json").write_text(json.dumps(meta, indent=2) + "\n")

    if args.no_eval:
        print(f"Saved {bag}")
        return 0
    return evaluation.main([str(bag)] + (["--plot"] if args.plot else []))


if __name__ == "__main__":
    sys.exit(main())
