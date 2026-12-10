"""Drive one S01–S04 scenario with /odom feedback and /cmd_vel.

A drive segment measures signed displacement along its starting heading.
A turn segment measures signed, unwrapped yaw relative to its start.
The JSON record timestamps completed segments and run boundaries in
simulation seconds. Only main() needs ROS.

CLI (with the sim stack running):
    python3 -m tools.sim_eval.drive_scenario [--scenario S01] [--direction ccw]
        [--turn-mode return] [--speed 0.15] <record.json>

Exits 0 on completion, 1 on a timeout or interruption, and 2 on
invalid arguments or missing ROS dependencies.
"""

from __future__ import annotations

import json
import math
import sys
import time

from tools.sim_eval.drive_mapping import clamp, wrap_angle

MAX_LINEAR = 0.15  # m/s
MAX_ANGULAR = 0.5  # rad/s
DRIVE_TOLERANCE = 0.02  # m
TURN_TOLERANCE = 0.03  # rad
SCENARIOS = ("S01", "S02", "S03", "S04")
DIRECTIONS = {"ccw": 1, "cw": -1}
TURN_MODES = ("return", "same")


def drive_command(traveled, target, yaw_error, max_linear=MAX_LINEAR):
    """Return (v, omega, done) for the signed distance and heading error."""
    remaining = target - traveled
    omega = clamp(1.2 * yaw_error, -0.3, 0.3)
    if abs(remaining) <= DRIVE_TOLERANCE:
        return 0.0, omega, True
    v = clamp(0.9 * remaining, -max_linear, max_linear)
    return math.copysign(max(abs(v), 0.03), remaining), omega, False


def turn_command(accumulated, target):
    """Return (omega, done) for the signed turn in unwrapped radians."""
    remaining = target - accumulated
    if abs(remaining) <= TURN_TOLERANCE:
        return 0.0, True
    omega = clamp(1.2 * remaining, -MAX_ANGULAR, MAX_ANGULAR)
    return math.copysign(max(abs(omega), 0.15), remaining), False


def build_segments(scenario, direction=1, turn_mode="return"):
    """Return (kind, target) segments with targets in metres or radians."""
    if turn_mode not in TURN_MODES:
        raise ValueError(f"unknown turn mode: {turn_mode}")
    drive = ("drive", 1.0)
    turn = ("turn", direction * math.pi)
    if scenario == "S01":
        return [drive]
    if scenario == "S02":
        return [drive, ("drive", -1.0)]
    if scenario == "S03":
        second_angle = -turn[1] if turn_mode == "return" else turn[1]
        return [turn, ("turn", second_angle)]
    if scenario == "S04":
        return [drive, turn, drive, turn]
    raise ValueError(f"unknown scenario: {scenario}")


def _parse_argv(argv):
    """Return (path, scenario, direction, turn_mode, speed), or None on misuse."""
    options = {
        "--scenario": "S01", "--direction": "ccw",
        "--turn-mode": None, "--speed": str(MAX_LINEAR),
    }
    record_path = None
    args = iter(argv)
    for arg in args:
        if arg in options:
            value = next(args, None)
            if value is None or value.startswith("--"):
                return None
            options[arg] = value
        elif arg.startswith("-") or record_path is not None:
            return None
        else:
            record_path = arg

    scenario = options["--scenario"]
    direction = options["--direction"]
    turn_mode = options["--turn-mode"]
    if not record_path or scenario not in SCENARIOS or direction not in DIRECTIONS:
        return None
    if turn_mode is not None and (scenario != "S03" or turn_mode not in TURN_MODES):
        return None
    try:
        speed = float(options["--speed"])
    except ValueError:
        return None
    if not 0.0 < speed <= 0.20:
        return None
    return record_path, scenario, direction, turn_mode or "return", speed


def main(argv=None):
    parsed = _parse_argv(sys.argv[1:] if argv is None else argv)
    if parsed is None:
        print("usage: drive_scenario.py [--scenario S01|S02|S03|S04]"
              " [--direction ccw|cw] [--turn-mode return|same (S03 only)]"
              " [--speed M/S] <record.json>", file=sys.stderr)
        return 2
    record_path, scenario, direction, turn_mode, speed = parsed

    try:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.executors import ExternalShutdownException
        from rclpy.node import Node
        from rclpy.parameter import Parameter
    except ImportError as exc:
        print(f"error: drive_scenario needs a ROS 2 environment: {exc}",
              file=sys.stderr)
        return 2

    rclpy.init()
    node = Node("drive_scenario", parameter_overrides=[
        Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    pose = None
    yaw_unwrapped = 0.0

    def on_odom(msg):
        nonlocal pose, yaw_unwrapped
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (o.w * o.z + o.x * o.y),
                         1.0 - 2.0 * (o.y * o.y + o.z * o.z))
        if pose is not None:
            yaw_unwrapped += wrap_angle(yaw - pose[2])
        pose = (p.x, p.y, yaw)

    node.create_subscription(Odometry, "/odom", on_odom, 100)
    publisher = node.create_publisher(Twist, "/cmd_vel", 10)

    def now():
        return node.get_clock().now().nanoseconds / 1e9

    def publish(v, omega):
        twist = Twist()
        twist.linear.x = v
        twist.angular.z = omega
        publisher.publish(twist)

    segments = build_segments(scenario, DIRECTIONS[direction], turn_mode)
    record = {"scenario": scenario, "direction": direction,
              "speed": speed, "segments": []}
    if scenario == "S03":
        record["turn_mode"] = turn_mode

    try:
        # Require an advancing simulation clock before taking run timestamps.
        clock_deadline = time.monotonic() + 120.0
        previous = now()
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
            current = now()
            if previous > 0.0 and current > previous:
                break
            if time.monotonic() >= clock_deadline:
                print("error: simulation clock did not start", file=sys.stderr)
                return 1
            previous = current

        start_wait = now()
        while pose is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            if now() - start_wait > 60.0:
                print("error: no /odom received", file=sys.stderr)
                return 1

        record["run_start"] = now()
        for index, segment in enumerate(segments):
            kind, target = segment
            start = now()
            start_x, start_y, start_yaw = pose
            spin_base = yaw_unwrapped
            timeout = 300.0 if kind == "drive" else 120.0
            while True:
                rclpy.spin_once(node, timeout_sec=0.05)
                if now() - start > timeout:
                    print(f"segment {index} {segment} timed out at {pose}",
                          file=sys.stderr)
                    return 1
                if kind == "drive":
                    x, y, yaw = pose
                    traveled = ((x - start_x) * math.cos(start_yaw)
                                + (y - start_y) * math.sin(start_yaw))
                    v, omega, done = drive_command(
                        traveled, target, wrap_angle(start_yaw - yaw), speed)
                else:
                    v = 0.0
                    omega, done = turn_command(yaw_unwrapped - spin_base, target)
                if done:
                    break
                publish(v, omega)
            publish(0.0, 0.0)
            record["segments"].append(
                {"index": index, "segment": list(segment), "end": now()})
            print(f"segment {index} {segment} done, pose: {pose}")
        return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 1
    finally:
        try:
            # An externally shut down ROS context can no longer publish.
            if rclpy.ok():
                publish(0.0, 0.0)
        finally:
            try:
                if "run_start" in record:
                    record["run_end"] = now()
                    with open(record_path, "w", encoding="utf-8") as f:
                        json.dump(record, f, indent=2)
            finally:
                node.destroy_node()
                rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
