"""Drive the pre-registered mapping route for the Sim Cam verification.

Route (docs/roadmap.md, Sim Cam pre-registration): two laps around
the room with a rotation of at least 180 degrees in each lap. The
implementation drives, in the /odom frame:

    spin 360 deg -> lap (square through the four corners, back to
    the start point) -> spin 360 deg -> lap -> align to yaw 0

using /odom feedback and /cmd_vel, the same driving style as the
earlier square-circuit checks. Segment boundaries are written to a
phases JSON with simulation-time stamps so eval_mapping can tell
which lap each loop closure belongs to:

    lap 1 = [run_start, lap2_start), lap 2 = [lap2_start, run_end]

(each lap's spin counts as part of that lap).

The control core (angle wrapping, clamping, segment sequencing) does
not depend on ROS and is unit-tested. Only main() imports rclpy.

The lap waypoints can be swapped with --route for the additional
scenarios registered in docs/sim-cam-extra-scenarios.md (Issue
#182): the default route is the square circuit above; scenario B
("house") drives the 14-point lap from
tools/sim_eval/scenarios/house.yaml, with the same segment
structure (an opening spin per lap and a final alignment).
Scenario A ("obstacles") drives the square circuit for its two
laps and then one reverse lap -- the same square traversed in
the opposite direction -- appended by the 2026-11-29 amendment
of its registration (the faces of A3/A4/A5 that the normal laps
cannot supply are the target of the reversed traversal; the
evaluation and its pass line are unchanged). A route is a list
of laps; the phases JSON records each lap's start (lap2_start,
and lap3_start when a third lap exists).

CLI (in a ROS 2 environment, with the sim stack running):
    python3 -m tools.sim_eval.drive_mapping [--route NAME] phases.json

Exits 0 when the route completed, 1 on a segment timeout.
"""

from __future__ import annotations

import json
import math
import sys

# Square circuit through the room corners, in the /odom frame. The
# robot starts at the origin; the first waypoint leaves the start
# point along +x so the circuit is entered cleanly.
LAP_WAYPOINTS = [
    (1.2, 0.0),
    (1.2, 1.2),
    (-1.2, 1.2),
    (-1.2, -1.2),
    (1.2, -1.2),
    (1.2, 0.0),
    (0.0, 0.0),
]

MAX_LINEAR = 0.15   # m/s (base_driver sim limit is 0.2111 m/s)
MAX_ANGULAR = 0.5   # rad/s
GOTO_TOLERANCE = 0.05   # m
ALIGN_TOLERANCE = 0.02  # rad
SPIN_TOLERANCE = 0.03   # rad of accumulated rotation


def wrap_angle(angle):
    """Wrap an angle to (-pi, pi]."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


def clamp(value, low, high):
    return max(low, min(high, value))


def build_lap_segments(laps):
    """The route as a segment list for an explicit list of laps.

    Each lap is preceded by an opening spin and a final alignment
    closes the route. Segments are ("spin",) / ("goto", x, y) /
    ("align", yaw).
    """
    segments = []
    for lap in laps:
        segments.append(("spin",))
        segments.extend(("goto", x, y) for x, y in lap)
    segments.append(("align", 0.0))
    return segments


def build_segments(lap_waypoints=None):
    """The route as a segment list: ("spin",) / ("goto", x, y) / ("align", yaw).

    `lap_waypoints` is one lap of the circuit, driven twice; the
    default is LAP_WAYPOINTS (the registered square circuit).
    """
    waypoints = LAP_WAYPOINTS if lap_waypoints is None else lap_waypoints
    return build_lap_segments([waypoints, waypoints])


def lap_start_segment_index(laps, lap_index):
    """Index of the first segment of lap `lap_index` (0-based)."""
    index = 0
    for lap in laps[:lap_index]:
        index += 1 + len(lap)
    return index


def lap2_segment_index(lap_waypoints=None):
    """Index of the first segment of lap 2 (its opening spin)."""
    waypoints = LAP_WAYPOINTS if lap_waypoints is None else lap_waypoints
    return 1 + len(waypoints)


def _load_route_def(route):
    """The mapping_route value of scenarios/<route>.yaml."""
    import os

    import yaml

    path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "scenarios", route + ".yaml")
    if not os.path.exists(path):
        raise ValueError(f"unknown route: {route}")
    try:
        with open(path, encoding="utf-8") as f:
            scenario = yaml.safe_load(f)
    except yaml.YAMLError as exc:
        raise ValueError(f"{path}: invalid YAML: {exc}") from exc
    if not scenario or "mapping_route" not in scenario:
        raise ValueError(f"scenario {route} has no mapping route")
    return scenario["mapping_route"]


def load_route_laps(route):
    """The laps of a route, in driving order (see the docstring).

    "default" is the registered square circuit driven twice. A
    scenario YAML's mapping_route either names another route or
    defines lap_waypoints, an optional laps count (default 2)
    and an optional reverse_lap_waypoints appended once at the
    end (scenario A's amended registration).
    """
    if route == "default":
        return [[tuple(point) for point in LAP_WAYPOINTS]
                for _ in range(2)]
    route_def = _load_route_def(route)
    if isinstance(route_def, str):
        if route_def == route:
            raise ValueError(f"scenario {route} has no lap waypoints")
        return load_route_laps(route_def)
    if not isinstance(route_def, dict) or "lap_waypoints" not in route_def:
        raise ValueError(f"scenario {route} has no lap waypoints")
    lap = [tuple(point) for point in route_def["lap_waypoints"]]
    laps = [list(lap) for _ in range(int(route_def.get("laps", 2)))]
    reverse = route_def.get("reverse_lap_waypoints")
    if reverse:
        laps.append([tuple(point) for point in reverse])
    return laps


def load_lap_waypoints(route):
    """The (first) lap waypoints of a route name."""
    return load_route_laps(route)[0]


def latched_turn(yaw_err, latch):
    """(omega, latch) for rotating in place toward a heading error.

    When the target is almost exactly behind (yaw error near +/-pi),
    the wrapped error sits on the angle-wrap discontinuity and its
    sign is decided by odometry noise: successive samples flip the
    commanded rotation direction, the alternating commands cancel
    out through the motor response, and the robot deadlocks facing
    away from the target (observed as a ~58 s stall in segment 9 of
    lap 2, Issue #200). Latching the direction chosen when the
    rotation phase starts avoids this: along a fixed direction the
    magnitude of the wrapped error decreases monotonically, so the
    phase terminates deterministically. `latch` is None or the
    chosen sign (+1.0 / -1.0); the caller keeps it per segment and
    passes it back on every call while the phase lasts.
    """
    if latch is None:
        latch = 1.0 if yaw_err >= 0.0 else -1.0
    omega = latch * clamp(1.5 * abs(yaw_err), 0.0, MAX_ANGULAR)
    return omega, latch


def goto_command(pose, target, turn_latch=None):
    """(v, omega, done, turn_latch) for driving `pose` toward `target`.

    `pose` is (x, y, yaw), `target` is (x, y). `turn_latch` is the
    rotation direction of the current rotate-in-place phase (see
    latched_turn); it is returned updated and is None outside that
    phase.
    """
    x, y, yaw = pose
    tx, ty = target
    dist = math.hypot(tx - x, ty - y)
    if dist < GOTO_TOLERANCE:
        return 0.0, 0.0, True, None
    target_yaw = math.atan2(ty - y, tx - x)
    yaw_err = wrap_angle(target_yaw - yaw)
    if abs(yaw_err) > 0.35:
        omega, turn_latch = latched_turn(yaw_err, turn_latch)
        return 0.0, omega, False, turn_latch
    v = clamp(0.9 * dist, 0.03, MAX_LINEAR)
    omega = clamp(1.2 * yaw_err, -0.3, 0.3)
    return v, omega, False, None


def spin_command(accumulated):
    """(omega, done) for a 360-degree spin given the accumulated rotation."""
    remaining = 2.0 * math.pi - accumulated
    if remaining < SPIN_TOLERANCE:
        return 0.0, True
    return clamp(1.2 * remaining, 0.15, MAX_ANGULAR), False


def align_command(yaw, target_yaw, turn_latch=None):
    """(omega, done, turn_latch) for rotating in place to `target_yaw`.

    `turn_latch` is the rotation direction chosen when the turn
    started (see latched_turn); it is returned updated and is None
    once the target heading is reached.
    """
    err = wrap_angle(target_yaw - yaw)
    if abs(err) < ALIGN_TOLERANCE:
        return 0.0, True, None
    omega, turn_latch = latched_turn(err, turn_latch)
    return omega, False, turn_latch


def _parse_argv(argv):
    """(phases_path, route) from the CLI, or (None, None) on misuse."""
    phases_path = None
    route = "default"
    index = 0
    while index < len(argv):
        arg = argv[index]
        if arg == "--route":
            index += 1
            if index >= len(argv):
                return None, None
            route = argv[index]
        elif phases_path is None:
            phases_path = arg
        else:
            return None, None
        index += 1
    if phases_path is None:
        return None, None
    return phases_path, route


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    phases_path, route = _parse_argv(argv)
    if phases_path is None:
        print("usage: drive_mapping.py [--route NAME] <phases.json>",
              file=sys.stderr)
        return 2
    try:
        laps = load_route_laps(route)
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    try:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.executors import ExternalShutdownException
        from rclpy.node import Node
        from rclpy.parameter import Parameter
    except ImportError as exc:
        print(f"error: drive_mapping needs a ROS 2 environment: {exc}",
              file=sys.stderr)
        return 2

    rclpy.init()
    node = Node("drive_mapping", parameter_overrides=[
        Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    state = {"pose": None, "yaw_unwrapped": 0.0, "prev_yaw": None}

    def on_odom(msg):
        o = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (o.w * o.z + o.x * o.y),
                         1.0 - 2.0 * (o.y * o.y + o.z * o.z))
        if state["prev_yaw"] is not None:
            state["yaw_unwrapped"] += wrap_angle(yaw - state["prev_yaw"])
        state["prev_yaw"] = yaw
        state["pose"] = (msg.pose.pose.position.x,
                         msg.pose.pose.position.y, yaw)

    node.create_subscription(Odometry, "/odom", on_odom, 100)
    publisher = node.create_publisher(Twist, "/cmd_vel", 10)

    def now():
        return node.get_clock().now().nanoseconds / 1e9

    def publish(v, omega):
        twist = Twist()
        twist.linear.x = v
        twist.angular.z = omega
        publisher.publish(twist)

    segments = build_lap_segments(laps)
    lap_start_indexes = {
        lap_start_segment_index(laps, lap_index): lap_index + 1
        for lap_index in range(1, len(laps))}
    phases = {"route": route, "segments": []}
    result = 0

    try:
        # Wait until the simulation clock is actually flowing. With
        # use_sim_time, now() reads 0 until the first /clock message
        # is processed; stamping phase boundaries or measuring
        # segment timeouts against that dead clock would corrupt the
        # run (the first segment would "time out" the moment the
        # clock starts and jumps past the segment start).
        clock_deadline = 120.0
        waited = 0.0
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
            first = now()
            if first > 0.0:
                rclpy.spin_once(node, timeout_sec=0.1)
                if now() > first:
                    break
            waited += 0.1
            if waited > clock_deadline:
                print("error: simulation clock did not start", file=sys.stderr)
                return 1

        # Wait for the first odometry sample.
        start_wait = now()
        while state["pose"] is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            if now() - start_wait > 60.0:
                print("error: no /odom received", file=sys.stderr)
                return 1

        phases["run_start"] = now()
        phases["lap1_start"] = phases["run_start"]
        print(f"start pose: {state['pose']}")

        for index, segment in enumerate(segments):
            if index in lap_start_indexes:
                phases[f"lap{lap_start_indexes[index]}_start"] = now()
            seg_start = now()
            spin_base = state["yaw_unwrapped"]
            turn_latch = None
            timeout = 120.0 if segment[0] == "spin" else 300.0
            done = False
            while not done:
                rclpy.spin_once(node, timeout_sec=0.05)
                pose = state["pose"]
                if segment[0] == "goto":
                    v, omega, done, turn_latch = goto_command(
                        pose, segment[1:], turn_latch)
                    publish(v, omega)
                elif segment[0] == "spin":
                    accumulated = state["yaw_unwrapped"] - spin_base
                    omega, done = spin_command(accumulated)
                    publish(0.0, omega)
                else:  # align
                    omega, done, turn_latch = align_command(
                        pose[2], segment[1], turn_latch)
                    publish(0.0, omega)
                if now() - seg_start > timeout:
                    print(f"segment {index} {segment} timed out at {pose}",
                          file=sys.stderr)
                    result = 1
                    break
            phases["segments"].append(
                {"index": index, "segment": list(segment), "end": now()})
            if result:
                break
            print(f"segment {index} {segment} done, pose: {state['pose']}")

        phases["run_end"] = now()
        # Settle at zero command for a second of simulation time.
        settle_start = now()
        while now() - settle_start < 1.0:
            publish(0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        result = 1
    finally:
        publish(0.0, 0.0)
        with open(phases_path, "w", encoding="utf-8") as f:
            json.dump(phases, f, indent=2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print(f"wrote {phases_path}")
        print("DRIVE RESULT:", "PASS" if result == 0 else "FAIL")
    return result


if __name__ == "__main__":
    sys.exit(main())
