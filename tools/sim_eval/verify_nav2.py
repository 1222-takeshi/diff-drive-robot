"""Verify Nav2 autonomous driving in the Unity simulator (Issue #115).

Judges a sequence of NavigateToPose goals against the verification
criteria fixed for Sim Nav2 MN3 before any run was made (the criteria
are not loosened after seeing results):

- goals G1 (1.2, 1.2, yaw 0), G2 (-1.2, 1.0, yaw pi/2) and
  G3 (-1.0, -1.2, yaw pi), in map coordinates with the room centre as
  the origin, are sent in order, repeated 3 times each (9 trials by
  default);
- one trial succeeds when the Nav2 action result is SUCCEEDED within
  120 s and the final pose is within 0.15 m and 0.20 rad of the goal;
- the run passes when at least 8 of the trials succeed and no trial
  touches a wall; a touch is a /scan minimum range below 0.05 m
  during the trial (laser_frame sits 0.05 m behind the vehicle
  front, so this corresponds to the front reaching a wall).

A trial's duration is measured on the /scan header stamps (the last
stamp before the goal is sent and the last one when the result arrives
or the wait ends). The scan stream uses the simulator's fixed-step
clock and is processed during the startup waits. The node clock is
recorded as a cross-check only. With use_sim_time it reads 0 until
the first /clock message has been processed. Untrustworthy timing
makes a trial measurement-invalid, so the run reports OVERALL: INVALID
and calls for a re-run.

Per trial the tool records the action result, the duration, the path
length, the final pose error, the /scan minimum and the number of TF
lookup failures. The judgement core (goal table, pose errors, contact
check, per-trial and overall judgement, result payload and summary
text) does not depend on ROS, so it can be unit-tested anywhere. Only
main() imports rclpy and the message packages, and only when the tool
is run.

Before the trials, the tool waits for the Nav2 lifecycle nodes to be
active and for AMCL to settle (the map -> base_link TF present and
steady). With --reset, the simulator is additionally reset before
every trial through the common /sim/reset procedure
(/sim/reset_request -> /sim/reset_done, std_msgs/Header with the seq
in frame_id; see docs/sim_common/sim_reset.md in robots-unity-sim)
and AMCL is re-anchored with an /initialpose at the origin. The reset
needs a simulator build whose DiffDrive scene includes the reset
target (robots-unity-sim Issue #88).

CLI (in a ROS 2 environment, with DDPlayer, ddr_bringup
sim.launch.py and ddr_navigation nav2_sim.launch.py running):

    python3 -m tools.sim_eval.verify_nav2 nav2_result.json \
        [--summary nav2_result.txt] [--goals G1,G2,G3] [--repeats 3] \
        [--min-successes 8] [--timeout 120] [--reset]

The results are written as JSON plus a plain-text summary; the
summary is also printed. The exit code is 0 on overall PASS, 1 on
overall FAIL, and 2 on a usage or environment error or when a
measurement-invalid trial leaves the run without a verdict.
"""

from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass, field
from typing import Optional

# Fixed verification criteria (Issue #115). These values are the
# registered pass/fail criteria; do not loosen them after a run.
GOAL_TIMEOUT_S = 120.0
POS_TOLERANCE_M = 0.15
YAW_TOLERANCE_RAD = 0.20
CONTACT_RANGE_M = 0.05
DEFAULT_REPEATS = 3
DEFAULT_MIN_SUCCESSES = 8

# Slack for the timing consistency check in resolve_trial_timing:
# the scan stamp duration and the node-clock duration must agree
# within this much for a measured duration to be trusted.
TIMING_SLACK_S = 5.0

STATUS_SUCCEEDED = "SUCCEEDED"


@dataclass(frozen=True)
class Goal:
    name: str
    x: float
    y: float
    yaw: float


GOALS = (
    Goal("G1", 1.2, 1.2, 0.0),
    Goal("G2", -1.2, 1.0, math.pi / 2.0),
    Goal("G3", -1.0, -1.2, math.pi),
)
GOALS_BY_NAME = {goal.name: goal for goal in GOALS}


def goal_sequence(repeats=DEFAULT_REPEATS, names=None):
    """The trial order: the selected goals in order, repeated.

    `names` selects a subset by goal name (the canonical G1, G2, G3
    order is kept); None selects all goals.
    """
    selected = [g for g in GOALS if names is None or g.name in names]
    return [goal for _ in range(repeats) for goal in selected]


def wrap_angle(angle):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_error(goal, final_pose):
    """(position error [m], yaw error [rad]) of a final pose.

    `final_pose` is an (x, y, yaw) triple in the map frame.
    """
    x, y, yaw = final_pose
    return (math.hypot(x - goal.x, y - goal.y),
            abs(wrap_angle(yaw - goal.yaw)))


def contact_seen(min_scan_m):
    """True when the /scan minimum of a trial means a wall touch.

    No valid scan sample (None) is not a touch by itself; the trial
    then has no contact evidence either way.
    """
    return min_scan_m is not None and min_scan_m < CONTACT_RANGE_M


@dataclass
class TrialTiming:
    """How one trial's duration was obtained (ROS-free).

    `duration_s` is the measured sim-time duration, or None when
    the measurement is invalid. `invalid_reason` is None for a
    trustworthy measurement; otherwise it says why the trial is
    measurement-invalid instead of failed. `notes` are record
    notes that do not change the verdict (for example that the
    node clock could not be used as the time base).
    """

    duration_s: Optional[float]
    source: str
    invalid_reason: Optional[str] = None
    notes: list = field(default_factory=list)
    start_stamp_s: Optional[float] = None
    end_stamp_s: Optional[float] = None
    clock_start_s: Optional[float] = None
    clock_end_s: Optional[float] = None

    def to_dict(self):
        return {
            "duration_source": self.source,
            "start_stamp_s": self.start_stamp_s,
            "end_stamp_s": self.end_stamp_s,
            "clock_start_s": self.clock_start_s,
            "clock_end_s": self.clock_end_s,
        }


def resolve_trial_timing(start_stamp_s, end_stamp_s,
                         clock_start_s, clock_end_s):
    """Measure elapsed sim time from scan stamps with a clock cross-check."""
    notes = []
    clock_duration = None
    if clock_start_s is not None and clock_start_s <= 0.0:
        notes.append(
            "node sim clock had not received /clock at the trial "
            "start (read 0); it is not used as the time base")
    elif (clock_start_s is not None and clock_end_s is not None):
        clock_duration = clock_end_s - clock_start_s

    def invalid(reason):
        return TrialTiming(
            duration_s=None, source="none", invalid_reason=reason,
            notes=notes, start_stamp_s=start_stamp_s,
            end_stamp_s=end_stamp_s, clock_start_s=clock_start_s,
            clock_end_s=clock_end_s)

    if start_stamp_s is None or end_stamp_s is None:
        return invalid(
            "scan stamps for the trial start or end are "
            "unavailable, so no sim-time duration can be tied to "
            "the goal")
    duration = end_stamp_s - start_stamp_s
    if duration < 0.0:
        return invalid(
            f"scan stamps run backwards over the trial "
            f"({start_stamp_s:.2f} s to {end_stamp_s:.2f} s)")
    if (clock_duration is not None
            and abs(clock_duration - duration) > TIMING_SLACK_S):
        return invalid(
            f"the node clock ({clock_duration:.2f} s) and the "
            f"scan stamps ({duration:.2f} s) disagree "
            "on the trial duration")
    return TrialTiming(
        duration_s=duration, source="scan stamps", notes=notes,
        start_stamp_s=start_stamp_s, end_stamp_s=end_stamp_s,
        clock_start_s=clock_start_s, clock_end_s=clock_end_s)


@dataclass
class TrialResult:
    goal: Goal
    status: str
    duration_s: Optional[float]
    path_length_m: float = 0.0
    start_pose: Optional[tuple] = None
    final_pose: Optional[tuple] = None
    pos_error_m: Optional[float] = None
    yaw_error_rad: Optional[float] = None
    min_scan_m: Optional[float] = None
    contact: bool = False
    tf_errors: int = 0
    reset: Optional[dict] = None
    errors: list = field(default_factory=list)
    success: bool = False
    reasons: list = field(default_factory=list)
    index: int = 0
    valid: bool = True
    timing: Optional[dict] = None

    def to_dict(self):
        return {
            "index": self.index,
            "goal": {"name": self.goal.name, "x": self.goal.x,
                     "y": self.goal.y, "yaw": self.goal.yaw},
            "status": self.status,
            "duration_s": self.duration_s,
            "path_length_m": self.path_length_m,
            "start_pose": _pose_dict(self.start_pose),
            "final_pose": _pose_dict(self.final_pose),
            "pos_error_m": self.pos_error_m,
            "yaw_error_rad": self.yaw_error_rad,
            "min_scan_m": self.min_scan_m,
            "contact": self.contact,
            "tf_errors": self.tf_errors,
            "reset": self.reset,
            "errors": list(self.errors),
            "success": self.success,
            "reasons": list(self.reasons),
            "valid": self.valid,
            "timing": self.timing,
        }


def _pose_dict(pose):
    if pose is None:
        return None
    x, y, yaw = pose
    return {"x": x, "y": y, "yaw": yaw}


def judge_trial(goal, status, duration_s, final_pose, min_scan_m,
                path_length_m=0.0, start_pose=None, tf_errors=0,
                reset=None, errors=(), timeout_s=GOAL_TIMEOUT_S, *,
                timing_invalid=None, timing=None):
    """Judge one trial's raw measurements against the criteria.

    Only the fixed criteria decide success: the action result, the
    time limit, the final pose tolerances and the wall contact.
    `errors` are recorded notes (for example TF anomalies); they are
    kept in the record but do not change the verdict by themselves.
    A non-None `timing_invalid` records an invalid measurement and
    skips the criteria.
    """
    pos_error_m = yaw_error_rad = None
    if final_pose is not None:
        pos_error_m, yaw_error_rad = pose_error(goal, final_pose)
    contact = contact_seen(min_scan_m)
    if timing_invalid is not None:
        return TrialResult(
            goal=goal, status=status, duration_s=duration_s,
            path_length_m=path_length_m, start_pose=start_pose,
            final_pose=final_pose, pos_error_m=pos_error_m,
            yaw_error_rad=yaw_error_rad, min_scan_m=min_scan_m,
            contact=contact, tf_errors=tf_errors, reset=reset,
            errors=list(errors), success=False,
            reasons=[f"measurement invalid: {timing_invalid}"],
            valid=False, timing=timing)
    reasons = []
    if status != STATUS_SUCCEEDED:
        reasons.append(f"Nav2 result is {status}, not SUCCEEDED")
    if duration_s is None or duration_s > timeout_s:
        reasons.append(
            f"duration {duration_s} s exceeds the {timeout_s:.0f} s limit")
    if final_pose is None:
        reasons.append("final pose unavailable (map -> base_link TF)")
    else:
        if pos_error_m > POS_TOLERANCE_M:
            reasons.append(
                f"position error {pos_error_m:.3f} m exceeds "
                f"{POS_TOLERANCE_M:.2f} m")
        if yaw_error_rad > YAW_TOLERANCE_RAD:
            reasons.append(
                f"yaw error {yaw_error_rad:.3f} rad exceeds "
                f"{YAW_TOLERANCE_RAD:.2f} rad")
    if contact:
        reasons.append(
            f"wall contact: /scan minimum {min_scan_m:.3f} m is below "
            f"{CONTACT_RANGE_M:.2f} m")
    return TrialResult(
        goal=goal, status=status, duration_s=duration_s,
        path_length_m=path_length_m, start_pose=start_pose,
        final_pose=final_pose, pos_error_m=pos_error_m,
        yaw_error_rad=yaw_error_rad, min_scan_m=min_scan_m,
        contact=contact, tf_errors=tf_errors, reset=reset,
        errors=list(errors), success=not reasons, reasons=reasons,
        timing=timing)


@dataclass
class RunJudgement:
    ok: bool
    successes: int
    trials: int
    contacts: int
    min_successes: int
    reasons: list = field(default_factory=list)
    invalid: int = 0


def judge_run(trials, min_successes=DEFAULT_MIN_SUCCESSES):
    """Judge the whole run: enough successes and no wall contact."""
    successes = sum(1 for t in trials if t.success)
    contacts = sum(1 for t in trials if t.contact)
    invalid = sum(1 for t in trials if not t.valid)
    reasons = []
    if invalid:
        reasons.append(
            f"{invalid} trial(s) measurement-invalid; re-run the verification")
    if successes < min_successes:
        reasons.append(
            f"successes {successes} below the required {min_successes}")
    if contacts:
        reasons.append(f"wall contact in {contacts} trial(s)")
    return RunJudgement(ok=not reasons, successes=successes,
                        trials=len(trials), contacts=contacts,
                        min_successes=min_successes, reasons=reasons,
                        invalid=invalid)


def build_payload(trials, judgement, setup=None, run_errors=()):
    """Assemble the JSON payload: criteria, setup, trials, overall."""
    reasons = list(judgement.reasons) + list(run_errors)
    return {
        "criteria": {
            "goal_timeout_s": GOAL_TIMEOUT_S,
            "pos_tolerance_m": POS_TOLERANCE_M,
            "yaw_tolerance_rad": YAW_TOLERANCE_RAD,
            "contact_range_m": CONTACT_RANGE_M,
            "min_successes": judgement.min_successes,
        },
        "setup": setup or {},
        "trials": [t.to_dict() for t in trials],
        "overall": {
            "ok": judgement.ok and not run_errors,
            "successes": judgement.successes,
            "trials": judgement.trials,
            "contacts": judgement.contacts,
            "invalid": judgement.invalid,
            "min_successes": judgement.min_successes,
            "reasons": reasons,
        },
    }


def dump_results(path, trials, judgement, setup=None, run_errors=()):
    """Write the results JSON to `path`; returns the payload."""
    payload = build_payload(trials, judgement, setup, run_errors)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
        f.write("\n")
    return payload


def _fmt(value, digits=3):
    return "-" if value is None else f"{value:.{digits}f}"


def _summary_row(trial):
    if not trial.get("valid", True):
        verdict = "INVALID"
    else:
        verdict = "PASS" if trial["success"] else "FAIL"
    return (
        f"{trial['index']:>2} {trial['goal']['name']:<4} "
        f"{trial['status']:<10} {_fmt(trial['duration_s'], 2):>7} "
        f"{_fmt(trial['path_length_m']):>7} "
        f"{_fmt(trial['pos_error_m'], 4):>8} "
        f"{_fmt(trial['yaw_error_rad'], 4):>8} "
        f"{_fmt(trial['min_scan_m']):>8}  {verdict}")


def format_summary(payload):
    """Plain-text summary of a results payload (see build_payload)."""
    criteria = payload["criteria"]
    overall = payload["overall"]
    lines = [
        "Nav2 sim verification (Issue #115)",
        f"criteria: SUCCEEDED within {criteria['goal_timeout_s']:.0f} s, "
        f"final pose within {criteria['pos_tolerance_m']:.2f} m / "
        f"{criteria['yaw_tolerance_rad']:.2f} rad, wall contact = "
        f"/scan minimum below {criteria['contact_range_m']:.2f} m",
        f"trials: {overall['trials']}, successes: {overall['successes']} "
        f"(required {overall['min_successes']}), "
        f"wall contacts: {overall['contacts']}",
        "",
        f"{'#':>2} {'goal':<4} {'result':<10} {'time_s':>7} "
        f"{'path_m':>7} {'pos_err':>8} {'yaw_err':>8} {'scan_min':>8}  "
        "verdict",
    ]
    lines.extend(_summary_row(t) for t in payload["trials"])
    lines.append("")
    if overall.get("invalid"):
        lines.append("OVERALL: INVALID")
    else:
        lines.append(f"OVERALL: {'PASS' if overall['ok'] else 'FAIL'}")
    for reason in overall["reasons"]:
        lines.append(f"  - {reason}")
    return "\n".join(lines) + "\n"


def _parse_args(argv):
    import argparse

    parser = argparse.ArgumentParser(
        prog="verify_nav2",
        description="Verify Nav2 autonomous driving in the Unity "
                    "simulator against the Issue #115 criteria.")
    parser.add_argument("output", help="results JSON file to write")
    parser.add_argument("--summary", default=None,
                        help="summary text file (default: the output "
                             "path with a .txt extension)")
    parser.add_argument("--goals", default="G1,G2,G3",
                        help="comma-separated goal names to run "
                             "(default: G1,G2,G3)")
    parser.add_argument("--repeats", type=int, default=DEFAULT_REPEATS,
                        help="rounds over the selected goals "
                             "(default: 3, giving 9 trials)")
    parser.add_argument("--min-successes", type=int,
                        default=DEFAULT_MIN_SUCCESSES,
                        help="successes required for the run to pass "
                             "(default: 8)")
    parser.add_argument("--timeout", type=float, default=GOAL_TIMEOUT_S,
                        help="per-goal result timeout in seconds "
                             "(default: 120, the registered criterion)")
    parser.add_argument("--reset", action="store_true",
                        help="reset the simulator and re-anchor AMCL "
                             "before every trial")
    parser.add_argument("--skip-lifecycle-wait", action="store_true",
                        help="do not wait for the Nav2 lifecycle "
                             "nodes to become active")
    parser.add_argument("--startup-timeout", type=float, default=120.0,
                        help="seconds to wait for Nav2 activation and "
                             "AMCL settling (default: 120)")
    return parser.parse_args(argv)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        args = _parse_args(argv)
    except SystemExit as exc:
        return exc.code if isinstance(exc.code, int) else 2
    names = [n.strip() for n in args.goals.split(",") if n.strip()]
    unknown = [n for n in names if n not in GOALS_BY_NAME]
    if unknown or not names or args.repeats < 1:
        print(f"error: unknown or empty goal selection: {args.goals}",
              file=sys.stderr)
        return 2
    summary_path = args.summary
    if summary_path is None:
        summary_path = (args.output[:-5] + ".txt"
                        if args.output.endswith(".json")
                        else args.output + ".txt")

    try:
        import rclpy
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
        from lifecycle_msgs.srv import GetState
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy,
                               QoSProfile, QoSReliabilityPolicy,
                               qos_profile_sensor_data)
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import Header
        import tf2_ros
    except ImportError as exc:
        print(f"error: verify_nav2 needs a ROS 2 environment: {exc}",
              file=sys.stderr)
        return 2

    import random
    import time

    lifecycle_nodes = [
        "map_server", "amcl", "controller_server", "smoother_server",
        "planner_server", "route_server", "behavior_server",
        "bt_navigator", "velocity_smoother", "collision_monitor",
        "waypoint_follower", "docking_server",
    ]
    reset_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.VOLATILE,
        history=QoSHistoryPolicy.KEEP_LAST, depth=10)

    def yaw_of(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    class VerifyNav2(Node):
        def __init__(self):
            super().__init__(
                "verify_nav2",
                parameter_overrides=[
                    Parameter("use_sim_time", Parameter.Type.BOOL, True)])
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(
                self.tf_buffer, self)
            self._last_scan_stamp_s = None
            self.create_subscription(
                LaserScan, "/scan", self._on_scan,
                qos_profile_sensor_data)
            self.client = ActionClient(
                self, NavigateToPose, "navigate_to_pose")
            self.initialpose_pub = self.create_publisher(
                PoseWithCovarianceStamped, "/initialpose", 10)
            self.reset_pub = self.create_publisher(
                Header, "/sim/reset_request", reset_qos)
            self.create_subscription(
                Header, "/sim/reset_done", self._on_reset_done, reset_qos)
            self._next_seq = random.randint(1, 0x7FFFFFFF)
            self._reset_waiting = None
            self._reset_answer = None
            # Per-trial measurement state.
            self.scan_min = None
            self.path_length = 0.0
            self.tf_errors = 0
            self._last_xy = None
            self._tracking = False

        # -- sensor and TF helpers -------------------------------------
        def _on_scan(self, msg):
            stamp = msg.header.stamp
            self._last_scan_stamp_s = stamp.sec + stamp.nanosec / 1e9
            valid = [r for r in msg.ranges
                     if msg.range_min <= r <= msg.range_max]
            if valid:
                cur = min(valid)
                self.scan_min = (cur if self.scan_min is None
                                 else min(self.scan_min, cur))

        def pose(self):
            """Current map -> base_link pose as (x, y, yaw), or None."""
            try:
                t = self.tf_buffer.lookup_transform(
                    "map", "base_link", rclpy.time.Time())
            except Exception:  # noqa: BLE001 - any TF failure means no pose
                return None
            tr = t.transform.translation
            return (tr.x, tr.y, yaw_of(t.transform.rotation))

        def spin_for(self, seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.05)
                self._track_path()

        def _track_path(self):
            if not self._tracking:
                return
            p = self.pose()
            if p is None:
                self.tf_errors += 1
                return
            xy = (p[0], p[1])
            if self._last_xy is not None:
                self.path_length += math.hypot(
                    xy[0] - self._last_xy[0], xy[1] - self._last_xy[1])
            self._last_xy = xy

        # -- startup waits ----------------------------------------------
        def wait_lifecycle_active(self, timeout_s):
            """Poll GetState until every Nav2 node reports active."""
            clients = {name: self.create_client(
                GetState, f"/{name}/get_state") for name in lifecycle_nodes}
            states = {name: None for name in lifecycle_nodes}
            pending = {}
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)
                for name in lifecycle_nodes:
                    if states[name] == "active":
                        continue
                    future = pending.get(name)
                    if future is None:
                        if clients[name].service_is_ready():
                            pending[name] = clients[name].call_async(
                                GetState.Request())
                    elif future.done():
                        pending[name] = None
                        try:
                            states[name] = future.result().current_state.label
                        except Exception:  # noqa: BLE001
                            states[name] = "error"
                if all(s == "active" for s in states.values()):
                    break
            return states

        def wait_converged(self, timeout_s, window_s=1.0,
                           pos_spread=0.05, yaw_spread=0.05):
            """Wait for the map -> base_link TF to exist and be steady.

            Returns (converged, last pose or None). Steady means the
            poses sampled over the last `window_s` seconds move by at
            most `pos_spread` m and `yaw_spread` rad.
            """
            samples = []
            last = None
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
                p = self.pose()
                if p is None:
                    continue
                last = p
                now = time.monotonic()
                samples.append((now, p))
                samples = [s for s in samples if now - s[0] <= window_s]
                if samples and now - samples[0][0] >= window_s:
                    xs = [s[1][0] for s in samples]
                    ys = [s[1][1] for s in samples]
                    dyaw = max(abs(wrap_angle(s[1][2] - samples[0][1][2]))
                               for s in samples)
                    if (max(xs) - min(xs) <= pos_spread
                            and max(ys) - min(ys) <= pos_spread
                            and dyaw <= yaw_spread):
                        return True, last
            return False, last

        # -- /sim/reset ---------------------------------------------------
        def _on_reset_done(self, msg):
            if (self._reset_waiting is not None
                    and msg.frame_id == str(self._reset_waiting)
                    and self._reset_answer is None):
                self._reset_answer = msg

        def request_reset(self, attempts=5, attempt_timeout_s=2.0):
            """Run the /sim/reset procedure; returns a record or None.

            Follows docs/sim_common/sim_reset.md: publish the seq in
            the frame_id of /sim/reset_request, wait 2 s (wall clock),
            resend the same seq, and accept only the /sim/reset_done
            whose frame_id matches.
            """
            # The request is volatile, so first give discovery a
            # chance to see the simulator side (the resends below
            # cover the remaining cases).
            deadline = time.monotonic() + 10.0
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)
                if (self.count_subscribers("/sim/reset_request") > 0
                        and self.count_publishers("/sim/reset_done") > 0):
                    break
            seq = self._next_seq
            self._next_seq = seq + 1 if seq < 0xFFFFFFFF else 1
            self._reset_waiting = seq
            self._reset_answer = None
            try:
                for attempt in range(1, attempts + 1):
                    msg = Header()
                    msg.stamp = self.get_clock().now().to_msg()
                    msg.frame_id = str(seq)
                    self.reset_pub.publish(msg)
                    deadline = time.monotonic() + attempt_timeout_s
                    while (self._reset_answer is None
                           and time.monotonic() < deadline):
                        rclpy.spin_once(self, timeout_sec=0.05)
                    if self._reset_answer is not None:
                        stamp = self._reset_answer.stamp
                        return {"seq": seq, "attempts": attempt,
                                "stamp": [stamp.sec, stamp.nanosec]}
                return None
            finally:
                self._reset_waiting = None

        def publish_initial_pose(self):
            """Re-anchor AMCL at the origin after a simulator reset."""
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.pose.orientation.w = 1.0
            covariance = [0.0] * 36
            covariance[0] = 0.25
            covariance[7] = 0.25
            covariance[35] = 0.06853891945200942
            msg.pose.covariance = covariance
            for _ in range(3):
                self.initialpose_pub.publish(msg)
                self.spin_for(0.3)

        # -- one trial ----------------------------------------------------
        def run_trial(self, goal, timeout_s):
            from action_msgs.msg import GoalStatus

            self.scan_min = None
            self.path_length = 0.0
            self.tf_errors = 0
            self._last_xy = None
            start_pose = self.pose()
            errors = []
            self._tracking = True
            try:
                if not self.client.wait_for_server(timeout_sec=30.0):
                    return judge_trial(
                        goal, "NO_SERVER", 0.0, None, self.scan_min,
                        path_length_m=self.path_length,
                        start_pose=start_pose, tf_errors=self.tf_errors,
                        errors=["navigate_to_pose action server "
                                "unavailable"], timeout_s=timeout_s)
                goal_msg = NavigateToPose.Goal()
                pose = PoseStamped()
                pose.header.frame_id = "map"
                pose.pose.position.x = goal.x
                pose.pose.position.y = goal.y
                pose.pose.orientation.z = math.sin(goal.yaw / 2.0)
                pose.pose.orientation.w = math.cos(goal.yaw / 2.0)
                goal_msg.pose = pose

                wall0 = time.monotonic()
                start_stamp = self._last_scan_stamp_s
                clock_start = self.get_clock().now().nanoseconds / 1e9
                send_future = self.client.send_goal_async(goal_msg)
                while (not send_future.done()
                       and time.monotonic() - wall0 < 30.0):
                    rclpy.spin_once(self, timeout_sec=0.05)
                    self._track_path()
                handle = send_future.result() if send_future.done() else None
                if handle is None or not handle.accepted:
                    end_stamp = self._last_scan_stamp_s
                    clock_end = self.get_clock().now().nanoseconds / 1e9
                    timing = resolve_trial_timing(
                        start_stamp, end_stamp, clock_start, clock_end)
                    errors.extend(timing.notes)
                    return judge_trial(
                        goal, "REJECTED", timing.duration_s, self.pose(),
                        self.scan_min, path_length_m=self.path_length,
                        start_pose=start_pose, tf_errors=self.tf_errors,
                        errors=errors, timeout_s=timeout_s,
                        timing_invalid=timing.invalid_reason,
                        timing=timing.to_dict())
                result_future = handle.get_result_async()
                while (not result_future.done()
                       and time.monotonic() - wall0 < timeout_s):
                    rclpy.spin_once(self, timeout_sec=0.05)
                    self._track_path()
                end_stamp = self._last_scan_stamp_s
                clock_end = self.get_clock().now().nanoseconds / 1e9
                timing = resolve_trial_timing(
                    start_stamp, end_stamp, clock_start, clock_end)
                errors.extend(timing.notes)
                if result_future.done():
                    code = result_future.result().status
                    status = {
                        GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
                        GoalStatus.STATUS_ABORTED: "ABORTED",
                        GoalStatus.STATUS_CANCELED: "CANCELED",
                    }.get(code, f"STATUS_{code}")
                else:
                    status = "TIMEOUT"
                    cancel_future = handle.cancel_goal_async()
                    end = time.monotonic() + 5.0
                    while (not cancel_future.done()
                           and time.monotonic() < end):
                        rclpy.spin_once(self, timeout_sec=0.05)
                duration = timing.duration_s
                if duration is not None:
                    duration = round(duration, 2)
                # Settle, then read the final pose (retry briefly).
                self.spin_for(2.0)
                final_pose = None
                for _ in range(20):
                    final_pose = self.pose()
                    if final_pose is not None:
                        break
                    self.spin_for(0.25)
                return judge_trial(
                    goal, status, duration, final_pose,
                    self.scan_min, path_length_m=round(self.path_length, 3),
                    start_pose=start_pose, tf_errors=self.tf_errors,
                    errors=errors, timeout_s=timeout_s,
                    timing_invalid=timing.invalid_reason,
                    timing=timing.to_dict())
            finally:
                self._tracking = False

    rclpy.init()
    node = VerifyNav2()
    trials = []
    run_errors = []
    setup = {"reset_between_trials": bool(args.reset)}
    try:
        if not args.skip_lifecycle_wait:
            states = node.wait_lifecycle_active(args.startup_timeout)
            setup["lifecycle_states"] = states
            if not all(s == "active" for s in states.values()):
                run_errors.append(
                    "Nav2 lifecycle nodes not all active: "
                    + ", ".join(f"{k}={v}" for k, v in states.items()
                                 if v != "active"))
        if not run_errors:
            converged, start_pose = node.wait_converged(args.startup_timeout)
            setup["amcl_converged"] = converged
            setup["start_pose"] = _pose_dict(start_pose)
            if not converged:
                run_errors.append(
                    "AMCL did not settle (map -> base_link TF missing "
                    "or unsteady)")
        sequence = goal_sequence(args.repeats, names)
        if not run_errors:
            for index, goal in enumerate(sequence, start=1):
                reset_record = None
                if args.reset:
                    reset_record = node.request_reset()
                    if reset_record is None:
                        run_errors.append(
                            f"trial {index}: /sim/reset gave no response")
                        break
                    node.publish_initial_pose()
                    converged, _ = node.wait_converged(60.0)
                    if not converged:
                        run_errors.append(
                            f"trial {index}: AMCL did not settle "
                            "after the reset")
                        break
                print(f"trial {index}/{len(sequence)}: {goal.name} "
                      f"({goal.x}, {goal.y}, yaw {goal.yaw:.3f})",
                      flush=True)
                try:
                    trial = node.run_trial(goal, args.timeout)
                except KeyboardInterrupt:
                    run_errors.append(f"trial {index}: interrupted")
                    break
                trial.index = index
                trial.reset = reset_record
                trials.append(trial)
                print(f"  -> {trial.status}, success={trial.success}",
                      flush=True)
    finally:
        judgement = judge_run(trials, args.min_successes)
        payload = dump_results(args.output, trials, judgement, setup,
                               run_errors)
        summary = format_summary(payload)
        with open(summary_path, "w", encoding="utf-8") as f:
            f.write(summary)
        print(summary, end="")
        print(f"wrote {args.output} and {summary_path}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if payload["overall"]["ok"]:
        return 0
    if payload["overall"]["invalid"]:
        return 2
    return 1


if __name__ == "__main__":
    sys.exit(main())
