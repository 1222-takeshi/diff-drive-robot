"""Verify Sim Cam arrival trials with the lightweight go-to-goal (Issue #146).

Judges a sequence of go-to-goal goals against the arrival criteria
pre-registered in docs/roadmap.md ("Sim Cam verification
pre-registration", item 3, fixed 2026-11-28 before any result was
seen; the criteria are not loosened after seeing results):

- goals G1 (1.2, 1.2, yaw 0), G2 (-1.2, 1.0, yaw pi/2) and
  G3 (-1.0, -1.2, yaw pi), in map coordinates with the room centre
  as the origin, are sent in order to /go_to_goal/goal, repeated
  3 times each (9 trials by default);
- one trial succeeds when the controller reports "done" within
  120 s and the final pose, judged against the simulator ground
  truth /sim/truth, is within 0.15 m and 0.20 rad of the goal;
- the run passes when at least 8 of the trials succeed and no
  trial touches a wall; a touch is an ultrasonic minimum range
  below 0.05 m during the trial. The contact input is the
  ultrasonic model (the three Range topics /sonar/front,
  /sonar/front_left and /sonar/front_right), replacing the /scan
  minimum the Nav2 verification (verify_nav2.py) used; the
  0.05 m threshold is unchanged from the registered /scan
  criterion.

The controller's own "done" is only the arrival signal: the
verdict always follows the registered ruler above (truth pose,
time limit, contact), never the controller's self-report alone
(see docs/sim-cam-go-to-goal.md).

A trial's duration is measured on the /sim/truth header stamps
(the last stamp before the goal is published and the last one
when the terminal status arrives): the same sim time base as
/clock, but on a stream whose flow is a readiness precondition
of the run. The node clock is recorded as a cross-check only;
with use_sim_time it reads 0 until the first /clock message has
been processed, which once turned a real 10.7 s arrival into a
bogus 460.2 s duration and a false failure (2026-11-29 filming
session, see resolve_trial_timing). A trial whose timing cannot
be trusted is recorded as measurement-invalid instead: it is
neither a success nor a criteria failure, the run reports
OVERALL: INVALID and the arrival phase is re-run.

Per trial the tool records the controller status, the duration,
the path length along the ground truth, the final pose error, the
ultrasonic minimum and the contact events; the full truth pose
series of every trial goes to a CSV sidecar in the
record_truth.py column shape with a leading trial column. The
judgement core (goal table, pose errors, sonar tracking, truth
tracking, contact check, per-trial and overall judgement, result
payload and summary text) does not depend on ROS, so it can be
unit-tested anywhere. Only main() imports rclpy and the message
packages, and only when the tool is run.

The trials assume an already-mapped state: the RTAB-Map node and
the synthetic grid from the mapping phase (Issue #145) must still
be running in the same session, because the synthetic grid node
cannot reload a saved grid. The formal session is described in
docs/sim-cam-arrival-verification.md; run_arrival.sh runs this
phase inside the container.

With --scenario <name|path> the goal sequence comes from one of
the additional scenarios registered in
docs/sim-cam-extra-scenarios.md (Issue #182, fixed 2026-11-29
before any result was seen): scenario A scores the same G1/G2/G3
rounds and appends the unscored constraint-check goal C1 after
them; scenario B scores its 9-leg tour repeated 3 times (27
trials, at least 24 successes: the registered 8/9 rate at the
larger trial count). The per-trial ruler (120 s, 0.15 m /
0.20 rad, wall contact) is the registered one in both cases.
The constraint-check trial is recorded separately with its own
establishment rule and never enters the scored verdict.

CLI (in a ROS 2 environment, with DDPlayer, ddr_bringup
sim.launch.py, ddr_navigation rtabmap_sim.launch.py,
synthetic_grid_sim.launch.py and go_to_goal_sim.launch.py
running):

    python3 -m tools.sim_eval.verify_arrival arrival_result.json \
        [--summary arrival_result.txt] \
        [--truth-csv arrival_truth.csv] [--goals G1,G2,G3] \
        [--repeats 3] [--min-successes 8] [--timeout 120] \
        [--startup-timeout 60] [--scenario NAME]

The results are written as JSON plus a plain-text summary; the
summary is also printed. The exit code is 0 on overall PASS, 1 on
overall FAIL, 2 on a usage or environment error (a run with a
measurement-invalid trial also exits 2: it produced no verdict
and is re-run, not failed).
"""

from __future__ import annotations

import csv
import json
import math
import os
import sys
from dataclasses import dataclass, field
from typing import Optional

# Fixed verification criteria (docs/roadmap.md, Sim Cam
# pre-registration item 3). These values are the registered
# pass/fail criteria; do not loosen them after a run.
GOAL_TIMEOUT_S = 120.0
POS_TOLERANCE_M = 0.15
YAW_TOLERANCE_RAD = 0.20
CONTACT_RANGE_M = 0.05
DEFAULT_REPEATS = 3
DEFAULT_MIN_SUCCESSES = 8

# Slack for the timing consistency checks in
# resolve_trial_timing: the ground-truth stamp duration, the
# node-clock duration and the tracked truth window must agree
# within this much for a measured duration to be trusted.
TIMING_SLACK_S = 5.0

# The ultrasonic model topics (the go_to_goal node's sonar_topics
# in the sim configuration). Contact is judged on their minimum.
SONAR_TOPICS = ("/sonar/front", "/sonar/front_left",
                "/sonar/front_right")

STATUS_DONE = "DONE"
STATUS_TIMEOUT = "TIMEOUT"

# Controller states on /go_to_goal/status (go_to_goal_core.py).
CONTROLLER_ACTIVE_STATES = ("align", "drive", "final_align",
                            "blocked", "estop")
CONTROLLER_TERMINAL_STATES = ("done", "timeout")

# /go_to_goal/status is an unstamped std_msgs/String. Transition
# records therefore carry the latest /sim/truth header stamp the
# driver had received when the status callback ran: the same sim
# time base as the trial, but an observation time, not the
# controller's exact internal transition time. No truth stamp yet
# means null; wall and node clocks are never substituted.
STATUS_TRANSITION_TIME_SOURCE = (
    "latest /sim/truth header stamp received before the "
    "/go_to_goal/status callback; null when none had been received")


def collapse_status_transitions(messages):
    """Transition records from (state, sim_time) receipt pairs.

    Consecutive repeats of one state are one transition, timed by
    its first message, so the states match the existing name-only
    status history exactly.
    """
    transitions = []
    for state, sim_time in messages:
        if transitions and transitions[-1]["state"] == state:
            continue
        transitions.append({"state": state, "sim_time": sim_time})
    return transitions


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

    `names` selects a subset by goal name (the canonical G1, G2,
    G3 order is kept); None selects all goals.
    """
    selected = [g for g in GOALS if names is None or g.name in names]
    return [goal for _ in range(repeats) for goal in selected]


# --- Additional scenarios (docs/sim-cam-extra-scenarios.md) ------

def load_scenario(path):
    """Load a scenario definition YAML (tools/sim_eval/scenarios/)."""
    import yaml

    try:
        with open(path, encoding="utf-8") as f:
            scenario = yaml.safe_load(f)
    except yaml.YAMLError as exc:
        raise ValueError(f"{path}: invalid YAML: {exc}") from exc
    if not isinstance(scenario, dict) or "scenario" not in scenario:
        raise ValueError(f"{path}: not a scenario definition")
    return scenario


def scenario_file(name_or_path):
    """Resolve a scenario name or path to its YAML file.

    A path that exists is used as-is; otherwise the name is
    looked up in the scenarios directory next to this file.
    """
    if os.path.exists(name_or_path):
        return name_or_path
    filename = (name_or_path if name_or_path.endswith(".yaml")
                else name_or_path + ".yaml")
    candidate = os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "scenarios",
        filename)
    if os.path.exists(candidate):
        return candidate
    raise ValueError(f"scenario not found: {name_or_path}")


@dataclass
class ArrivalPlan:
    """The trial plan of one registered additional scenario."""

    goals: list  # scored goals, in trial order
    constraint_goal: Optional[Goal]  # unscored, run last (or None)
    min_successes: int


def arrival_plan(scenario):
    """Build the ArrivalPlan of a registered scenario.

    Scenario A lists the registered goal names and rounds (the
    G1/G2/G3 table above) plus a constraint-check goal; scenario
    B lists tour legs and a tour count. The required successes
    keep the registered 8/9 rate at the scenario's trial count
    (9 trials -> 8, 27 trials -> 24).
    """
    arrival = scenario.get("arrival") or {}
    if "legs" in arrival:
        legs = [Goal(str(leg["name"]), float(leg["x"]),
                     float(leg["y"]), float(leg["yaw"]))
                for leg in arrival["legs"]]
        goals = [leg for _ in range(int(arrival.get("tours", 1)))
                 for leg in legs]
    else:
        names = arrival.get("goals") or [g.name for g in GOALS]
        unknown = [n for n in names if n not in GOALS_BY_NAME]
        if unknown:
            raise ValueError(
                f"scenario names unknown goals: {unknown}")
        goals = goal_sequence(
            int(arrival.get("repeats", DEFAULT_REPEATS)), names)
    constraint = None
    if "constraint_goal" in arrival:
        c = arrival["constraint_goal"]
        constraint = Goal(str(c["name"]), float(c["x"]),
                          float(c["y"]), float(c["yaw"]))
    total = len(goals)
    return ArrivalPlan(goals=goals, constraint_goal=constraint,
                       min_successes=total - total // 9)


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


def contact_seen(min_sonar_m):
    """True when a trial's ultrasonic minimum means a wall touch.

    No finite sonar sample (None) is not a touch by itself; the
    trial then has no contact evidence either way.
    """
    return min_sonar_m is not None and min_sonar_m < CONTACT_RANGE_M


class SonarTracker:
    """Accumulate the ultrasonic samples of one trial (ROS-free).

    Only finite ranges carry obstacle information: +inf is the
    model's no-return value and NaN is invalid, so both are
    ignored for the minimum and for contact events, mirroring the
    controller's own emergency-stop input handling. A contact
    event is recorded when a topic's range drops below the
    contact threshold while it was not already below it.
    """

    def __init__(self, topics=SONAR_TOPICS,
                 contact_range_m=CONTACT_RANGE_M):
        self.topics = tuple(topics)
        self.contact_range_m = contact_range_m
        self.reset()

    def reset(self):
        self._min_range_m = None
        self._below = {}
        self.contact_events = []

    def feed(self, topic, range_m, t_s):
        """Record one sample; True when it starts a contact event."""
        if range_m is None or not math.isfinite(range_m):
            return False
        if self._min_range_m is None or range_m < self._min_range_m:
            self._min_range_m = range_m
        if range_m < self.contact_range_m:
            if not self._below.get(topic, False):
                self._below[topic] = True
                self.contact_events.append(
                    {"t_s": t_s, "topic": topic, "range_m": range_m})
                return True
        else:
            self._below[topic] = False
        return False

    @property
    def min_range_m(self):
        return self._min_range_m

    @property
    def contact(self):
        return contact_seen(self._min_range_m)


class TruthTrack:
    """Accumulate the /sim/truth samples of one trial (ROS-free).

    Samples are (sec, nanosec, x, y, yaw) in receipt order, the
    record_truth.py sample shape; the path length accumulates the
    planar distance between consecutive samples.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.samples = []
        self.path_length_m = 0.0

    def feed(self, sec, nanosec, x, y, yaw):
        if self.samples:
            _, _, px, py, _ = self.samples[-1]
            self.path_length_m += math.hypot(x - px, y - py)
        self.samples.append((int(sec), int(nanosec), float(x),
                             float(y), float(yaw)))

    @property
    def first_stamp_s(self):
        """Sim time (float seconds) of the first sample, or None."""
        if not self.samples:
            return None
        sec, nanosec, *_ = self.samples[0]
        return sec + nanosec / 1e9

    @property
    def last_stamp_s(self):
        """Sim time (float seconds) of the last sample, or None."""
        if not self.samples:
            return None
        sec, nanosec, *_ = self.samples[-1]
        return sec + nanosec / 1e9

    @property
    def start_pose(self):
        if not self.samples:
            return None
        _, _, x, y, yaw = self.samples[0]
        return (x, y, yaw)

    @property
    def final_pose(self):
        if not self.samples:
            return None
        _, _, x, y, yaw = self.samples[-1]
        return (x, y, yaw)

    def csv_rows(self, trial_index):
        """CSV rows for dump_truth_csv, tagged with the trial."""
        return [[trial_index, sec, nanosec, x, y, yaw]
                for sec, nanosec, x, y, yaw in self.samples]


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


def resolve_trial_timing(start_stamp_s, end_stamp_s, truth_span_s,
                         clock_start_s, clock_end_s):
    """Decide one trial's duration from the available sim times.

    The primary basis is the ground-truth header stamps: the
    last /sim/truth stamp before the goal was published and the
    last one when the controller reported its terminal state.
    They are the same sim time base as /clock (both come from
    the simulator's fixed-step clock) but travel on a stream
    whose flow is a readiness precondition of the run, so the
    start stamp is tied to the goal publish by construction.

    The node clock is only a cross-check. With use_sim_time it
    reads 0 until the first /clock message has been processed,
    and the readiness wait does not cover the clock: in the
    2026-11-29 filming session the start read still returned 0
    after the mapped stack was up, so the duration came out as
    the end clock reading itself (460.2 s) for an arrival the
    truth stamps and the controller log both put at about
    10.7 s, and the trial was recorded as a failure. A start
    clock reading of 0 therefore only disqualifies the clock,
    never the trial.

    A measurement that cannot be trusted on either basis is
    reported as invalid (invalid_reason set) rather than as a
    long duration: the run then calls for a re-run instead of
    recording a false failure against the registered criteria.
    """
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
            "ground-truth stamps for the trial start or end are "
            "unavailable, so no sim-time duration can be tied to "
            "the goal")
    duration = end_stamp_s - start_stamp_s
    if duration < 0.0:
        return invalid(
            f"ground-truth stamps run backwards over the trial "
            f"({start_stamp_s:.2f} s to {end_stamp_s:.2f} s)")
    if (truth_span_s is not None
            and duration > truth_span_s + TIMING_SLACK_S):
        return invalid(
            f"duration {duration:.2f} s exceeds the tracked "
            f"ground-truth window of {truth_span_s:.2f} s; the "
            "start stamp cannot belong to this trial")
    if (clock_duration is not None
            and abs(clock_duration - duration) > TIMING_SLACK_S):
        return invalid(
            f"the node clock ({clock_duration:.2f} s) and the "
            f"ground-truth stamps ({duration:.2f} s) disagree "
            "on the trial duration")
    return TrialTiming(
        duration_s=duration, source="truth stamps", notes=notes,
        start_stamp_s=start_stamp_s, end_stamp_s=end_stamp_s,
        clock_start_s=clock_start_s, clock_end_s=clock_end_s)


def dump_truth_csv(path, rows):
    """Write the truth series CSV; returns the sample count.

    The columns extend the record_truth.py shape
    (sec,nanosec,x,y,yaw) with a leading trial index so one file
    holds the whole run.
    """
    with open(path, "w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["trial", "sec", "nanosec", "x", "y", "yaw"])
        writer.writerows(rows)
    return len(rows)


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
    min_sonar_m: Optional[float] = None
    contact: bool = False
    contact_events: list = field(default_factory=list)
    truth_samples: int = 0
    errors: list = field(default_factory=list)
    success: bool = False
    reasons: list = field(default_factory=list)
    index: int = 0
    valid: bool = True
    timing: Optional[dict] = None
    constraint: bool = False
    constraint_established: Optional[bool] = None
    status_history: list = field(default_factory=list)
    status_transitions: list = field(default_factory=list)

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
            "min_sonar_m": self.min_sonar_m,
            "contact": self.contact,
            "contact_events": [dict(e) for e in self.contact_events],
            "truth_samples": self.truth_samples,
            "errors": list(self.errors),
            "success": self.success,
            "reasons": list(self.reasons),
            "valid": self.valid,
            "timing": self.timing,
            "constraint": self.constraint,
            "constraint_established": self.constraint_established,
            "status_history": list(self.status_history),
            "status_transitions": [dict(t)
                                   for t in self.status_transitions],
            "status_transition_time_source":
                STATUS_TRANSITION_TIME_SOURCE,
        }


def _pose_dict(pose):
    if pose is None:
        return None
    x, y, yaw = pose
    return {"x": x, "y": y, "yaw": yaw}


def judge_constraint_trial(status, contact):
    """Establishment of the unscored constraint-check trial (C1).

    Registered handling (docs/sim-cam-extra-scenarios.md): the
    check is established when the trial does not reach the goal,
    its final state is the controller's timeout and nothing is
    touched -- the map's occupied cells blocked the straight
    line through the obstacle. Returns (established, reasons);
    the trial is recorded separately and never enters the
    scored verdict.
    """
    reasons = []
    if status == STATUS_DONE:
        reasons.append(
            "the goal was reached (done): the grid did not block "
            "the straight path through the obstacle")
    elif status != STATUS_TIMEOUT:
        reasons.append(
            f"final status is {status}, not {STATUS_TIMEOUT}")
    if contact:
        reasons.append("wall contact during the constraint trial")
    return not reasons, reasons


def judge_trial(goal, status, duration_s, final_pose, min_sonar_m,
                path_length_m=0.0, start_pose=None,
                contact_events=(), truth_samples=0, errors=(),
                timeout_s=GOAL_TIMEOUT_S, timing_invalid=None,
                timing=None, constraint=False, status_history=(),
                status_transitions=()):
    """Judge one trial's raw measurements against the criteria.

    Only the fixed criteria decide success: the controller must
    report DONE, within the time limit, the final truth pose must
    be inside the tolerances, and no wall contact may occur.
    `errors` are recorded notes; they are kept in the record but
    do not change the verdict by themselves.

    `timing_invalid` (from resolve_trial_timing) marks a trial
    whose measurements cannot be trusted: it is recorded as
    measurement-invalid (valid=False), which is neither a success
    nor a criteria failure, and the criteria are not judged on
    untrustworthy input.

    With `constraint=True` the trial is the unscored
    constraint-check goal of an additional scenario: it is not
    judged by the arrival criteria but by
    judge_constraint_trial, and its `reasons` carry that
    establishment reading.
    """
    pos_error_m = yaw_error_rad = None
    if final_pose is not None:
        pos_error_m, yaw_error_rad = pose_error(goal, final_pose)
    contact = contact_seen(min_sonar_m)
    if timing_invalid is not None:
        return TrialResult(
            goal=goal, status=status, duration_s=duration_s,
            path_length_m=path_length_m, start_pose=start_pose,
            final_pose=final_pose, pos_error_m=pos_error_m,
            yaw_error_rad=yaw_error_rad, min_sonar_m=min_sonar_m,
            contact=contact, contact_events=list(contact_events),
            truth_samples=truth_samples, errors=list(errors),
            success=False,
            reasons=[f"measurement invalid: {timing_invalid}"],
            valid=False, timing=timing, constraint=constraint,
            constraint_established=False if constraint else None,
            status_history=list(status_history),
            status_transitions=[dict(t) for t in status_transitions])
    if constraint:
        established, reasons = judge_constraint_trial(status, contact)
        return TrialResult(
            goal=goal, status=status, duration_s=duration_s,
            path_length_m=path_length_m, start_pose=start_pose,
            final_pose=final_pose, pos_error_m=pos_error_m,
            yaw_error_rad=yaw_error_rad, min_sonar_m=min_sonar_m,
            contact=contact, contact_events=list(contact_events),
            truth_samples=truth_samples, errors=list(errors),
            success=False, reasons=reasons, timing=timing,
            constraint=True, constraint_established=established,
            status_history=list(status_history),
            status_transitions=[dict(t) for t in status_transitions])
    reasons = []
    if status != STATUS_DONE:
        reasons.append(
            f"go_to_goal status is {status}, not {STATUS_DONE}")
    if duration_s is None or duration_s > timeout_s:
        reasons.append(
            f"duration {duration_s} s exceeds the {timeout_s:.0f} s "
            "limit")
    if final_pose is None:
        reasons.append("final pose unavailable (/sim/truth)")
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
            f"wall contact: ultrasonic minimum {min_sonar_m:.3f} m "
            f"is below {CONTACT_RANGE_M:.2f} m")
    return TrialResult(
        goal=goal, status=status, duration_s=duration_s,
        path_length_m=path_length_m, start_pose=start_pose,
        final_pose=final_pose, pos_error_m=pos_error_m,
        yaw_error_rad=yaw_error_rad, min_sonar_m=min_sonar_m,
        contact=contact, contact_events=list(contact_events),
        truth_samples=truth_samples, errors=list(errors),
        success=not reasons, reasons=reasons, timing=timing,
        status_history=list(status_history),
        status_transitions=[dict(t) for t in status_transitions])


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
    """Judge the whole run: enough successes and no wall contact.

    A measurement-invalid trial makes the run not-ok without
    making it a criteria failure: the overall record says the
    arrival phase is to be re-run.

    Constraint-check trials (constraint=True) are unscored: they
    are excluded from the success, contact and invalid counts
    and from the trial total.
    """
    scored = [t for t in trials if not t.constraint]
    successes = sum(1 for t in scored if t.success)
    contacts = sum(1 for t in scored if t.contact)
    invalid = sum(1 for t in scored if not t.valid)
    reasons = []
    if invalid:
        reasons.append(
            f"{invalid} trial(s) measurement-invalid; re-run "
            "the arrival phase")
    if successes < min_successes:
        reasons.append(
            f"successes {successes} below the required "
            f"{min_successes}")
    if contacts:
        reasons.append(f"wall contact in {contacts} trial(s)")
    return RunJudgement(ok=not reasons, successes=successes,
                        trials=len(scored), contacts=contacts,
                        min_successes=min_successes, reasons=reasons,
                        invalid=invalid)


def build_payload(trials, judgement, setup=None, run_errors=()):
    """Assemble the JSON payload: criteria, setup, trials, overall."""
    reasons = list(judgement.reasons) + list(run_errors)
    payload = {
        "criteria": {
            "goal_timeout_s": GOAL_TIMEOUT_S,
            "pos_tolerance_m": POS_TOLERANCE_M,
            "yaw_tolerance_rad": YAW_TOLERANCE_RAD,
            "contact_range_m": CONTACT_RANGE_M,
            "contact_source": "ultrasonic minimum range",
            "sonar_topics": list(SONAR_TOPICS),
            "min_successes": judgement.min_successes,
        },
        "setup": setup or {},
        "trials": [t.to_dict() for t in trials],
        "overall": {
            "ok": judgement.ok and not run_errors,
            "successes": judgement.successes,
            "trials": judgement.trials,
            "contacts": judgement.contacts,
            "min_successes": judgement.min_successes,
            "invalid": judgement.invalid,
            "reasons": reasons,
        },
    }
    constraint_trials = [t for t in trials if t.constraint]
    if constraint_trials:
        trial = constraint_trials[0]
        payload["constraint"] = {
            "goal": {"name": trial.goal.name, "x": trial.goal.x,
                     "y": trial.goal.y, "yaw": trial.goal.yaw},
            "status": trial.status,
            "established": trial.constraint_established,
            "contact": trial.contact,
            "reasons": list(trial.reasons),
        }
    return payload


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
    if trial.get("constraint"):
        verdict = ("CONSTR-OK" if trial.get("constraint_established")
                   else "CONSTR-NG")
    elif not trial.get("valid", True):
        verdict = "INVALID"
    else:
        verdict = "PASS" if trial["success"] else "FAIL"
    return (
        f"{trial['index']:>2} {trial['goal']['name']:<4} "
        f"{trial['status']:<10} {_fmt(trial['duration_s'], 2):>7} "
        f"{_fmt(trial['path_length_m']):>7} "
        f"{_fmt(trial['pos_error_m'], 4):>8} "
        f"{_fmt(trial['yaw_error_rad'], 4):>8} "
        f"{_fmt(trial['min_sonar_m']):>8}  {verdict}")


def format_summary(payload):
    """Plain-text summary of a results payload (see build_payload)."""
    criteria = payload["criteria"]
    overall = payload["overall"]
    lines = [
        "Sim Cam arrival verification (Issue #146)",
        f"criteria: DONE within {criteria['goal_timeout_s']:.0f} s, "
        f"final truth pose within {criteria['pos_tolerance_m']:.2f} m "
        f"/ {criteria['yaw_tolerance_rad']:.2f} rad, wall contact = "
        f"ultrasonic minimum below {criteria['contact_range_m']:.2f} m",
        f"trials: {overall['trials']}, successes: "
        f"{overall['successes']} (required "
        f"{overall['min_successes']}), wall contacts: "
        f"{overall['contacts']}",
        "",
        f"{'#':>2} {'goal':<4} {'status':<10} {'time_s':>7} "
        f"{'path_m':>7} {'pos_err':>8} {'yaw_err':>8} {'sonar_min':>8}  "
        "verdict",
    ]
    scenario = (payload.get("setup") or {}).get("scenario")
    if scenario:
        lines.insert(1, f"scenario: {scenario}")
    lines.extend(_summary_row(t) for t in payload["trials"])
    lines.append("")
    if overall.get("invalid"):
        lines.append("OVERALL: INVALID")
    else:
        lines.append(f"OVERALL: {'PASS' if overall['ok'] else 'FAIL'}")
    for reason in overall["reasons"]:
        lines.append(f"  - {reason}")
    if "constraint" in payload:
        constraint = payload["constraint"]
        established = constraint["established"]
        lines.append(
            f"constraint check {constraint['goal']['name']}: "
            f"{'ESTABLISHED' if established else 'NOT ESTABLISHED'} "
            f"(status {constraint['status']}, "
            f"contact {constraint['contact']})")
        for reason in constraint["reasons"]:
            lines.append(f"  - {reason}")
    return "\n".join(lines) + "\n"


def _parse_args(argv):
    import argparse

    parser = argparse.ArgumentParser(
        prog="verify_arrival",
        description="Verify Sim Cam arrival trials with the "
                    "lightweight go-to-goal against the Issue #146 "
                    "criteria.")
    parser.add_argument("output", help="results JSON file to write")
    parser.add_argument("--summary", default=None,
                        help="summary text file (default: the output "
                             "path with a .txt extension)")
    parser.add_argument("--truth-csv", default=None,
                        help="truth series CSV file (default: the "
                             "output path with a _truth.csv suffix)")
    parser.add_argument("--goals", default="G1,G2,G3",
                        help="comma-separated goal names to run "
                             "(default: G1,G2,G3)")
    parser.add_argument("--repeats", type=int, default=DEFAULT_REPEATS,
                        help="rounds over the selected goals "
                             "(default: 3, giving 9 trials)")
    parser.add_argument("--min-successes", type=int, default=None,
                        help="successes required for the run to pass "
                             "(default: 8, or the scenario's "
                             "registered value with --scenario)")
    parser.add_argument("--scenario", default=None,
                        help="registered additional scenario (name "
                             "in tools/sim_eval/scenarios/ or YAML "
                             "path); the goal sequence and the "
                             "required successes come from the "
                             "scenario definition, and --goals / "
                             "--repeats are ignored")
    parser.add_argument("--timeout", type=float, default=GOAL_TIMEOUT_S,
                        help="per-goal trial limit in seconds "
                             "(default: 120, the registered criterion)")
    parser.add_argument("--startup-timeout", type=float, default=60.0,
                        help="seconds to wait for the mapped stack "
                             "and the controller to be ready "
                             "(default: 60)")
    return parser.parse_args(argv)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        args = _parse_args(argv)
    except SystemExit as exc:
        return exc.code if isinstance(exc.code, int) else 2
    plan = None
    if args.scenario:
        try:
            plan = arrival_plan(
                load_scenario(scenario_file(args.scenario)))
        except (OSError, ValueError, KeyError, TypeError) as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2
    names = [n.strip() for n in args.goals.split(",") if n.strip()]
    unknown = [n for n in names if n not in GOALS_BY_NAME]
    if plan is None and (unknown or not names or args.repeats < 1):
        print(f"error: unknown or empty goal selection: {args.goals}",
              file=sys.stderr)
        return 2
    min_successes = args.min_successes
    if min_successes is None:
        min_successes = (plan.min_successes if plan is not None
                         else DEFAULT_MIN_SUCCESSES)
    summary_path = args.summary
    if summary_path is None:
        summary_path = (args.output[:-5] + ".txt"
                        if args.output.endswith(".json")
                        else args.output + ".txt")
    truth_csv_path = args.truth_csv
    if truth_csv_path is None:
        truth_csv_path = (args.output[:-5] + "_truth.csv"
                          if args.output.endswith(".json")
                          else args.output + "_truth.csv")

    try:
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy,
                               QoSProfile, QoSReliabilityPolicy,
                               qos_profile_sensor_data)
        from sensor_msgs.msg import Range
        from std_msgs.msg import String
        import tf2_ros
    except ImportError as exc:
        print(f"error: verify_arrival needs a ROS 2 environment: {exc}",
              file=sys.stderr)
        return 2

    import time

    latched_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        history=QoSHistoryPolicy.KEEP_LAST, depth=1)

    def yaw_of(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    class VerifyArrival(Node):
        def __init__(self):
            super().__init__(
                "verify_arrival",
                parameter_overrides=[
                    Parameter("use_sim_time", Parameter.Type.BOOL, True)])
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(
                self.tf_buffer, self)
            self.status = None
            self._status_messages = []
            self.last_truth_pose = None
            self._last_truth_stamp_s = None
            self._truth_wall = None
            self._sonar_counts = {t: 0 for t in SONAR_TOPICS}
            self.sonar = SonarTracker()
            self.truth = TruthTrack()
            self._tracking = False
            self.create_subscription(
                PoseStamped, "/sim/truth", self._on_truth, 100)
            for topic in SONAR_TOPICS:
                self.create_subscription(
                    Range, topic,
                    lambda msg, topic=topic: self._on_range(msg, topic),
                    qos_profile_sensor_data)
            self.create_subscription(
                String, "/go_to_goal/status", self._on_status,
                latched_qos)
            self.goal_pub = self.create_publisher(
                PoseStamped, "/go_to_goal/goal", 10)

        # -- inputs ------------------------------------------------
        def _sim_now(self):
            return self.get_clock().now().nanoseconds / 1e9

        def _on_truth(self, msg):
            stamp = msg.header.stamp
            pose = (msg.pose.position.x, msg.pose.position.y,
                    yaw_of(msg.pose.orientation))
            self.last_truth_pose = pose
            self._last_truth_stamp_s = (stamp.sec
                                        + stamp.nanosec / 1e9)
            self._truth_wall = time.monotonic()
            if self._tracking:
                self.truth.feed(stamp.sec, stamp.nanosec, *pose)

        def _on_range(self, msg, topic):
            self._sonar_counts[topic] += 1
            if self._tracking:
                # Contact events are stamped on the truth time
                # base; the node clock is not trusted for timing
                # (see resolve_trial_timing).
                t_s = self._last_truth_stamp_s
                self.sonar.feed(topic, msg.range,
                                t_s if t_s is not None
                                else self._sim_now())

        def _on_status(self, msg):
            self.status = msg.data
            self._status_messages.append(
                (msg.data, self._last_truth_stamp_s))

        # -- helpers -----------------------------------------------
        def tf_pose(self):
            """Current map -> base_link pose as (x, y, yaw), or None."""
            try:
                t = self.tf_buffer.lookup_transform(
                    "map", "base_link", rclpy.time.Time())
            except Exception:  # noqa: BLE001 - any TF failure = no pose
                return None
            tr = t.transform.translation
            return (tr.x, tr.y, yaw_of(t.transform.rotation))

        def spin_for(self, seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.05)

        def wait_ready(self, timeout_s):
            """Wait until the mapped stack and controller are usable.

            Returns a dict of the individual readiness conditions;
            ready means the go_to_goal node is up (goal subscriber
            and a latched status), the ground truth and all three
            ultrasonic topics are flowing, and the map -> base_link
            TF the controller drives on exists.
            """
            ready = {"goal_subscriber": False, "status": False,
                     "truth": False, "sonar": False, "tf": False}
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
                ready["goal_subscriber"] = (
                    self.count_subscribers("/go_to_goal/goal") > 0)
                ready["status"] = self.status is not None
                ready["truth"] = (
                    self._truth_wall is not None
                    and time.monotonic() - self._truth_wall < 2.0)
                ready["sonar"] = all(
                    count > 0 for count in self._sonar_counts.values())
                ready["tf"] = self.tf_pose() is not None
                if all(ready.values()):
                    break
            return ready

        # -- one trial ----------------------------------------------
        def _publish_goal(self, goal):
            msg = PoseStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = goal.x
            msg.pose.position.y = goal.y
            msg.pose.orientation.z = math.sin(goal.yaw / 2.0)
            msg.pose.orientation.w = math.cos(goal.yaw / 2.0)
            self.goal_pub.publish(msg)

        def run_trial(self, goal, timeout_s, constraint=False):
            self.sonar.reset()
            self.truth.reset()
            errors = []
            self._tracking = True
            try:
                # The trial's time base is the ground-truth
                # stamp stream: the last stamp received before
                # the goal is published and the last one when
                # the terminal status arrives. The node clock is
                # recorded only as a cross-check; it reads 0
                # until the first /clock has been processed,
                # which the readiness wait does not cover (see
                # resolve_trial_timing).
                start_stamp = self._last_truth_stamp_s
                clock_start = self._sim_now()
                wall0 = time.monotonic()
                # The status topic is latched, so self.status may
                # still hold the previous trial's terminal state.
                # Only status messages received after this publish
                # describe the new goal; count them to tell the
                # fresh states from the stale latched one.
                baseline = len(self._status_messages)
                self._publish_goal(goal)
                accepted = False
                republished = 0
                terminal = None
                # The controller's own timeout fires at the trial
                # limit on its clock; allow a grace period for the
                # terminal status to arrive before imposing one.
                deadline = wall0 + timeout_s + 10.0
                while time.monotonic() < deadline:
                    rclpy.spin_once(self, timeout_sec=0.05)
                    if len(self._status_messages) == baseline:
                        if (republished < 3
                                and time.monotonic() - wall0
                                > 3.0 * (republished + 1)):
                            # No fresh state at all: the goal was
                            # probably published before discovery
                            # settled. Publish it again.
                            self._publish_goal(goal)
                            republished += 1
                        continue
                    status = self.status
                    if status in CONTROLLER_ACTIVE_STATES:
                        accepted = True
                    elif status == "done":
                        terminal = STATUS_DONE
                        break
                    elif status == "timeout":
                        terminal = STATUS_TIMEOUT
                        break
                transitions = collapse_status_transitions(
                    self._status_messages[baseline:])
                history = [t["state"] for t in transitions]
                if terminal is None:
                    if not accepted:
                        terminal = "NOT_ACCEPTED"
                        errors.append(
                            "go_to_goal never left idle after the "
                            "goal was published")
                    else:
                        terminal = STATUS_TIMEOUT
                        errors.append(
                            "controller reported no terminal status "
                            "within the trial limit plus grace")
                end_stamp = self._last_truth_stamp_s
                clock_end = self._sim_now()
                # Settle, then take the final truth pose of the
                # trial (tracking stays on so late samples land).
                self.spin_for(1.0)
                truth_span = None
                if self.truth.samples:
                    truth_span = (self.truth.last_stamp_s
                                  - self.truth.first_stamp_s)
                timing = resolve_trial_timing(
                    start_stamp, end_stamp, truth_span,
                    clock_start, clock_end)
                errors.extend(timing.notes)
                duration = (round(timing.duration_s, 2)
                            if timing.duration_s is not None
                            else None)
                return judge_trial(
                    goal, terminal, duration,
                    self.truth.final_pose, self.sonar.min_range_m,
                    path_length_m=round(self.truth.path_length_m, 3),
                    start_pose=(self.truth.start_pose
                                or self.last_truth_pose),
                    contact_events=self.sonar.contact_events,
                    truth_samples=len(self.truth.samples),
                    errors=errors, timeout_s=timeout_s,
                    timing_invalid=timing.invalid_reason,
                    timing=timing.to_dict(), constraint=constraint,
                    status_history=history,
                    status_transitions=transitions)
            finally:
                self._tracking = False

    rclpy.init()
    node = VerifyArrival()
    trials = []
    truth_rows = []
    run_errors = []
    setup = {"phase": "arrival (same session as the mapping phase)",
             "contact_source": "ultrasonic minimum range"}
    try:
        ready = node.wait_ready(args.startup_timeout)
        setup["ready"] = ready
        if not all(ready.values()):
            run_errors.append(
                "environment not ready: "
                + ", ".join(k for k, v in ready.items() if not v))
        if not run_errors and node.status not in ("idle", "done"):
            run_errors.append(
                f"go_to_goal is mid-goal (status {node.status}); "
                "refusing to start the trials")
        setup["controller_status_at_start"] = node.status
        if plan is not None:
            setup["scenario"] = args.scenario
            sequence = [(goal, False) for goal in plan.goals]
            if plan.constraint_goal is not None:
                sequence.append((plan.constraint_goal, True))
        else:
            sequence = [(goal, False)
                        for goal in goal_sequence(args.repeats, names)]
        if not run_errors:
            for index, (goal, is_constraint) in enumerate(
                    sequence, start=1):
                label = (" (constraint check, unscored)"
                         if is_constraint else "")
                print(f"trial {index}/{len(sequence)}: {goal.name} "
                      f"({goal.x}, {goal.y}, yaw {goal.yaw:.3f})"
                      f"{label}",
                      flush=True)
                try:
                    trial = node.run_trial(
                        goal, args.timeout, constraint=is_constraint)
                except KeyboardInterrupt:
                    run_errors.append(f"trial {index}: interrupted")
                    break
                trial.index = index
                trials.append(trial)
                truth_rows.extend(node.truth.csv_rows(index))
                print(f"  -> {trial.status}, success={trial.success}",
                      flush=True)
                node.spin_for(1.0)
    finally:
        judgement = judge_run(trials, min_successes)
        payload = dump_results(args.output, trials, judgement, setup,
                               run_errors)
        dump_truth_csv(truth_csv_path, truth_rows)
        summary = format_summary(payload)
        with open(summary_path, "w", encoding="utf-8") as f:
            f.write(summary)
        print(summary, end="")
        print(f"wrote {args.output}, {summary_path} and "
              f"{truth_csv_path}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if payload["overall"]["ok"]:
        return 0
    # A measurement-invalid run produced no verdict: report it
    # as an environment error (2), not as a criteria failure.
    return 2 if payload["overall"].get("invalid") else 1


if __name__ == "__main__":
    sys.exit(main())
