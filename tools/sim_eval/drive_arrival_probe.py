"""Drive unscored arrival probe goals and record them (Issue #331).

A scenario may declare ``arrival_probe.goals`` instead of a
registered ``arrival`` block (scenario_def.py). This tool sends
those goals in order to /go_to_goal/goal in the session the
mapping phase left running and records, per goal, the controller
states on /go_to_goal/status, the sim times at the start and the
end, and the /sim/truth poses. Observation only: the probe has
no registered criteria, so nothing here judges the robot -- no
contact check, no pose tolerance, no success line, and the JSON
carries no verdict shape the result summary converter handles.
The controller's own ``timeout`` is recorded as the state it
reported, not as a result for the robot.

The declaration reading and the record payload are ROS-free and
unit-tested; only main() imports rclpy. The truth tracking is
verify_arrival.py's, without its judgement.

CLI (in a ROS 2 environment, with the mapping stack and
go_to_goal_sim.launch.py running):

    python3 -m tools.sim_eval.drive_arrival_probe scenario.yaml \
        arrival_probe_result.json \
        [--truth-csv arrival_probe_truth.csv] \
        [--startup-timeout 60] [--goal-wait-limit 150]

Exit code 0 when every declared goal was observed to a terminal
controller state, 2 on usage or input errors and on an execution
that could not be observed to the end (the environment was not
ready, a goal was never accepted, or no terminal state arrived).
The records are written either way once the node is up.
"""

import argparse
import json
import math
import sys

from tools.sim_eval import scenario_def
from tools.sim_eval.verify_arrival import (
    CONTROLLER_ACTIVE_STATES, CONTROLLER_TERMINAL_STATES, SONAR_TOPICS,
    STATUS_TRANSITION_TIME_SOURCE, Goal, TruthTrack,
    collapse_status_transitions, dump_truth_csv)

# Wall-clock bound on waiting for one goal's terminal state: the
# controller's own 120 s sim-time goal timeout plus a grace
# period. An operational bound on the observation, not a
# criterion for the robot.
DEFAULT_GOAL_WAIT_LIMIT_SEC = 150.0
# A goal the controller accepted reports a fresh state at once;
# no fresh state for this long, after republishing, means the
# goal was not accepted.
NO_STATUS_LIMIT_SEC = 15.0


def load_probe(path):
    """Return (declaration, goals) for an arrival_probe scenario."""
    doc = scenario_def.load(path)
    errors = scenario_def.validate(doc)
    if errors:
        raise ValueError(f"{path}: " + "; ".join(errors))
    if scenario_def.arrival_mode(doc) != "probe":
        raise ValueError(
            f"{path}: no arrival_probe declaration to observe")
    goals = [Goal(str(goal["name"]), float(goal["x"]),
                  float(goal["y"]), float(goal["yaw"]))
             for goal in doc["arrival_probe"]["goals"]]
    return doc, goals


def _pose_dict(pose):
    if pose is None:
        return None
    x, y, yaw = pose
    return {"x": x, "y": y, "yaw": yaw}


def trial_record(index, goal, controller_status, status_history,
                 start_sim_time, end_sim_time, truth, errors=(),
                 status_transitions=()):
    """One goal's observation record, without any judgement."""
    duration = None
    if (start_sim_time is not None and end_sim_time is not None
            and end_sim_time >= start_sim_time):
        duration = round(end_sim_time - start_sim_time, 2)
    return {
        "index": index,
        "goal": {"name": goal.name, "x": goal.x, "y": goal.y,
                 "yaw": goal.yaw},
        "controller_status": controller_status,
        "controller_status_history": list(status_history),
        "controller_status_transitions": [dict(t)
                                          for t in status_transitions],
        "controller_status_transition_time_source":
            STATUS_TRANSITION_TIME_SOURCE,
        "start_sim_time": start_sim_time,
        "end_sim_time": end_sim_time,
        "duration_sim_sec": duration,
        "start_truth_pose": _pose_dict(truth.start_pose),
        "final_truth_pose": _pose_dict(truth.final_pose),
        "truth_samples": len(truth.samples),
        "path_length_m": round(truth.path_length_m, 3),
        "errors": list(errors),
    }


def build_payload(scenario, trials, setup=None, errors=()):
    return {
        "scenario": scenario,
        "phase": "arrival_probe",
        "observation_only": True,
        "setup": dict(setup or {}),
        "trials": list(trials),
        "errors": list(errors),
    }


def _parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Drive a scenario's unscored arrival_probe "
                    "goals and record the controller states and "
                    "the truth (observation only).")
    parser.add_argument("scenario", help="scenario declaration YAML")
    parser.add_argument("output", help="observation record JSON")
    parser.add_argument("--truth-csv", default=None,
                        help="truth series CSV file (default: the "
                             "output path with a _truth.csv suffix)")
    parser.add_argument("--startup-timeout", type=float, default=60.0,
                        help="seconds to wait for the mapped stack "
                             "and the controller (default 60)")
    parser.add_argument("--goal-wait-limit", type=float,
                        default=DEFAULT_GOAL_WAIT_LIMIT_SEC,
                        help="wall-clock seconds to wait for one "
                             "goal's terminal controller state "
                             f"(default {DEFAULT_GOAL_WAIT_LIMIT_SEC:.0f})")
    return parser.parse_args(argv)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        args = _parse_args(argv)
    except SystemExit as exc:
        return exc.code if isinstance(exc.code, int) else 2
    if args.startup_timeout <= 0 or args.goal_wait_limit <= 0:
        print("error: timeouts must be positive", file=sys.stderr)
        return 2
    try:
        doc, goals = load_probe(args.scenario)
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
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
        print("error: drive_arrival_probe needs a ROS 2 "
              f"environment: {exc}", file=sys.stderr)
        return 2

    import time

    latched_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        history=QoSHistoryPolicy.KEEP_LAST, depth=1)

    def yaw_of(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    class DriveArrivalProbe(Node):
        def __init__(self):
            super().__init__(
                "drive_arrival_probe",
                parameter_overrides=[
                    Parameter("use_sim_time", Parameter.Type.BOOL, True)])
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(
                self.tf_buffer, self)
            self.status = None
            self._status_messages = []
            self._last_truth_stamp_s = None
            self._truth_wall = None
            self._sonar_counts = {t: 0 for t in SONAR_TOPICS}
            self.truth = TruthTrack()
            self._tracking = False
            self.create_subscription(
                PoseStamped, "/sim/truth", self._on_truth, 100)
            for topic in SONAR_TOPICS:
                self.create_subscription(
                    Range, topic,
                    lambda msg, topic=topic: self._on_range(topic),
                    qos_profile_sensor_data)
            self.create_subscription(
                String, "/go_to_goal/status", self._on_status,
                latched_qos)
            self.goal_pub = self.create_publisher(
                PoseStamped, "/go_to_goal/goal", 10)

        def _on_truth(self, msg):
            stamp = msg.header.stamp
            pose = (msg.pose.position.x, msg.pose.position.y,
                    yaw_of(msg.pose.orientation))
            self._last_truth_stamp_s = stamp.sec + stamp.nanosec / 1e9
            self._truth_wall = time.monotonic()
            if self._tracking:
                self.truth.feed(stamp.sec, stamp.nanosec, *pose)

        def _on_range(self, topic):
            # Readiness only: the probe records no sonar values and
            # makes no contact judgement.
            self._sonar_counts[topic] += 1

        def _on_status(self, msg):
            self.status = msg.data
            self._status_messages.append(
                (msg.data, self._last_truth_stamp_s))

        def _tf_ready(self):
            try:
                self.tf_buffer.lookup_transform(
                    "map", "base_link", rclpy.time.Time())
            except Exception:  # noqa: BLE001 - any TF failure = not ready
                return False
            return True

        def spin_for(self, seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.05)

        def wait_ready(self, timeout_s):
            """The readiness conditions of verify_arrival.py.

            The go_to_goal node is up (a goal subscriber and a
            latched status), the ground truth and all three
            ultrasonic topics are flowing, and the map ->
            base_link TF the controller drives on exists.
            """
            ready = {"goal_subscriber": False, "controller_status": False,
                     "truth": False, "sonar": False, "tf": False}
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
                ready["goal_subscriber"] = (
                    self.count_subscribers("/go_to_goal/goal") > 0)
                ready["controller_status"] = self.status is not None
                ready["truth"] = (
                    self._truth_wall is not None
                    and time.monotonic() - self._truth_wall < 2.0)
                ready["sonar"] = all(
                    count > 0 for count in self._sonar_counts.values())
                ready["tf"] = self._tf_ready()
                if all(ready.values()):
                    break
            return ready

        def _publish_goal(self, goal):
            msg = PoseStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = goal.x
            msg.pose.position.y = goal.y
            msg.pose.orientation.z = math.sin(goal.yaw / 2.0)
            msg.pose.orientation.w = math.cos(goal.yaw / 2.0)
            self.goal_pub.publish(msg)

        def run_trial(self, index, goal, wait_limit_s):
            self.truth.reset()
            self._tracking = True
            try:
                start_stamp = self._last_truth_stamp_s
                wall0 = time.monotonic()
                # The status topic is latched, so self.status may
                # still hold the previous goal's terminal state.
                # Only the messages received after this publish
                # describe the new goal; their count tells the
                # fresh states from the stale latched one.
                baseline = len(self._status_messages)
                self._publish_goal(goal)
                republished = 0
                terminal = None
                while time.monotonic() < wall0 + wait_limit_s:
                    rclpy.spin_once(self, timeout_sec=0.05)
                    fresh = self._status_messages[baseline:]
                    if not fresh:
                        elapsed = time.monotonic() - wall0
                        if (republished < 3
                                and elapsed > 3.0 * (republished + 1)):
                            # No fresh state at all: the goal was
                            # probably published before discovery
                            # settled. Publish it again.
                            self._publish_goal(goal)
                            republished += 1
                        elif elapsed > NO_STATUS_LIMIT_SEC:
                            break
                        continue
                    if fresh[-1][0] in CONTROLLER_TERMINAL_STATES:
                        terminal = fresh[-1][0]
                        break
                transitions = collapse_status_transitions(
                    self._status_messages[baseline:])
                history = [t["state"] for t in transitions]
                errors = []
                if terminal is None:
                    accepted = any(
                        status in CONTROLLER_ACTIVE_STATES
                        or status in CONTROLLER_TERMINAL_STATES
                        for status in history)
                    errors.append(
                        "controller reported no terminal state within "
                        "the wait limit" if accepted else
                        "go_to_goal never left idle after the goal was "
                        "published")
                end_stamp = self._last_truth_stamp_s
                # Settle, then take the final truth pose of the
                # goal (tracking stays on so late samples land).
                self.spin_for(1.0)
                return trial_record(
                    index, goal,
                    terminal or (history[-1] if history else None),
                    history, start_stamp, end_stamp, self.truth,
                    errors, status_transitions=transitions)
            finally:
                self._tracking = False

    rclpy.init()
    node = DriveArrivalProbe()
    trials = []
    truth_rows = []
    run_errors = []
    setup = {"phase": "arrival probe (same session as the mapping "
                      "phase)"}
    try:
        ready = node.wait_ready(args.startup_timeout)
        setup["ready"] = ready
        if not all(ready.values()):
            run_errors.append(
                "environment not ready: "
                + ", ".join(k for k, v in ready.items() if not v))
        if not run_errors and node.status in CONTROLLER_ACTIVE_STATES:
            run_errors.append(
                f"go_to_goal is mid-goal (controller status "
                f"{node.status}); refusing to start the probe")
        setup["controller_status_at_start"] = node.status
        if not run_errors:
            for index, goal in enumerate(goals, start=1):
                print(f"probe goal {index}/{len(goals)}: {goal.name} "
                      f"({goal.x}, {goal.y}, yaw {goal.yaw:.3f})",
                      flush=True)
                try:
                    trial = node.run_trial(index, goal,
                                           args.goal_wait_limit)
                except KeyboardInterrupt:
                    run_errors.append(f"goal {index}: interrupted")
                    break
                trials.append(trial)
                truth_rows.extend(node.truth.csv_rows(index))
                print(f"  -> controller status "
                      f"{trial['controller_status']}, "
                      f"{trial['truth_samples']} truth samples",
                      flush=True)
                if trial["errors"]:
                    # The controller's state is not established;
                    # sending the next goal would not observe the
                    # declared sequence.
                    break
                node.spin_for(1.0)
    finally:
        payload = build_payload(doc["scenario"], trials, setup,
                                run_errors)
        with open(args.output, "w", encoding="utf-8") as f:
            f.write(json.dumps(payload, indent=2) + "\n")
        dump_truth_csv(truth_csv_path, truth_rows)
        print(f"wrote {args.output} and {truth_csv_path}: "
              f"{len(trials)} goals observed, "
              f"{len(truth_rows)} truth samples")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if run_errors or any(trial["errors"] for trial in trials):
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
