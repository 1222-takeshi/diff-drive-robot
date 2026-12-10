import contextlib
import io
import json
import re
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from tools.sim_eval import (convert_result_summary,
                            drive_arrival_probe, run_session)
from tools.sim_eval.verify_arrival import Goal, TruthTrack

HERE = Path(__file__).parent
SCENARIOS = HERE / "scenarios"


def all_keys(value):
    if isinstance(value, dict):
        keys = set(value)
        for item in value.values():
            keys |= all_keys(item)
        return keys
    if isinstance(value, list):
        keys = set()
        for item in value:
            keys |= all_keys(item)
        return keys
    return set()


class ProbeDeclaration(unittest.TestCase):
    def test_dynamic_probe_goals(self):
        doc, goals = drive_arrival_probe.load_probe(
            SCENARIOS / "dynamic_probe.yaml")
        self.assertEqual(doc["scenario"], "dynamic_probe")
        self.assertEqual(goals, [
            Goal("P1", 1.2, 0.0, 0.0),
            Goal("P2", 1.2, 1.2, 1.5708),
            Goal("P3", -1.2, 1.2, 3.1416),
            Goal("P4", -1.2, -1.2, -1.5708),
        ])

    def test_dynamic_crossing_probe_goal(self):
        doc, goals = drive_arrival_probe.load_probe(
            SCENARIOS / "dynamic_crossing_probe.yaml")
        self.assertEqual(doc["scenario"], "dynamic_crossing_probe")
        self.assertEqual(goals, [Goal("C1", 1.2, 1.2, 0.7854)])

    def test_scenarios_without_a_probe_are_refused(self):
        # A registered arrival is verify_arrival.py's, and dynamic
        # declares no arrival: the observation driver takes
        # neither, so no criteria-free run can be scored and no
        # scored run can slip past the registered criteria.
        for name in ("obstacles", "house", "dynamic"):
            with self.subTest(name=name):
                with self.assertRaises(ValueError):
                    drive_arrival_probe.load_probe(
                        SCENARIOS / f"{name}.yaml")
                with contextlib.redirect_stderr(io.StringIO()):
                    self.assertEqual(drive_arrival_probe.main(
                        [str(SCENARIOS / f"{name}.yaml"),
                         "arrival_probe_result.json"]), 2)


class ProbeRecord(unittest.TestCase):
    def payload(self):
        truth = TruthTrack()
        truth.feed(330, 0, 0.0, 0.0, 0.0)
        truth.feed(342, 500000000, 1.1, 0.05, 0.1)
        trial = drive_arrival_probe.trial_record(
            1, Goal("P1", 1.2, 0.0, 0.0), "timeout",
            ["align", "drive", "blocked", "timeout"],
            330.0, 342.5, truth,
            status_transitions=[
                {"state": "align", "sim_time": None},
                {"state": "drive", "sim_time": 331.0},
                {"state": "blocked", "sim_time": 335.5},
                {"state": "timeout", "sim_time": 342.5}])
        return drive_arrival_probe.build_payload(
            "dynamic_probe", [trial],
            {"controller_status_at_start": "idle"})

    def test_record_keeps_the_observation(self):
        trial = self.payload()["trials"][0]
        self.assertEqual(trial["controller_status"], "timeout")
        self.assertEqual(trial["controller_status_history"],
                         ["align", "drive", "blocked", "timeout"])
        self.assertEqual(
            [t["state"] for t in trial["controller_status_transitions"]],
            trial["controller_status_history"])
        self.assertIsNone(
            trial["controller_status_transitions"][0]["sim_time"])
        self.assertIn("null when none",
                      trial["controller_status_transition_time_source"])
        self.assertEqual(trial["start_sim_time"], 330.0)
        self.assertEqual(trial["end_sim_time"], 342.5)
        self.assertEqual(trial["duration_sim_sec"], 12.5)
        self.assertEqual(trial["final_truth_pose"],
                         {"x": 1.1, "y": 0.05, "yaw": 0.1})
        self.assertEqual(trial["truth_samples"], 2)
        self.assertEqual(trial["errors"], [])

    def test_record_carries_no_verdict_for_the_converter(self):
        # Issue #331: the probe is not connected to the result
        # summary. The controller's timeout above stays a recorded
        # state; no key of the record is a judgement, and the
        # converter neither classifies nor loads the file.
        payload = self.payload()
        self.assertTrue(payload["observation_only"])
        self.assertEqual(all_keys(payload) & {
            "overall", "overall_pass", "success", "pass", "fail",
            "ok", "status", "contact", "criteria", "verdict"}, set())
        self.assertIsNone(convert_result_summary.classify_payload(payload))
        with TemporaryDirectory() as temp:
            Path(temp, "arrival_probe_result.json").write_text(
                json.dumps(payload), encoding="utf-8")
            self.assertEqual(
                convert_result_summary.load_result_files(temp),
                {"arrival": [], "mapping": [], "odometry": []})


class RunArrivalWiring(unittest.TestCase):
    def test_declaration_keys_the_driver_and_the_recording(self):
        script = (HERE / "run_arrival.sh").read_text(encoding="utf-8")
        self.assertIn("plain|obstacles|house|dynamic|dynamic_probe|"
                      "dynamic_crossing_probe|dynamic_clear", script)
        self.assertNotIn('"$SCENARIO" = "dynamic_clear"', script)
        # plain has no YAML: scored, and no dynamic recording.
        self.assertIn('ARRIVAL_MODE="scored"', script)
        self.assertIn("DYNAMIC_RECORDING=0", script)
        self.assertIn("scenario_def --arrival-mode $RUN/scenario.yaml",
                      script)
        self.assertIn("scenario_def --is-dynamic $RUN/scenario.yaml",
                      script)
        self.assertNotIn('"$SCENARIO" = "dynamic"', script)
        self.assertNotIn('"$SCENARIO" = "dynamic_probe"', script)
        self.assertNotIn('"$SCENARIO" = "dynamic_crossing_probe"',
                         script)
        # A declaration with neither block is refused outright.
        self.assertRegex(
            script,
            re.escape('if [ "$ARRIVAL_MODE" = "none" ]; then')
            + r"[\s\S]*?exit 2")
        # The recording is the declaration's, into its own
        # directory with the declaration and its own log, started
        # before the driver and stopped with INT.
        self.assertIn('if [ "$DYNAMIC_RECORDING" = "1" ]; then', script)
        self.assertIn("mkdir -p $RUN/arrival_dynamic", script)
        self.assertIn(
            "cp $RUN/scenario.yaml $RUN/arrival_dynamic/scenario.yaml",
            script)
        recorder = ("python3 -m tools.sim_eval.record_dynamic "
                    "$RUN/arrival_dynamic/scenario.yaml "
                    "$RUN/arrival_dynamic")
        self.assertIn(recorder, script)
        self.assertIn("$RUN/record_dynamic_arrival.log", script)
        self.assertIn("record_dynamic exited at startup", script)
        self.assertIn("kill -INT $PID_DYNAMIC", script)
        self.assertLess(
            script.index(recorder),
            script.index("python3 -m tools.sim_eval.drive_arrival_probe "
                         "$RUN/scenario.yaml"))
        # Both drivers stay, and the phase record names the one
        # that actually ran.
        self.assertIn('if [ "$ARRIVAL_MODE" = "probe" ]; then', script)
        self.assertIn("tools.sim_eval.verify_arrival", script)
        self.assertIn("arrival_probe_result.json", script)
        self.assertIn("arrival_probe_truth.csv", script)
        self.assertIn("--tool $DRIVER_TOOL", script)
        self.assertIn("--result-file $DRIVER_RESULT_FILE", script)
        self.assertIn("write_run_manifest", script)
        # The session cleanup stops and checks for the probe
        # driver like the other run-script processes.
        components = run_session.RealComponents
        self.assertIn("tools.sim_eval.drive_arrival_probe",
                      components.KILL_PATTERNS)
        self.assertIn("tools.sim_eval.drive_arrival_probe",
                      components.CHECK_PATTERN)
