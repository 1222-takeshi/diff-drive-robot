import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from tools.sim_eval import encounter_observation as encounter
from tools.sim_eval import summarize_dynamic

SCENARIO = """\
scenario: encounter_test
actors:
  - name: X1
    kind: box
    size: [0.20, 0.20]
    height: 0.40
    waypoints: [[0.50, 0.0], [0.0, 0.50]]
    speed: 0.15
    mode: once
    start: {type: hidden}
events:
  - name: E_SHOW
    trigger: {type: ego_within, center: [0.1, 0.1], radius: 0.15}
    actions: [{type: show, target: X1}]
arrival_probe:
  goals:
    - {name: C1, x: 1.0, y: 1.0, yaw: 0.5}
"""

TRIAL = {
    "index": 1,
    "goal": {"name": "C1", "x": 1.0, "y": 1.0, "yaw": 0.5},
    "controller_status": "done",
    "controller_status_history": ["drive", "estop", "done"],
    "controller_status_transitions": [
        {"state": "drive", "sim_time": 1.0},
        {"state": "estop", "sim_time": 3.5},
        {"state": "done", "sim_time": 6.0}],
    "start_sim_time": 0.5,
    "end_sim_time": 6.0,
    "errors": [],
}


def keys(value):
    if isinstance(value, dict):
        return set(value).union(*(keys(v) for v in value.values()), set())
    if isinstance(value, list):
        return set().union(*(keys(v) for v in value), set())
    return set()


class Observation(unittest.TestCase):
    def write_run(self, directory, probe=True, footprint=True):
        run = Path(directory)
        dynamic = run / "arrival_dynamic"
        dynamic.mkdir()
        (dynamic / "scenario.yaml").write_text(SCENARIO, encoding="utf-8")
        (dynamic / "events.jsonl").write_text(
            '{"name": "E_SHOW", "sim_time": 2.0, '
            '"trigger": "ego_within", "actions": ["show"]}\n',
            encoding="utf-8")
        (dynamic / "actor_X1.csv").write_text(
            "sec,nanosec,x,y,yaw\n2,0,0.5,0,0\n4,0,0.25,0.25,0\n"
            "6,0,0,0.5,0\n", encoding="utf-8")
        (run / "arrival_probe_truth.csv").write_text(
            "trial,sec,nanosec,x,y,yaw\n1,0,0,0,0,0\n1,6,0,0.5,0.5,0\n",
            encoding="utf-8")
        if probe is not False:
            trials = [TRIAL] if probe is True else probe
            (run / "arrival_probe_result.json").write_text(json.dumps({
                "scenario": "encounter_test", "trials": trials,
                "errors": []}), encoding="utf-8")
        if footprint:
            (dynamic / "footprint_observation.json").write_text(
                json.dumps({"actors": {"X1": {
                    "compared_sample_count": 3,
                    "overlap_or_touch_sample_count": 0,
                    "min_separation_m": 0.1, "sim_time": 4.0}}}),
                encoding="utf-8")
        return run

    def test_declared_observed_and_offsets_without_a_definition(self):
        with TemporaryDirectory() as directory:
            result = encounter.observe(self.write_run(directory))
        self.assertEqual(result["declared"]["actors"][0]["speed"], 0.15)
        self.assertEqual(
            result["declared"]["events"][0]["trigger"]["radius"], 0.15)
        self.assertEqual(
            result["declared"]["arrival_probe_goals"][0]["name"], "C1")
        alignment = result["alignments"][0]
        self.assertEqual(alignment["event_sim_time"], 2.0)
        self.assertEqual(alignment["offsets_sec"]["actor_first_sample"], 0.0)
        self.assertEqual(alignment["offsets_sec"]["actor_last_sample"], 4.0)
        self.assertEqual(
            alignment["offsets_sec"]["footprint_min_separation"], 2.0)
        self.assertEqual(alignment["offsets_sec"]["trial_start"], -1.5)
        self.assertEqual(
            alignment["status_transition_offsets"][1]["offset_sec"], 1.5)
        self.assertFalse(keys(result) & {
            "status", "pass", "fail", "passed", "verdict", "criteria",
            "threshold", "overall_pass", "encounter_established",
            "valid", "invalid"})

    def test_old_record_and_missing_footprint_stay_distinct(self):
        trial = {key: value for key, value in TRIAL.items()
                 if key != "controller_status_transitions"}
        with TemporaryDirectory() as directory:
            result = encounter.observe(self.write_run(
                directory, probe=[trial], footprint=False))
        observed = result["observed"]["arrival_probe"]["trials"][0]
        self.assertIsNone(observed["controller_status_transitions"])
        self.assertEqual(observed["unavailable_items"],
                         ["controller_status_transitions"])
        self.assertIsNone(result["observed"]["footprint"])
        self.assertIn("arrival_dynamic/footprint_observation.json",
                      result["missing_files"])
        self.assertIsNone(result["alignments"][0][
            "status_transition_offsets"])

    def test_empty_trials_differ_from_missing_probe_record(self):
        with TemporaryDirectory() as directory:
            empty = encounter.observe(self.write_run(directory, probe=[]))
        with TemporaryDirectory() as directory:
            missing = encounter.observe(self.write_run(directory, probe=False))
        self.assertTrue(empty["observed"]["arrival_probe"]["record_present"])
        self.assertEqual(empty["observed"]["arrival_probe"]["trials"], [])
        self.assertFalse(
            missing["observed"]["arrival_probe"]["record_present"])
        self.assertIsNone(missing["observed"]["arrival_probe"]["trials"])
        self.assertIn("arrival_probe_result.json", missing["missing_files"])

    def test_inputs_and_existing_summary_are_unchanged(self):
        with TemporaryDirectory() as directory:
            run = self.write_run(directory)
            before = summarize_dynamic.summarize(
                run / "arrival_dynamic", run / "arrival_probe_truth.csv")
            probe = (run / "arrival_probe_result.json").read_text()
            self.assertEqual(encounter.main([str(run)]), 0)
            after = summarize_dynamic.summarize(
                run / "arrival_dynamic", run / "arrival_probe_truth.csv")
            written = json.loads(
                (run / "encounter_observation.json").read_text())
            self.assertEqual(
                (run / "arrival_probe_result.json").read_text(), probe)
        self.assertEqual(before, after)
        self.assertTrue(written["observation_only"])

    def test_protected_outputs_and_non_finite_input_are_refused(self):
        with TemporaryDirectory() as directory:
            run = self.write_run(directory)
            for name in encounter.PROTECTED_OUTPUT_NAMES:
                with self.subTest(name=name):
                    self.assertEqual(encounter.main([
                        str(run), "--out", str(run / name)]), 2)
            (run / "arrival_probe_result.json").write_text(
                '{"trials": [{"index": 1, "start_sim_time": NaN}]}')
            self.assertEqual(encounter.main([str(run)]), 2)


if __name__ == "__main__":
    unittest.main()
