import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from convert_result_summary import (  # noqa: E402
    arrival_status,
    build_run,
    build_summary,
    choose_canonical,
    eval_status,
    manifest_phase_index,
)


def write_json(directory, name, payload):
    with open(os.path.join(directory, name), "w", encoding="utf-8") as f:
        json.dump(payload, f)


def arrival_payload(ok=True, invalid=0, scenario="obstacles",
                    constraint_established=None):
    trials = [{"index": 1, "success": ok, "valid": True,
               "constraint": False, "constraint_established": None}]
    if constraint_established is not None:
        trials.append({"index": 2, "success": False, "valid": True,
                       "constraint": True,
                       "constraint_established": constraint_established})
    setup = {"phase": "arrival (same session as the mapping phase)"}
    if scenario is not None:
        setup["scenario"] = scenario
    return {
        "criteria": {"min_successes": 8, "pos_tolerance_m": 0.15},
        "setup": setup,
        "trials": trials,
        "overall": {"ok": ok, "successes": 9, "trials": 9, "contacts": 0,
                    "min_successes": 8, "invalid": invalid, "reasons": []},
    }


def mapping_scenario_payload(overall_pass=False):
    return {
        "scenario": "obstacles",
        "checks": {"reproduction": overall_pass},
        "overall_pass": overall_pass,
        "targets": {
            "east": {"occupied": 82, "total": 82, "rate": 1.0},
            "A1": {"occupied": 20, "total": 28, "rate": 20 / 28},
        },
        "records": {},
    }


def mapping_plain_payload(overall_pass=True):
    return {
        "checks": {"wall_reproduction": overall_pass},
        "overall_pass": overall_pass,
        "loop_closures": {"total": 5},
        "final_pose": {},
        "wall_reproduction": {"east": 0.9, "west": 0.8,
                              "north": 1.0, "south": 0.85},
        "processing_time": {},
    }


def odom_payload(overall_pass=None):
    return {
        "counts": {"odom": 10, "truth": 10, "matched": 10,
                   "excluded": 0, "used": 10},
        "anchor": {},
        "exclusions": {},
        "errors": {"pos_max": 0.05, "pos_rms": 0.02, "pos_mean": 0.01,
                   "yaw_max": 0.1, "yaw_rms": 0.04, "yaw_mean": 0.03,
                   "final_pos": 0.03, "final_yaw": 0.05},
        "checks": {},
        "overall_pass": overall_pass,
    }


class TestArrivalStatus(unittest.TestCase):
    def test_invalid_wins_over_ok(self):
        # Case A: invalid first, regardless of overall.ok.
        self.assertEqual(arrival_status({"ok": True, "invalid": 1}),
                         ("invalid", "overall.invalid"))
        self.assertEqual(arrival_status({"ok": False, "invalid": 2}),
                         ("invalid", "overall.invalid"))

    def test_pass_and_fail(self):
        self.assertEqual(arrival_status({"ok": True, "invalid": 0}),
                         ("pass", "overall.ok"))
        self.assertEqual(arrival_status({"ok": False, "invalid": 0}),
                         ("fail", "overall.ok"))

    def test_unreadable_block(self):
        self.assertIsNone(arrival_status({"invalid": 0}))
        self.assertIsNone(arrival_status({}))


class TestEvalStatus(unittest.TestCase):
    def test_three_way(self):
        self.assertEqual(eval_status({"overall_pass": True}), "pass")
        self.assertEqual(eval_status({"overall_pass": False}), "fail")
        self.assertEqual(eval_status({"overall_pass": None}), "unjudged")


class TestChooseCanonical(unittest.TestCase):
    def test_fixed_name_beats_derived(self):
        files = ["eval_result.json", "eval_result2.json"]
        self.assertEqual(choose_canonical("mapping", files, {}),
                         "eval_result.json")

    def test_convention_name_beats_established(self):
        files = ["mapping_result.json", "eval_result.json"]
        self.assertEqual(choose_canonical("mapping", files, {}),
                         "mapping_result.json")

    def test_derived_only_is_undecided(self):
        self.assertIsNone(
            choose_canonical("mapping", ["eval_result2.json"], {}))

    def test_manifest_beats_fixed_name(self):
        index = {"mapping": {"file": "eval_result2.json"}}
        files = ["eval_result.json", "eval_result2.json"]
        self.assertEqual(choose_canonical("mapping", files, index),
                         "eval_result2.json")

    def test_manifest_reference_must_exist(self):
        index = {"mapping": {"file": "missing.json"}}
        self.assertEqual(
            choose_canonical("mapping", ["eval_result.json"], index),
            "eval_result.json")


class TestManifestPhaseIndex(unittest.TestCase):
    def test_list_form(self):
        manifest = {"phase_results": [
            {"phase": "mapping", "result_file": "eval_result2.json",
             "exit_code": 1},
            {"phase": "arrival", "tool": "verify_arrival.py",
             "result_file": "arrival_result.json", "exit_code": 0},
        ]}
        index = manifest_phase_index(manifest)
        self.assertEqual(index["mapping"],
                         {"file": "eval_result2.json", "exit_code": 1})
        self.assertEqual(index["arrival"],
                         {"file": "arrival_result.json", "exit_code": 0})

    def test_dict_form_and_tool_match(self):
        manifest = {"phase_results": {
            "odom": {"tool": "eval_odom.py", "file": "odom_result.json",
                     "exit_code": 0},
        }}
        index = manifest_phase_index(manifest)
        self.assertEqual(index["odometry"],
                         {"file": "odom_result.json", "exit_code": 0})

    def test_no_manifest(self):
        self.assertEqual(manifest_phase_index(None), {})


class TestBuildRun(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.run_dir = os.path.join(self.tmp.name, "run-a")
        os.makedirs(self.run_dir)

    def tearDown(self):
        self.tmp.cleanup()

    def assert_required_fields(self, entry):
        run = entry["run"]
        for key in ("run_id", "robot", "repo", "path"):
            self.assertTrue(run.get(key), f"run.{key}")
        evaluation = entry["evaluation"]
        self.assertTrue(evaluation["kind"])
        self.assertTrue(evaluation["tool"]["name"])
        self.assertTrue(evaluation["tool"]["repo"])
        verdict = entry["verdict"]
        self.assertTrue(verdict["status"])
        self.assertTrue(verdict["source"]["file"])
        self.assertTrue(verdict["source"]["field"])
        self.assertTrue(entry["artifacts"])

    def test_scenario_run(self):
        write_json(self.run_dir, "arrival_result.json",
                   arrival_payload(ok=True, constraint_established=True))
        write_json(self.run_dir, "eval_result.json",
                   mapping_scenario_payload(overall_pass=False))
        write_json(self.run_dir, "eval_result2.json",
                   mapping_scenario_payload(overall_pass=False))
        run_block, entries = build_run(self.run_dir)
        self.assertEqual(run_block["run_id"], "run-a")
        self.assertEqual(run_block["scenario"], {"name": "obstacles"})
        self.assertEqual(len(entries), 3)
        for entry in entries:
            self.assert_required_fields(entry)
        by_file = {e["verdict"]["source"]["file"]: e for e in entries}
        arrival = by_file["arrival_result.json"]
        self.assertEqual(arrival["verdict"]["status"], "pass")
        self.assertTrue(arrival["canonical"])
        self.assertEqual(arrival["metrics"]["invalid"], 0)
        self.assertEqual(arrival["metrics"]["constraint_established"], True)
        self.assertEqual(
            arrival["verdict"]["criterion_ref"]["embedded_values"],
            {"min_successes": 8, "pos_tolerance_m": 0.15})
        first = by_file["eval_result.json"]
        second = by_file["eval_result2.json"]
        self.assertEqual(first["verdict"]["status"], "fail")
        self.assertTrue(first["canonical"])
        self.assertFalse(second["canonical"])
        self.assertEqual(first["metrics"]["targets"]["A1"]["rate"], 20 / 28)
        self.assertEqual(first["metrics"]["targets_rate_min"], 20 / 28)
        self.assertIsNone(first["exit_code"])

    def test_plain_run_has_no_scenario(self):
        write_json(self.run_dir, "arrival_result.json",
                   arrival_payload(ok=False, scenario=None))
        write_json(self.run_dir, "eval_result.json",
                   mapping_plain_payload(overall_pass=True))
        run_block, entries = build_run(self.run_dir)
        self.assertNotIn("scenario", run_block)
        by_kind = {e["evaluation"]["kind"]: e for e in entries}
        self.assertEqual(by_kind["arrival"]["verdict"]["status"], "fail")
        mapping = by_kind["mapping"]
        self.assertEqual(mapping["verdict"]["status"], "pass")
        self.assertEqual(mapping["metrics"]["wall_reproduction"]["west"], 0.8)
        self.assertEqual(mapping["metrics"]["wall_reproduction_min"], 0.8)

    def test_invalid_run(self):
        write_json(self.run_dir, "arrival_result.json",
                   arrival_payload(ok=False, invalid=1))
        _run_block, entries = build_run(self.run_dir)
        self.assertEqual(len(entries), 1)
        entry = entries[0]
        self.assertEqual(entry["verdict"]["status"], "invalid")
        self.assertEqual(entry["verdict"]["source"]["field"],
                         "overall.invalid")
        self.assertEqual(entry["metrics"]["invalid"], 1)

    def test_odometry_unjudged(self):
        write_json(self.run_dir, "odom_result.json", odom_payload(None))
        _run_block, entries = build_run(self.run_dir)
        self.assertEqual(len(entries), 1)
        entry = entries[0]
        self.assertEqual(entry["evaluation"]["kind"], "odometry")
        self.assertEqual(entry["verdict"]["status"], "unjudged")
        self.assertTrue(entry["canonical"])
        self.assertEqual(entry["metrics"]["errors"]["pos_max"], 0.05)
        self.assertNotIn("pos_mean", entry["metrics"]["errors"])

    def test_scenario_record_names_a_manual_trial_run(self):
        # The manual S01-S04 procedure saves scenario_record.json
        # (drive_scenario) but no scenario.txt.
        write_json(self.run_dir, "odom_result.json", odom_payload(None))
        write_json(self.run_dir, "scenario_record.json",
                   {"scenario": "S03", "direction": "ccw", "segments": []})
        run_block, _entries = build_run(self.run_dir)
        self.assertEqual(run_block["scenario"], {"name": "S03"})

    def test_scenario_txt_and_manifest_beat_scenario_record(self):
        write_json(self.run_dir, "odom_result.json", odom_payload(None))
        write_json(self.run_dir, "scenario_record.json",
                   {"scenario": "S03"})
        with open(os.path.join(self.run_dir, "scenario.txt"), "w") as f:
            f.write("S01\n")
        run_block, _entries = build_run(self.run_dir)
        self.assertEqual(run_block["scenario"], {"name": "S01"})
        write_json(self.run_dir, "run_manifest.json",
                   {"scenario": {"name": "obstacles"}})
        run_block, _entries = build_run(self.run_dir)
        self.assertEqual(run_block["scenario"], {"name": "obstacles"})

    def test_unusable_scenario_record_gives_no_scenario(self):
        write_json(self.run_dir, "odom_result.json", odom_payload(None))
        path = os.path.join(self.run_dir, "scenario_record.json")
        for text in ("{not json", "[]", '["S01"]', '"S01"', "3", "null",
                     '{"scenario": 3}', '{"scenario": ["S01"]}',
                     '{"scenario": ""}', "{}"):
            with open(path, "w", encoding="utf-8") as f:
                f.write(text)
            run_block, _entries = build_run(self.run_dir)
            self.assertNotIn("scenario", run_block, text)

    def test_missing_phase_makes_no_entry(self):
        write_json(self.run_dir, "arrival_result.json", arrival_payload())
        _run_block, entries = build_run(self.run_dir)
        self.assertEqual([e["evaluation"]["kind"] for e in entries],
                         ["arrival"])

    def test_nav2_result_is_out_of_scope(self):
        write_json(self.run_dir, "nav2_result.json", arrival_payload())
        _run_block, entries = build_run(self.run_dir)
        self.assertEqual(entries, [])

    def test_manifest_supplies_identity_canonical_and_exit_code(self):
        write_json(self.run_dir, "arrival_result.json", arrival_payload())
        write_json(self.run_dir, "eval_result.json",
                   mapping_scenario_payload(overall_pass=False))
        write_json(self.run_dir, "eval_result2.json",
                   mapping_scenario_payload(overall_pass=True))
        write_json(self.run_dir, "run_manifest.json", {
            "run_id": "20261206-run-a",
            "scenario": {"name": "obstacles"},
            "target": {"commit": "abc123"},
            "started_at": "2026-12-06T10:00:00+09:00",
            "phase_results": [
                {"phase": "mapping", "result_file": "eval_result2.json",
                 "exit_code": 0},
            ],
        })
        run_block, entries = build_run(self.run_dir)
        self.assertEqual(run_block["run_id"], "20261206-run-a")
        self.assertEqual(run_block["subject"], {"git_sha": "abc123"})
        self.assertEqual(run_block["started_at"], "2026-12-06T10:00:00+09:00")
        by_file = {e["verdict"]["source"]["file"]: e for e in entries}
        canonical = by_file["eval_result2.json"]
        self.assertTrue(canonical["canonical"])
        self.assertEqual(canonical["exit_code"], 0)
        self.assertFalse(by_file["eval_result.json"]["canonical"])


class TestBuildSummary(unittest.TestCase):
    def test_header_and_combination(self):
        with tempfile.TemporaryDirectory() as tmp:
            for name in ("run-a", "run-b"):
                run_dir = os.path.join(tmp, name)
                os.makedirs(run_dir)
                write_json(run_dir, "arrival_result.json", arrival_payload())
            summary = build_summary([os.path.join(tmp, "run-a"),
                                      os.path.join(tmp, "run-b")],
                                     generated_at="2026-12-06T12:00:00+09:00")
        self.assertEqual(summary["format"], "result-summary")
        self.assertEqual(summary["version"], 1)
        self.assertEqual(summary["status"], "confirmed")
        self.assertEqual(summary["generator"]["name"],
                         "convert_result_summary.py")
        self.assertEqual(len(summary["entries"]), 2)
        self.assertEqual({e["run"]["run_id"] for e in summary["entries"]},
                         {"run-a", "run-b"})


if __name__ == "__main__":
    unittest.main()
