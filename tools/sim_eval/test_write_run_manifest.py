import json
import os
import tempfile
import unittest
from datetime import datetime
from pathlib import Path
from unittest import mock

from tools.sim_eval.write_run_manifest import (build_manifest,
                                               detect_target_commit, main,
                                               read_phase_results,
                                               write_manifest)

RECORD = {"phase": "drive", "tool": "tools.sim_eval.drive_mapping",
          "command": "python3 -m tools.sim_eval.drive_mapping phases.json",
          "exit_code": 0, "result_file": "phases.json"}


def make_run_dir(directory, scenario="obstacles", records=(RECORD,),
                 definition=True, phases_detail=True):
    run_dir = Path(directory) / "i145-run-20261206"
    run_dir.mkdir()
    if scenario is not None:
        (run_dir / "scenario.txt").write_text(scenario + "\n",
                                              encoding="utf-8")
    if definition and scenario not in (None, "plain"):
        (run_dir / "scenario.yaml").write_text("scenario: x\n",
                                               encoding="utf-8")
    if phases_detail:
        (run_dir / "phases.json").write_text("{}\n", encoding="utf-8")
    if records is not None:
        (run_dir / "phase_results.json").write_text(
            json.dumps(list(records)), encoding="utf-8")
    return run_dir


class BuildManifest(unittest.TestCase):
    def test_identity_and_scenario(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            manifest = build_manifest(run_dir, phases=["drive"],
                                      started_at="2026-12-06T13:00:00+09:00",
                                      finished_at="2026-12-06T13:10:00+09:00",
                                      target_commit="abc123")
            self.assertEqual("i145-run-20261206", manifest["run_id"])
            self.assertEqual({"name": "obstacles",
                              "definition": "scenario.yaml"},
                             manifest["scenario"])
            self.assertEqual("abc123", manifest["target"]["commit"])
            self.assertEqual("2026-12-06T13:00:00+09:00",
                             manifest["started_at"])
            self.assertEqual("2026-12-06T13:10:00+09:00",
                             manifest["finished_at"])

    def test_plain_scenario_has_no_definition(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory, scenario="plain")
            manifest = build_manifest(run_dir)
            self.assertEqual({"name": "plain", "definition": None},
                             manifest["scenario"])

    def test_phase_results_adopted_verbatim(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            manifest = build_manifest(run_dir)
            self.assertEqual([RECORD], manifest["phase_results"])

    def test_phase_results_empty_without_file(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory, records=None)
            self.assertEqual([], build_manifest(run_dir)["phase_results"])
            self.assertEqual([], read_phase_results(run_dir))

    def test_drive_phase_references_phases_json(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            manifest = build_manifest(run_dir, phases=["drive", "arrival"])
            self.assertEqual(
                [{"name": "drive", "detail_file": "phases.json"},
                 {"name": "arrival"}], manifest["phases"])

    def test_timestamps_are_timezone_aware_iso(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            manifest = build_manifest(run_dir)
            for key in ("started_at", "finished_at"):
                parsed = datetime.fromisoformat(manifest[key])
                self.assertIsNotNone(parsed.tzinfo)

    def test_unknowns_stay_null(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            with mock.patch.dict(os.environ, {}, clear=True):
                manifest = build_manifest(run_dir)
            self.assertIsNone(manifest["target"]["commit"])
            self.assertIsNone(manifest["environment"]["host"])
            self.assertIsNone(manifest["environment"]["ros_domain_id"])
            self.assertIsNone(manifest["player"]["commit"])
            self.assertIsNone(manifest["player"]["unity_version"])
            self.assertIsNone(manifest["player"]["built_at"])
            # The player's build scenario is the run's scenario,
            # which the registered flow requires to match.
            self.assertEqual("obstacles", manifest["player"]["scenario"])
            self.assertEqual("rus-ros-jazzy",
                             manifest["environment"]["container"])

    def test_environment_from_env_vars(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            env = {"ROS_DOMAIN_ID": "20", "DDR_RUN_HOST": "macbook-pro",
                   "PLAYER_COMMIT": "def456"}
            with mock.patch.dict(os.environ, env, clear=True):
                manifest = build_manifest(run_dir)
            self.assertEqual(20, manifest["environment"]["ros_domain_id"])
            self.assertEqual("macbook-pro", manifest["environment"]["host"])
            self.assertEqual("def456", manifest["player"]["commit"])


class WriteManifest(unittest.TestCase):
    def test_refresh_merges_phases_and_keeps_started_at(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            write_manifest(run_dir, phases=["drive"],
                           started_at="2026-12-06T13:00:00+09:00",
                           finished_at="2026-12-06T13:10:00+09:00")
            arrival = dict(RECORD, phase="arrival",
                           tool="tools.sim_eval.verify_arrival",
                           result_file="arrival_result.json")
            (run_dir / "phase_results.json").write_text(
                json.dumps([RECORD, arrival]), encoding="utf-8")
            manifest = write_manifest(
                run_dir, phases=["arrival"],
                finished_at="2026-12-06T13:20:00+09:00")
            self.assertEqual(["drive", "arrival"],
                             [p["name"] for p in manifest["phases"]])
            self.assertEqual("2026-12-06T13:00:00+09:00",
                             manifest["started_at"])
            self.assertEqual("2026-12-06T13:20:00+09:00",
                             manifest["finished_at"])
            self.assertEqual([RECORD, arrival], manifest["phase_results"])
            on_disk = json.loads(
                (run_dir / "run_manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest, on_disk)

    def test_non_object_manifest_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            (run_dir / "run_manifest.json").write_text("[]\n",
                                                       encoding="utf-8")
            with self.assertRaises(ValueError):
                write_manifest(run_dir)

    def test_non_list_phase_results_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory, records=None)
            (run_dir / "phase_results.json").write_text("{}\n",
                                                        encoding="utf-8")
            with self.assertRaises(ValueError):
                read_phase_results(run_dir)


class RetryLineage(unittest.TestCase):
    """The manifest retry block (Issue #266, design 6)."""

    RETRY = {"of_run_id": "i187-run-20261206",
             "root_run_id": "i187-run-20261206",
             "reason": "invalid", "attempt": 1}

    def test_no_retry_block_for_an_original_run(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            with mock.patch.dict(os.environ, {}, clear=True):
                manifest = build_manifest(run_dir)
            self.assertNotIn("retry", manifest)

    def test_retry_block_from_explicit_argument(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            with mock.patch.dict(os.environ, {}, clear=True):
                manifest = build_manifest(run_dir, retry=self.RETRY)
            self.assertEqual(self.RETRY, manifest["retry"])

    def test_retry_block_from_environment(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            env = {"DDR_RETRY_OF_RUN_ID": "i187-run-20261206",
                   "DDR_RETRY_REASON": "error",
                   "DDR_RETRY_ATTEMPT": "2"}
            with mock.patch.dict(os.environ, env, clear=True):
                manifest = build_manifest(run_dir)
            self.assertEqual(
                {"of_run_id": "i187-run-20261206",
                 "root_run_id": "i187-run-20261206",
                 "reason": "error", "attempt": 2}, manifest["retry"])

    def test_retry_block_preserved_on_refresh(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            write_manifest(run_dir, phases=["drive"], retry=self.RETRY)
            with mock.patch.dict(os.environ, {}, clear=True):
                manifest = write_manifest(run_dir, phases=["arrival"])
            self.assertEqual(self.RETRY, manifest["retry"])

    def test_retry_block_via_main_options(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            code = main([str(run_dir), "--phase", "drive",
                         "--retry-of", "i187-run-20261206",
                         "--retry-reason", "invalid",
                         "--retry-attempt", "1"])
            self.assertEqual(0, code)
            manifest = json.loads(
                (run_dir / "run_manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(self.RETRY, manifest["retry"])


class SuiteMembership(unittest.TestCase):
    """The manifest suite block (Issue #290, stage-3 design 1)."""

    SUITE = {"id": "i290-suite-20261210", "index": 1}

    def test_no_suite_block_for_a_standalone_run(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            with mock.patch.dict(os.environ, {}, clear=True):
                manifest = build_manifest(run_dir)
            self.assertNotIn("suite", manifest)

    def test_suite_block_from_explicit_argument(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            with mock.patch.dict(os.environ, {}, clear=True):
                manifest = build_manifest(run_dir, suite=self.SUITE)
            self.assertEqual(self.SUITE, manifest["suite"])

    def test_suite_block_from_environment(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            env = {"DDR_SUITE_ID": "i290-suite-20261210",
                   "DDR_SUITE_INDEX": "2"}
            with mock.patch.dict(os.environ, env, clear=True):
                manifest = build_manifest(run_dir)
            self.assertEqual({"id": "i290-suite-20261210", "index": 2},
                             manifest["suite"])

    def test_suite_block_preserved_on_refresh(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            write_manifest(run_dir, phases=["drive"], suite=self.SUITE)
            with mock.patch.dict(os.environ, {}, clear=True):
                manifest = write_manifest(run_dir, phases=["arrival"])
            self.assertEqual(self.SUITE, manifest["suite"])

    def test_suite_block_with_retry_block(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            retry = {"of_run_id": "i290-suite-20261210-p1",
                     "root_run_id": "i290-suite-20261210-p1",
                     "reason": "error", "attempt": 1}
            with mock.patch.dict(os.environ, {}, clear=True):
                manifest = build_manifest(run_dir, retry=retry,
                                          suite=self.SUITE)
            self.assertEqual(retry, manifest["retry"])
            self.assertEqual(self.SUITE, manifest["suite"])

    def test_malformed_suite_block_is_dropped(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            for bad in ({"id": "i290-suite-20261210"},
                        {"index": 0},
                        {"id": "i290-suite-20261210", "index": -1},
                        {"id": "i290-suite-20261210", "index": "0"},
                        {"id": "  ", "index": 0}):
                with mock.patch.dict(os.environ, {}, clear=True):
                    manifest = build_manifest(run_dir, suite=bad)
                self.assertNotIn("suite", manifest)

    def test_suite_block_via_main_options(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            code = main([str(run_dir), "--phase", "drive",
                         "--suite-id", "i290-suite-20261210",
                         "--suite-index", "1"])
            self.assertEqual(0, code)
            manifest = json.loads(
                (run_dir / "run_manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(self.SUITE, manifest["suite"])


class SweepBlock(unittest.TestCase):
    """The manifest sweep block (Issue #293, stage-3 design 2)."""

    SWEEP = {"id": "i293-sweep-20261210", "point": "g2",
             "parameters": {"profile.vehicle.wheel_diameter_m": 0.063824,
                            "base_driver.wheel_radius": 0.031912}}

    def test_no_sweep_block_for_an_ordinary_run(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            with mock.patch.dict(os.environ, {}, clear=True):
                manifest = build_manifest(run_dir)
            self.assertNotIn("sweep", manifest)

    def test_sweep_block_from_explicit_argument(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            with mock.patch.dict(os.environ, {}, clear=True):
                manifest = build_manifest(run_dir, sweep=self.SWEEP)
            self.assertEqual(self.SWEEP, manifest["sweep"])

    def test_sweep_block_from_environment(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            env = {"DDR_SWEEP_ID": "i293-sweep-20261210",
                   "DDR_SWEEP_POINT": "g2",
                   "DDR_SWEEP_PARAMETERS": json.dumps(
                       self.SWEEP["parameters"])}
            with mock.patch.dict(os.environ, env, clear=True):
                manifest = build_manifest(run_dir)
            self.assertEqual(self.SWEEP, manifest["sweep"])

    def test_sweep_block_preserved_on_refresh(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            with mock.patch.dict(os.environ, {}, clear=True):
                write_manifest(run_dir, phases=["drive"],
                               sweep=self.SWEEP)
                manifest = build_manifest(run_dir, phases=["arrival"])
            self.assertEqual(self.SWEEP, manifest["sweep"])

    def test_malformed_sweep_block_is_dropped(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            for bad in ({"id": "i293-sweep-20261210"},
                        {"point": "g2", "parameters": {"a.b": 1}},
                        {"id": "i293-sweep-20261210", "point": "g2",
                         "parameters": {}},
                        {"id": "i293-sweep-20261210", "point": "g2",
                         "parameters": {"a.b": [1]}}):
                with mock.patch.dict(os.environ, {}, clear=True):
                    manifest = build_manifest(run_dir, sweep=bad)
                self.assertNotIn("sweep", manifest)

    def test_sweep_block_via_main_options(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            code = main([str(run_dir), "--phase", "drive",
                         "--sweep-id", "i293-sweep-20261210",
                         "--sweep-point", "g2",
                         "--sweep-parameters", json.dumps(
                             self.SWEEP["parameters"])])
            self.assertEqual(0, code)
            manifest = json.loads(
                (run_dir / "run_manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(self.SWEEP, manifest["sweep"])


class DetectTargetCommit(unittest.TestCase):
    def test_non_repository_is_none(self):
        with tempfile.TemporaryDirectory() as directory:
            self.assertIsNone(detect_target_commit(directory))


class Main(unittest.TestCase):
    def test_writes_manifest(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            code = main([str(run_dir), "--phase", "drive",
                         "--target-commit", "abc123"])
            self.assertEqual(0, code)
            manifest = json.loads(
                (run_dir / "run_manifest.json").read_text(encoding="utf-8"))
            self.assertEqual("abc123", manifest["target"]["commit"])

    def test_bad_phase_results_returns_2(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory, records=None)
            (run_dir / "phase_results.json").write_text("{}\n",
                                                        encoding="utf-8")
            self.assertEqual(2, main([str(run_dir)]))


if __name__ == "__main__":
    unittest.main()
