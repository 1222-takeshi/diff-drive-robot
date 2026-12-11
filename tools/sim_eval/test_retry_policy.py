import json
import tempfile
import unittest
from pathlib import Path

from tools.sim_eval import aggregate_suite as agg
from tools.sim_eval import convert_result_summary as csr
from tools.sim_eval import record_phase_result
from tools.sim_eval import retry_policy as rp
from tools.sim_eval import run_session as rs
from tools.sim_eval import write_run_manifest

TARGET = "a" * 40
PLAYER = "b" * 40

ARRIVAL_RECORD = {"phase": "arrival",
                  "tool": "tools.sim_eval.verify_arrival",
                  "command": "python3 -m tools.sim_eval.verify_arrival",
                  "exit_code": 0, "result_file": "arrival_result.json"}
DRIVE_RECORD = {"phase": "drive",
                "tool": "tools.sim_eval.drive_mapping",
                "command": "python3 -m tools.sim_eval.drive_mapping",
                "exit_code": 0, "result_file": "phases.json"}


def arrival_payload(overall, trials=()):
    return {"criteria": {"goal_timeout_s": 120},
            "setup": {"scenario": "obstacles", "phase": "arrival"},
            "trials": list(trials),
            "overall": overall}


def overall(ok, invalid=0, successes=9, trials=9):
    return {"ok": ok, "invalid": invalid, "successes": successes,
            "trials": trials, "contacts": 0, "min_successes": 8,
            "reasons": []}


def make_run_dir(directory, name="i187-run-20261206", scenario="obstacles",
                 files=None, phase_records=None, manifest=None):
    run_dir = Path(directory) / name
    run_dir.mkdir()
    if scenario is not None:
        (run_dir / "scenario.txt").write_text(scenario + "\n",
                                              encoding="utf-8")
    for filename, payload in (files or {}).items():
        (run_dir / filename).write_text(json.dumps(payload),
                                        encoding="utf-8")
    if phase_records is not None:
        (run_dir / "phase_results.json").write_text(
            json.dumps(phase_records), encoding="utf-8")
    if manifest is not None:
        (run_dir / "run_manifest.json").write_text(
            json.dumps(manifest), encoding="utf-8")
    return run_dir


def make_manifest(name="i187-run-20261206", phase_results=(), retry=None):
    manifest = {"run_id": name,
                "scenario": {"name": "obstacles",
                             "definition": "scenario.yaml"},
                "target": {"commit": "abc123"},
                "started_at": "2026-12-06T13:00:00+09:00",
                "phase_results": list(phase_results)}
    if retry is not None:
        manifest["retry"] = retry
    return manifest


class ClassifyRun(unittest.TestCase):
    def test_invalid_arrival_is_eligible(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory, files={
                "arrival_result.json": arrival_payload(
                    overall(False, invalid=2, successes=7))})
            result = rp.classify_run(run_dir)
            self.assertEqual("invalid", result["state"])
            self.assertTrue(result["eligible"])
            self.assertEqual("invalid", result["reason"])
            self.assertEqual("invalid", result["evaluations"]["arrival"])
            self.assertEqual(0, result["attempt"])

    def test_fail_is_never_retried(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory, files={
                "arrival_result.json": arrival_payload(
                    overall(False, successes=5))})
            result = rp.classify_run(run_dir)
            self.assertEqual("fail", result["state"])
            self.assertFalse(result["eligible"])
            self.assertIsNone(result["reason"])

    def test_pass_run_is_not_retried(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory, files={
                "arrival_result.json": arrival_payload(overall(True)),
                "eval_result.json": {
                    "overall_pass": True, "scenario": "obstacles",
                    "targets": {"wall": {"rate": 0.9}}}})
            result = rp.classify_run(run_dir)
            self.assertEqual("pass", result["state"])
            self.assertFalse(result["eligible"])

    def test_missing_result_file_is_an_error(self):
        with tempfile.TemporaryDirectory() as directory:
            record = dict(ARRIVAL_RECORD, exit_code=2)
            run_dir = make_run_dir(
                directory,
                manifest=make_manifest(phase_results=[DRIVE_RECORD,
                                                        record]))
            result = rp.classify_run(run_dir)
            self.assertEqual("error", result["state"])
            self.assertTrue(result["eligible"])
            self.assertEqual("error", result["reason"])
            self.assertEqual("arrival",
                             result["missing_result_phases"][0]["kind"])

    def test_missing_result_file_without_manifest(self):
        with tempfile.TemporaryDirectory() as directory:
            record = dict(ARRIVAL_RECORD, exit_code=2)
            run_dir = make_run_dir(
                directory, phase_records=[DRIVE_RECORD, record])
            result = rp.classify_run(run_dir)
            self.assertEqual("error", result["state"])

    def test_exit_code_never_overrides_the_result_json(self):
        # verify_arrival's exit code 2 also fires for an invalid
        # measurement and for environment errors alike; the JSON
        # is the only classification source (Issue #249's rule).
        with tempfile.TemporaryDirectory() as directory:
            record = dict(ARRIVAL_RECORD, exit_code=2)
            run_dir = make_run_dir(
                directory,
                files={"arrival_result.json":
                       arrival_payload(overall(True))},
                phase_records=[record])
            result = rp.classify_run(run_dir)
            self.assertEqual("pass", result["state"])
            self.assertEqual([], result["missing_result_phases"])

    def test_no_records_is_unjudged(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            result = rp.classify_run(run_dir)
            self.assertEqual("unjudged", result["state"])
            self.assertFalse(result["eligible"])

    def test_rtabmap_startup_gate_stop_is_recorded_but_not_judged(self):
        # run_mapping.sh's gate stop (Issue #349): exit code 1 (no
        # processed input) or 2 (unreadable log), kept verbatim.
        for code in (1, 2):
            with self.subTest(code=code), \
                    tempfile.TemporaryDirectory() as directory:
                run_dir = make_run_dir(directory)
                diagnostics = "rtabmap_startup_diagnostics.txt"
                (run_dir / diagnostics).write_text("=== /odom\n",
                                                   encoding="utf-8")
                record = {
                    "phase": "rtabmap_startup_gate",
                    "tool": "tools.sim_eval.check_rtabmap_started",
                    "command": "python3 -m "
                               "tools.sim_eval.check_rtabmap_started log",
                    "exit_code": code, "result_file": diagnostics}
                self.assertEqual(0, record_phase_result.main([
                    str(run_dir / "phase_results.json"),
                    "--phase", record["phase"], "--tool", record["tool"],
                    "--command", record["command"],
                    "--exit-code", str(code), "--result-file", diagnostics]))
                self.assertEqual(0, write_run_manifest.main([
                    str(run_dir), "--scenario", "obstacles",
                    "--phase", record["phase"]]))
                self.assertEqual(
                    [record],
                    write_run_manifest.read_phase_results(run_dir))
                manifest = csr.load_manifest(run_dir)
                self.assertEqual([record], manifest["phase_results"])
                self.assertEqual([{"name": record["phase"]}],
                                 manifest["phases"])
                self.assertEqual([], csr.build_run(str(run_dir))[1])
                result = rp.classify_run(run_dir)
                self.assertEqual("unjudged", result["state"])
                self.assertFalse(result["eligible"])
                self.assertEqual([], result["missing_result_phases"])
                tables = agg.build_tables(
                    agg.collect_entries([run_dir], [], directory))
                self.assertEqual([], tables["runs"])
                self.assertEqual(0, tables["counts"]["total"]["runs"])


class ConstraintCheckC1(unittest.TestCase):
    """C1's expected timeout is not a normal timeout (design 6)."""

    def test_expected_c1_timeout_is_not_an_error(self):
        trials = [{"index": 9, "goal": {"name": "C1"},
                   "status": "timeout", "success": False,
                   "constraint": True, "constraint_established": True}]
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory, files={
                "arrival_result.json": arrival_payload(
                    overall(True), trials=trials)})
            result = rp.classify_run(run_dir)
            self.assertEqual("pass", result["state"])
            self.assertFalse(result["eligible"])
            constraint = result["constraint"]
            self.assertTrue(constraint["present"])
            self.assertTrue(constraint["established"])
            self.assertTrue(constraint["expected_timeout"])

    def test_unestablished_c1_is_not_a_retry_reason(self):
        # A constraint check that did not hold is a criteria-side
        # outcome recorded in the metrics, not an error or an
        # invalid measurement: it does not trigger a retry.
        trials = [{"index": 9, "goal": {"name": "C1"},
                   "status": "timeout", "success": False,
                   "contact": True, "constraint": True,
                   "constraint_established": False}]
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory, files={
                "arrival_result.json": arrival_payload(
                    overall(True), trials=trials)})
            result = rp.classify_run(run_dir)
            self.assertFalse(result["constraint"]["established"])
            self.assertFalse(result["eligible"])

    def test_scored_timeout_is_a_fail_not_an_error(self):
        trials = [{"index": 0, "goal": {"name": "G1"},
                   "status": "timeout", "success": False,
                   "constraint": False,
                   "constraint_established": None}]
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory, files={
                "arrival_result.json": arrival_payload(
                    overall(False, successes=8), trials=trials)})
            result = rp.classify_run(run_dir)
            self.assertEqual("fail", result["state"])
            self.assertFalse(result["eligible"])
            self.assertIsNone(result["constraint"])


class Decide(unittest.TestCase):
    def _invalid_run(self, directory, **kwargs):
        return make_run_dir(directory, files={
            "arrival_result.json": arrival_payload(
                overall(False, invalid=1, successes=8))}, **kwargs)

    def test_limit_is_required_and_never_defaulted(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = self._invalid_run(directory)
            for bad in (None, -1, "2", 1.5, True):
                with self.assertRaises(rp.RetryError):
                    rp.decide(run_dir, bad)

    def test_first_retry_allowed_under_the_limit(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = self._invalid_run(directory)
            decision = rp.decide(run_dir, 1)
            self.assertTrue(decision["allowed"])
            self.assertEqual(1, decision["new_attempt"])
            self.assertEqual("i187-run-20261206-retry1",
                             decision["new_run_id"])

    def test_limit_reached_blocks_the_next_retry(self):
        retry = {"of_run_id": "i187-run-20261206",
                 "root_run_id": "i187-run-20261206",
                 "reason": "invalid", "attempt": 1}
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(
                directory, name="i187-run-20261206-retry1",
                files={"arrival_result.json": arrival_payload(
                    overall(False, invalid=1, successes=8))},
                manifest=make_manifest(
                    name="i187-run-20261206-retry1", retry=retry))
            decision = rp.decide(run_dir, 1)
            self.assertFalse(decision["allowed"])
            self.assertIn("limit", decision["blocked_by"])
            decision = rp.decide(run_dir, 2)
            self.assertTrue(decision["allowed"])
            self.assertEqual(2, decision["new_attempt"])
            self.assertEqual("i187-run-20261206-retry2",
                             decision["new_run_id"])
            self.assertEqual("i187-run-20261206",
                             decision["lineage"]["root_run_id"])


INVALID_IDS = ("../escape", "a/b", "/abs/path", "abc\n", "a..b", 7)


def make_recorded_run(directory, run_id="i187-run-20261206", retry=None,
                      arrival=None):
    """A run (invalid unless `arrival` says otherwise) with a manifest."""
    return make_run_dir(
        directory,
        files={"arrival_result.json": arrival_payload(
            arrival or overall(False, invalid=1, successes=8))},
        manifest=make_manifest(name=run_id, retry=retry))


class RecordIdValidation(unittest.TestCase):
    """IDs read from the run's records follow the run_id grammar."""

    def assert_refused(self, **kwargs):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_recorded_run(directory, **kwargs)
            with self.assertRaisesRegex(rp.RetryError,
                                        "invalid run identifier"):
                rp.decide(run_dir, 2)

    def test_invalid_manifest_run_id_is_refused(self):
        for bad in INVALID_IDS:
            with self.subTest(run_id=bad):
                self.assert_refused(run_id=bad)

    def test_invalid_lineage_id_is_refused(self):
        for key in ("of_run_id", "root_run_id"):
            for bad in ("../escape", 7):
                with self.subTest(key=key, value=bad):
                    retry = {"of_run_id": "base", "root_run_id": "base",
                             "reason": "invalid", "attempt": 1, key: bad}
                    self.assert_refused(retry=retry)

    def test_invalid_id_is_refused_even_when_not_eligible(self):
        for arrival in (overall(True), overall(False, successes=5)):
            with self.subTest(ok=arrival["ok"]):
                self.assert_refused(run_id="../escape", arrival=arrival)
                self.assert_refused(
                    retry={"of_run_id": "../escape", "attempt": 1},
                    arrival=arrival)


class BuildRetryDirective(unittest.TestCase):
    def _decision(self, directory):
        run_dir = make_run_dir(directory, files={
            "arrival_result.json": arrival_payload(
                overall(False, invalid=1, successes=8))})
        return rp.decide(run_dir, 2)

    def test_directive_carries_the_lineage(self):
        with tempfile.TemporaryDirectory() as directory:
            decision = self._decision(directory)
            raw = {"format_version": 1, "run_id": "i187-run-20261206",
                   "scenario": "obstacles",
                   "target": {"commit": "main"},
                   "player": {"commit": "main", "scenario": "obstacles"},
                   "memo": "scenario A #187"}
            new = rp.build_retry_directive(raw, decision)
            self.assertEqual(2, new["format_version"])
            self.assertEqual("i187-run-20261206-retry1", new["run_id"])
            self.assertEqual(
                {"of_run_id": "i187-run-20261206",
                 "root_run_id": "i187-run-20261206",
                 "reason": "invalid", "attempt": 1}, new["retry"])
            # The original is not modified.
            self.assertEqual(1, raw["format_version"])
            self.assertNotIn("retry", raw)

    def test_substituted_invalid_id_is_refused(self):
        lineage = {"of_run_id": "base", "root_run_id": "base",
                   "reason": "invalid", "attempt": 1}
        substitutions = (
            {"new_run_id": "../escape-retry1"},
            {"new_run_id": None},
            {"run_id": "../escape"},
            {"lineage": dict(lineage, of_run_id="../escape")},
            {"lineage": dict(lineage, root_run_id="../escape")},
        )
        with tempfile.TemporaryDirectory() as directory:
            decision = self._decision(directory)
            for substitution in substitutions:
                with self.subTest(**substitution):
                    with self.assertRaisesRegex(rp.RetryError,
                                                "invalid run identifier"):
                        rp.build_retry_directive(
                            RAW_DIRECTIVE, dict(decision, **substitution))

    def test_scenario_mismatch_is_refused(self):
        with tempfile.TemporaryDirectory() as directory:
            decision = self._decision(directory)
            raw = {"format_version": 1, "scenario": "plain",
                   "target": {"commit": "main"},
                   "player": {"commit": "main", "scenario": "plain"}}
            with self.assertRaises(rp.RetryError):
                rp.build_retry_directive(raw, decision)


class FakeComponents:
    """The runner's component set, faked (test_run_session's shape)."""

    def __init__(self):
        self.target_repo = Path("/fake/diff-drive-robot")
        self.player_repo = Path("/fake/robots-unity-sim")
        self.calls = []
        self.commits = {(str(self.target_repo), "main"): TARGET,
                        (str(self.player_repo), "main"): PLAYER,
                        (str(self.player_repo), "HEAD"): PLAYER}
        self.existing_run_ids = set()

    def resolve_commit(self, repo, ref):
        return self.commits.get((str(repo), ref))

    def run_id_exists(self, run_id):
        return run_id in self.existing_run_ids

    def occupancy_acquire(self, scenario, run_id, expected_minutes):
        self.calls.append("acquire")
        return {"state": "occupied", "run_id": run_id}

    def occupancy_release(self, run_id):
        self.calls.append("release")
        return {"state": "released", "run_id": run_id}

    def player_launch(self, scenario, profile=None):
        self.calls.append("player")
        return {"built": True, "pid": 4242,
                "info": {"commit": PLAYER, "scenario": scenario,
                         "unity_version": "6000.0.85f1",
                         "built_at": "2026-12-06T12:00:00+00:00"}}

    def player_stop(self):
        self.calls.append("player_stop")
        return True

    def deploy(self, commit):
        self.calls.append("deploy")
        return {"target_commit": commit}

    def run_mapping(self, run_id, scenario, manifest_env):
        self.calls.append("mapping")
        self.mapping_env = manifest_env
        self.mapping_run_id = run_id
        return 0

    def run_arrival(self, run_id, scenario, env=None):
        self.calls.append("arrival")
        return 0

    def cleanup_container(self):
        self.calls.append("cleanup")
        return {"ok": True, "remaining": [],
                "detail": "no sim processes remain"}


RAW_DIRECTIVE = {"format_version": 1, "run_id": "i187-run-20261206",
                 "scenario": "obstacles",
                 "target": {"commit": "main"},
                 "player": {"commit": "main", "scenario": "obstacles"},
                 "memo": "scenario A #187"}


class ExecuteRetry(unittest.TestCase):
    def _invalid_run(self, directory):
        return make_run_dir(directory, files={
            "arrival_result.json": arrival_payload(
                overall(False, invalid=1, successes=8))})

    def test_dry_run_reports_without_running(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = self._invalid_run(directory)
            components = FakeComponents()
            exit_code, report = rp.execute_retry(
                run_dir, RAW_DIRECTIVE, 1, components, dry_run=True)
            self.assertEqual(rp.EXIT_OK, exit_code)
            self.assertEqual("dry_run", report["result"])
            self.assertEqual([], components.calls)

    def test_retry_session_runs_with_the_lineage(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = self._invalid_run(directory)
            components = FakeComponents()
            exit_code, report = rp.execute_retry(
                run_dir, RAW_DIRECTIVE, 1, components,
                log=lambda line: None)
            self.assertEqual(rs.EXIT_OK, exit_code)
            self.assertEqual("session_completed", report["result"])
            self.assertEqual("i187-run-20261206-retry1",
                             components.mapping_run_id)
            env = components.mapping_env
            self.assertEqual("i187-run-20261206",
                             env["DDR_RETRY_OF_RUN_ID"])
            self.assertEqual("invalid", env["DDR_RETRY_REASON"])
            self.assertEqual("i187-run-20261206-retry1",
                             report["session"]["run_id"])
            self.assertEqual("invalid",
                             report["session"]["retry"]["reason"])

    def test_ineligible_run_is_not_retried(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory, files={
                "arrival_result.json": arrival_payload(
                    overall(False, successes=5))})
            components = FakeComponents()
            exit_code, report = rp.execute_retry(
                run_dir, RAW_DIRECTIVE, 3, components)
            self.assertEqual(rp.EXIT_NOT_ALLOWED, exit_code)
            self.assertEqual("not_retried", report["result"])
            self.assertEqual([], components.calls)

    def test_invalid_record_id_never_reaches_the_collision_check(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_recorded_run(directory, run_id="../escape")
            components = FakeComponents()
            checked = []
            components.run_id_exists = checked.append
            with self.assertRaises(rp.RetryError):
                rp.execute_retry(run_dir, RAW_DIRECTIVE, 1, components)
            self.assertEqual([], checked)
            self.assertEqual([], components.calls)

    def test_taken_run_id_is_refused(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = self._invalid_run(directory)
            components = FakeComponents()
            components.existing_run_ids.add("i187-run-20261206-retry1")
            exit_code, report = rp.execute_retry(
                run_dir, RAW_DIRECTIVE, 1, components)
            self.assertEqual(rp.EXIT_NOT_ALLOWED, exit_code)
            self.assertEqual("run_id_collision", report["result"])
            self.assertEqual([], components.calls)


if __name__ == "__main__":
    unittest.main()
