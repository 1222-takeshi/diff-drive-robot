import json
import os
import tempfile
import unittest
from datetime import datetime, timezone
from unittest import mock
from pathlib import Path
from unittest.mock import patch

from tools.sim_eval import run_session as rs
from tools.sim_eval import sim_occupancy

TARGET = "a" * 40
PLAYER = "b" * 40
OTHER = "c" * 40
TODAY = datetime(2026, 12, 6, 12, 0, tzinfo=timezone.utc)


def make_directive(**overrides):
    directive = {
        "format_version": 1,
        "run_id": "i145-run-20261206",
        "scenario": "plain",
        "target": {"commit": "main"},
        "player": {"commit": "main", "scenario": "plain"},
        "memo": "mapping #145 and arrival #146",
    }
    directive.update(overrides)
    return directive


class FakeComponents:
    """Records the component call order; failures are configurable."""

    def __init__(self):
        self.target_repo = Path("/fake/diff-drive-robot")
        self.player_repo = Path("/fake/robots-unity-sim")
        self.calls = []
        self.commits = {(str(self.target_repo), "main"): TARGET,
                        (str(self.player_repo), "main"): PLAYER,
                        (str(self.player_repo), "HEAD"): PLAYER}
        self.existing_run_ids = set()
        self.occupied = False
        self.fail_at = None        # component method name to raise in
        self.mapping_rc = 0
        self.arrival_rc = 0
        self.mapping_eval_verdict = True
        self.mapping_eval_error = None
        self.mapping_eval_scenario = None
        self.cleanup_result = {"ok": True, "remaining": [],
                               "detail": "no sim processes remain"}
        self.mapping_env = None
        self.player_profile = None
        self.arrival_env = None
        self.supplied = None

    # -- git / run_id ------------------------------------------------
    def resolve_commit(self, repo, ref):
        return self.commits.get((str(repo), ref))

    def run_id_exists(self, run_id):
        return run_id in self.existing_run_ids

    # -- occupancy -----------------------------------------------------
    def occupancy_acquire(self, scenario, run_id, expected_minutes):
        self.calls.append("acquire")
        if self.occupied:
            raise sim_occupancy.OccupiedError(
                {"holder": "another runner", "scenario": "plain",
                 "run_id": "other-run",
                 "started_at": "2026-12-06T12:00:00+09:00",
                 "expected_end_at": "2999-12-06T13:00:00+09:00",
                 "state": "occupied", "released_at": None,
                 "note": None})
        return {"state": "occupied", "run_id": run_id}

    def occupancy_release(self, run_id):
        self.calls.append("release")
        return {"state": "released", "run_id": run_id}

    # -- player / deploy ----------------------------------------------
    def _maybe_fail(self, name):
        if self.fail_at == name:
            raise rs.InfraError(f"{name} failed (fake)")

    def player_launch(self, scenario, profile=None):
        self.calls.append("player")
        self._maybe_fail("player")
        self.player_profile = profile
        return {"built": True, "pid": 4242,
                "info": {"commit": PLAYER, "scenario": scenario,
                         "unity_version": "6000.0.85f1",
                         "built_at": "2026-12-06T12:00:00+00:00"}}

    def player_stop(self):
        self.calls.append("player_stop")
        return True

    def deploy(self, commit):
        self.calls.append("deploy")
        self._maybe_fail("deploy")
        return {"target_commit": commit,
                "deployed_at": "2026-12-06T12:05:00+09:00",
                "steps": [{"name": "resolve_commit", "status": "ok"},
                          {"name": "write_record", "status": "ok"}]}

    # -- run scripts ----------------------------------------------------
    def run_mapping(self, run_id, scenario, manifest_env):
        self.calls.append("mapping")
        self._maybe_fail("mapping")
        self.mapping_env = manifest_env
        return self.mapping_rc

    def run_arrival(self, run_id, scenario, env=None):
        self.calls.append("arrival")
        self._maybe_fail("arrival")
        self.arrival_env = env
        return self.arrival_rc

    def supply_files(self, run_id, profile=None, params=None):
        self.calls.append("supply")
        self._maybe_fail("supply")
        supplied = {"profile": None, "params": {}}
        if profile is not None:
            supplied["profile"] = f"/tmp/{run_id}/params/profile.yaml"
        for kind in (params or {}):
            supplied["params"][kind] = f"/tmp/{run_id}/params/{kind}.yaml"
        self.supplied = supplied
        return supplied

    # -- mapping evaluation -------------------------------------------
    def run_mapping_eval(self, run_id, scenario):
        self.calls.append("mapping_eval")
        self.mapping_eval_scenario = scenario
        if self.mapping_eval_error is not None:
            raise self.mapping_eval_error
        return self.mapping_eval_verdict

    # -- cleanup ---------------------------------------------------------
    def cleanup_container(self):
        self.calls.append("cleanup")
        return dict(self.cleanup_result)


def assert_timing(test, entry, executed=True):
    timing = entry["timing"]
    test.assertEqual("wall", timing["clock"])
    if executed:
        for field in ("started_at", "finished_at"):
            test.assertIsNotNone(datetime.fromisoformat(timing[field]).utcoffset())
        test.assertGreaterEqual(timing["duration_sec"], 0)
    else:
        for field in ("started_at", "finished_at", "duration_sec"):
            test.assertIsNone(timing[field])


def run(raw, components, **kwargs):
    kwargs.setdefault("log", lambda line: None)
    return rs.run_session(raw, components, **kwargs)


class ValidateDirective(unittest.TestCase):
    def setUp(self):
        self.components = FakeComponents()

    def test_valid_directive_resolves_commits(self):
        directive = rs.validate_directive(make_directive(),
                                          self.components)
        self.assertEqual(TARGET, directive.target_commit)
        self.assertEqual(PLAYER, directive.player_commit)
        self.assertEqual(rs.PHASES, directive.phases)
        self.assertEqual("i145-run-20261206", directive.run_id)

    def test_unknown_format_version_refused(self):
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(make_directive(format_version=3),
                                  self.components)

    def test_missing_format_version_refused(self):
        raw = make_directive()
        del raw["format_version"]
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(raw, self.components)

    def test_dynamic_scenario_accepted(self):
        raw = make_directive(scenario="dynamic",
                             player={"commit": "main", "scenario": "dynamic"})
        self.assertEqual(rs.validate_directive(raw, FakeComponents()).scenario,
                         "dynamic")

    def test_scenario_with_faults_refused(self):
        raw = make_directive(scenario="dynamic",
                             player={"commit": "main", "scenario": "dynamic"})
        doc = {"scenario": "dynamic", "faults": [
            {"name": "F1", "target": "sonar", "kind": "drop",
             "trigger": {"type": "time", "at": 0}},
        ]}
        with patch("tools.sim_eval.scenario_def.load", return_value=doc):
            with self.assertRaisesRegex(rs.DirectiveError, "unsupported.*faults"):
                rs.validate_directive(raw, FakeComponents())

    def test_scenario_with_set_environment_action_refused(self):
        raw = make_directive(scenario="dynamic",
                             player={"commit": "main", "scenario": "dynamic"})
        doc = {"scenario": "dynamic", "events": [
            {"name": "E1", "trigger": {"type": "time", "at": 0},
             "actions": [{"type": "set_environment", "key": "lighting", "value": 1}]},
        ]}
        with patch("tools.sim_eval.scenario_def.load", return_value=doc):
            with self.assertRaisesRegex(rs.DirectiveError, "unsupported.*environment"):
                rs.validate_directive(raw, FakeComponents())

    def test_scenario_mismatch_refused(self):
        raw = make_directive()
        raw["player"] = {"commit": "main", "scenario": "obstacles"}
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(raw, self.components)

    def test_unknown_scenario_refused(self):
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(make_directive(scenario="outdoor"),
                                  self.components)

    def test_missing_target_commit_refused(self):
        self.components.commits = {
            (str(self.components.player_repo), "main"): PLAYER,
            (str(self.components.player_repo), "HEAD"): PLAYER}
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(make_directive(), self.components)

    def test_missing_player_commit_refused(self):
        self.components.commits = {
            (str(self.components.target_repo), "main"): TARGET}
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(make_directive(), self.components)

    def test_player_commit_must_match_checkout_head(self):
        self.components.commits[
            (str(self.components.player_repo), "HEAD")] = OTHER
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(make_directive(), self.components)

    def test_phases_subset_is_canonically_ordered(self):
        directive = rs.validate_directive(
            make_directive(phases=["arrival", "player", "mapping"]),
            self.components)
        self.assertEqual(("player", "mapping", "arrival"),
                         directive.phases)

    def test_unknown_phase_refused(self):
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(make_directive(phases=["warp"]),
                                  self.components)

    def test_invalid_run_id_refused(self):
        for run_id in ("abc\n", "a/b", "../escape", "a..b", "-abc", "",
                       "abc\r", "abc\n\n"):
            with self.subTest(run_id=run_id):
                with self.assertRaises(rs.DirectiveError) as caught:
                    rs.validate_directive(make_directive(run_id=run_id),
                                          self.components)
                self.assertEqual(
                    f"run_id: invalid run identifier {run_id!r} "
                    "(letters, digits, '.', '_' and '-', "
                    "not starting with a separator)",
                    str(caught.exception))

    def test_valid_run_id_preserved(self):
        for run_id in ("i145-run-20261206", "20261206-run-a", "a.b_c-1", "r1"):
            with self.subTest(run_id=run_id):
                directive = rs.validate_directive(make_directive(run_id=run_id),
                                                  self.components)
                self.assertEqual(run_id, directive.run_id)


def make_retry_directive(**overrides):
    directive = make_directive(
        format_version=2, run_id="i187-run-20261206-retry1",
        retry={"of_run_id": "i187-run-20261206", "reason": "invalid",
               "attempt": 1})
    directive.update(overrides)
    return directive


class ValidateRetryDirective(unittest.TestCase):
    """format_version 2 and the retry block (Issue #266)."""

    def setUp(self):
        self.components = FakeComponents()

    def test_v2_without_retry_is_an_ordinary_session(self):
        directive = rs.validate_directive(
            make_directive(format_version=2), self.components)
        self.assertIsNone(directive.retry)

    def test_v2_retry_block_is_normalized(self):
        directive = rs.validate_directive(make_retry_directive(),
                                          self.components)
        self.assertEqual(
            {"of_run_id": "i187-run-20261206",
             "root_run_id": "i187-run-20261206",
             "reason": "invalid", "attempt": 1}, directive.retry)

    def test_retry_run_id_with_trailing_newline_refused(self):
        raw = make_retry_directive()
        raw["retry"]["of_run_id"] = "abc\n"
        with self.assertRaisesRegex(rs.DirectiveError,
                                    "^run_id: invalid run identifier"):
            rs.validate_directive(raw, self.components)

    def test_retry_block_in_v1_is_refused_not_dropped(self):
        raw = make_retry_directive(format_version=1)
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(raw, self.components)

    def test_retry_reason_must_be_error_or_invalid(self):
        raw = make_retry_directive()
        raw["retry"] = {"of_run_id": "i187-run-20261206",
                        "reason": "fail"}
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(raw, self.components)

    def test_retry_attempt_must_be_positive(self):
        raw = make_retry_directive()
        raw["retry"] = {"of_run_id": "i187-run-20261206",
                        "reason": "error", "attempt": 0}
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(raw, self.components)

    def test_retry_session_reports_lineage_and_manifest_env(self):
        exit_code, report = run(make_retry_directive(),
                                self.components)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual("i187-run-20261206",
                         report["retry"]["of_run_id"])
        env = self.components.mapping_env
        self.assertEqual("i187-run-20261206",
                         env["DDR_RETRY_OF_RUN_ID"])
        self.assertEqual("i187-run-20261206",
                         env["DDR_RETRY_ROOT_RUN_ID"])
        self.assertEqual("invalid", env["DDR_RETRY_REASON"])
        self.assertEqual("1", env["DDR_RETRY_ATTEMPT"])


class SuiteMembershipSession(unittest.TestCase):
    """run_session's suite supply (Issue #290, stage-3 design 1)."""

    def setUp(self):
        self.components = FakeComponents()

    def test_suite_is_reported_and_supplied_to_the_manifest(self):
        suite = {"id": "i290-suite-20261210", "index": 1}
        exit_code, report = run(make_directive(), self.components,
                                suite=suite)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual(suite, report["suite"])
        env = self.components.mapping_env
        self.assertEqual("i290-suite-20261210", env["DDR_SUITE_ID"])
        self.assertEqual("1", env["DDR_SUITE_INDEX"])

    def test_standalone_session_has_no_suite(self):
        exit_code, report = run(make_directive(), self.components)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertNotIn("suite", report)
        self.assertNotIn("DDR_SUITE_ID", self.components.mapping_env)

    def test_malformed_suite_is_a_caller_error(self):
        for bad in ({"index": 0}, {"id": "x", "index": -1},
                    {"id": "x", "index": "0"}, "i290-suite-20261210"):
            with self.assertRaises(ValueError):
                run(make_directive(), self.components, suite=bad)


class GenerateRunId(unittest.TestCase):
    def test_prefix_from_memo_issue_reference(self):
        run_id = rs.generate_run_id(
            "obstacles", "scenario A mapping #187", lambda c: False,
            today=TODAY)
        self.assertEqual("i187-run-20261206", run_id)

    def test_prefix_falls_back_to_scenario(self):
        run_id = rs.generate_run_id("house", None, lambda c: False,
                                    today=TODAY)
        self.assertEqual("house-run-20261206", run_id)

    def test_collision_gets_numeric_suffix(self):
        taken = {"i145-run-20261206", "i145-run-20261206-2"}
        run_id = rs.generate_run_id(
            "plain", "#145", lambda c: c in taken, today=TODAY)
        self.assertEqual("i145-run-20261206-3", run_id)

    def test_run_id_generated_when_omitted(self):
        components = FakeComponents()
        raw = make_directive()
        del raw["run_id"]
        directive = rs.validate_directive(raw, components)
        self.assertTrue(directive.run_id.startswith("i145-run-"))


class RunSession(unittest.TestCase):
    def setUp(self):
        self.components = FakeComponents()

    def test_full_session_order_and_manifest_env(self):
        exit_code, report = run(make_directive(), self.components)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual("completed", report["result"])
        self.assertEqual(
            ["acquire", "player", "deploy", "mapping", "arrival",
             "cleanup", "player_stop", "release"],
            self.components.calls)
        env = self.components.mapping_env
        self.assertEqual(TARGET, env["DDR_TARGET_COMMIT"])
        self.assertEqual(PLAYER, env["PLAYER_COMMIT"])
        self.assertEqual("plain", env["PLAYER_SCENARIO"])
        statuses = {p["phase"]: p["status"] for p in report["phases"]}
        self.assertEqual("not_connected", statuses["mapping_eval"])
        self.assertEqual("not_connected", statuses["archive"])
        for entry in report["phases"]:
            assert_timing(self, entry, entry["status"] != "not_connected")
        assert_timing(self, report["cleanup"])

    def test_real_player_phase_reports_only_current_build(self):
        pc = rs.player_control
        real = rs.RealComponents(player_repo=self.components.player_repo)
        self.components.player_launch = real.player_launch
        build = {"timing": rs.wall_clock.finish(rs.wall_clock.start()),
                 "steps": [{"name": "BuildScene"}]}
        error = RuntimeError("Unity failed")
        error.build = build
        empty = {"timing": rs.wall_clock.finish(), "steps": []}
        cases = [
            ("built", (build, True), None, True, rs.EXIT_OK,
             {"built": True, "pid": 42}, build),
            ("skip", ({**build}, False), None, True, rs.EXIT_OK,
             {"built": False, "pid": 42},
             empty),
            ("skip launch failure", ({**build}, False),
             OSError("launch"), True, rs.EXIT_INFRA,
             "player launch failed: launch", empty),
            ("pre-build failure", ValueError("version"), None, True,
             rs.EXIT_INFRA, "player build failed: version", empty),
            ("build failure", error, None, True, rs.EXIT_INFRA,
             "player build failed: Unity failed", build),
            ("launch failure", (build, True), RuntimeError("launch"), True,
             rs.EXIT_INFRA, "player launch failed: launch", build),
            ("settle failure", (build, True), None, False, rs.EXIT_INFRA,
             "player (pid 42) exited during the settle wait", build),
        ]
        for name, result, launch_error, settled, code, detail, expected in cases:
            with (
                self.subTest(name=name),
                patch.object(pc, "build_player", side_effect=(
                    result if isinstance(result, Exception) else None),
                    return_value=result),
                patch.object(pc, "stop_player"),
                patch.object(pc, "launch_player", return_value=42,
                             side_effect=launch_error),
                patch.object(pc, "wait_settled", return_value=settled),
                patch.object(pc, "player_info", return_value={}),
            ):
                exit_code, report = run(make_directive(phases=["player"]),
                                        self.components)
                self.assertEqual(code, exit_code)
                entry = report["phases"][0]
                self.assertEqual(expected, entry["build"])
                self.assertEqual(detail, entry["detail"])
                assert_timing(self, entry)

    def test_occupied_refuses_before_anything(self):
        self.components.occupied = True
        exit_code, report = run(make_directive(), self.components)
        self.assertEqual(rs.EXIT_REFUSED, exit_code)
        self.assertEqual("refused", report["result"])
        self.assertEqual(["acquire"], self.components.calls)

    def test_invalid_directive_starts_nothing(self):
        exit_code, report = run(make_directive(format_version=99),
                                self.components)
        self.assertEqual(rs.EXIT_INVALID, exit_code)
        self.assertEqual("invalid", report["result"])
        self.assertEqual([], self.components.calls)

    def test_player_failure_is_infrastructure(self):
        self.components.fail_at = "player"
        exit_code, report = run(make_directive(), self.components)
        self.assertEqual(rs.EXIT_INFRA, exit_code)
        self.assertEqual("infra_failure", report["result"])
        self.assertEqual("infrastructure", report["failure_class"])
        self.assertNotIn("deploy", self.components.calls)
        self.assertNotIn("mapping", self.components.calls)
        # Cleanup and release still run; the player was never
        # launched, so it is not stopped.
        self.assertIn("cleanup", self.components.calls)
        self.assertIn("release", self.components.calls)
        self.assertNotIn("player_stop", self.components.calls)

    def test_deploy_phase_detail_records_deploy_record(self):
        exit_code, report = run(make_directive(), self.components)
        self.assertEqual(rs.EXIT_OK, exit_code)
        entry = next(p for p in report["phases"]
                     if p["phase"] == "deploy")
        self.assertEqual("ok", entry["status"])
        detail = entry["detail"]
        self.assertEqual(TARGET, detail["deployed_commit"])
        self.assertEqual("2026-12-06T12:05:00+09:00",
                         detail["deployed_at"])
        self.assertEqual(
            [{"name": "resolve_commit", "status": "ok"},
             {"name": "write_record", "status": "ok"}],
            detail["steps"])

    def test_deploy_failure_is_infrastructure(self):
        self.components.fail_at = "deploy"
        exit_code, report = run(make_directive(), self.components)
        self.assertEqual(rs.EXIT_INFRA, exit_code)
        self.assertEqual("infra_failure", report["result"])
        self.assertNotIn("mapping", self.components.calls)
        self.assertIn("cleanup", self.components.calls)
        self.assertIn("release", self.components.calls)

    def test_mapping_nonzero_aborts_before_arrival(self):
        self.components.mapping_rc = 1
        exit_code, report = run(make_directive(), self.components)
        self.assertEqual(rs.EXIT_ABORTED, exit_code)
        self.assertEqual("aborted", report["result"])
        self.assertNotIn("arrival", self.components.calls)
        self.assertIn("cleanup", self.components.calls)
        self.assertIn("release", self.components.calls)
        entry = [p for p in report["phases"]
                 if p["phase"] == "mapping"][0]
        self.assertEqual(1, entry["exit_code"])

    def test_mapping_eval_gate_closes_on_fail(self):
        exit_code, report = run(
            make_directive(), self.components,
            mapping_eval_hook=lambda run_id: False)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual("completed", report["result"])
        self.assertNotIn("arrival", self.components.calls)
        statuses = {p["phase"]: p["status"] for p in report["phases"]}
        self.assertEqual("skipped", statuses["arrival"])
        arrival = next(p for p in report["phases"] if p["phase"] == "arrival")
        assert_timing(self, arrival, executed=False)
        self.assertIn("cleanup", self.components.calls)

    def test_mapping_eval_gate_opens_on_pass(self):
        exit_code, report = run(
            make_directive(), self.components,
            mapping_eval_hook=lambda run_id: True)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertIn("arrival", self.components.calls)

    def test_connected_hook_runs_between_mapping_and_arrival(self):
        exit_code, report = run(
            make_directive(), self.components,
            mapping_eval_hook=rs.make_mapping_eval_hook(
                self.components, "plain"))
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual(
            ["acquire", "player", "deploy", "mapping", "mapping_eval",
             "arrival", "cleanup", "player_stop", "release"],
            self.components.calls)
        self.assertEqual("plain",
                         self.components.mapping_eval_scenario)
        entry = [p for p in report["phases"]
                 if p["phase"] == "mapping_eval"][0]
        self.assertEqual("ok", entry["status"])
        self.assertEqual({"verdict": "pass"}, entry["detail"])

    def test_connected_hook_fail_closes_gate(self):
        self.components.mapping_eval_verdict = False
        exit_code, report = run(
            make_directive(), self.components,
            mapping_eval_hook=rs.make_mapping_eval_hook(
                self.components, "plain"))
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertNotIn("arrival", self.components.calls)
        statuses = {p["phase"]: p["status"] for p in report["phases"]}
        self.assertEqual("skipped", statuses["arrival"])
        self.assertIn("cleanup", self.components.calls)
        self.assertIn("release", self.components.calls)

    def test_connected_hook_error_closes_gate(self):
        self.components.mapping_eval_error = RuntimeError(
            "eval_mapping exited 2: missing input")
        exit_code, report = run(
            make_directive(), self.components,
            mapping_eval_hook=rs.make_mapping_eval_hook(
                self.components, "plain"))
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertNotIn("arrival", self.components.calls)
        entry = [p for p in report["phases"]
                 if p["phase"] == "mapping_eval"][0]
        self.assertEqual("failed", entry["status"])
        self.assertIn("exited 2", entry["detail"])

    def test_arrival_nonzero_is_recorded_not_reinterpreted(self):
        self.components.arrival_rc = 1
        exit_code, report = run(make_directive(), self.components)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual("completed", report["result"])
        entry = [p for p in report["phases"]
                 if p["phase"] == "arrival"][0]
        assert_timing(self, entry)
        self.assertEqual(
            {"phase": "arrival", "status": "failed", "exit_code": 1,
             "detail": None},
            {key: value for key, value in entry.items() if key != "timing"})

    def test_cleanup_failure_is_reported_separately(self):
        self.components.cleanup_result = {
            "ok": False,
            "remaining": ["123 base_driver_node"],
            "detail": "leftover sim processes remain"}
        exit_code, report = run(make_directive(), self.components)
        self.assertEqual(rs.EXIT_INFRA, exit_code)
        self.assertEqual("completed", report["result"])
        self.assertTrue(report["cleanup_failed"])
        self.assertFalse(report["cleanup"]["container"]["ok"])
        self.assertIn("release", self.components.calls)

    def test_archive_hook_is_called_after_cleanup_timing_ends(self):
        def archive(run_id):
            self.components.calls.append("archive")
            return {"run_id": run_id}
        with patch("time.monotonic", side_effect=[0, 1, 2, 5, 6, 10]):
            exit_code, report = run(
                make_directive(phases=["player", "archive"]), self.components,
                archive_hook=archive)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual(["cleanup", "player_stop", "archive", "release"],
                         self.components.calls[-4:])
        self.assertEqual(3, report["cleanup"]["timing"]["duration_sec"])
        archive = report["phases"][-1]
        self.assertEqual(("archive", "ok"), (archive["phase"], archive["status"]))
        self.assertEqual(4, archive["timing"]["duration_sec"])

    def test_archive_hook_result_becomes_the_phase_detail(self):
        record = {"destination": "/archive/i145-run-20261206",
                  "summary_entries": 2}
        exit_code, report = run(
            make_directive(), self.components,
            archive_hook=lambda run_id: record)
        self.assertEqual(rs.EXIT_OK, exit_code)
        entry = [p for p in report["phases"]
                 if p["phase"] == "archive"][0]
        self.assertEqual("ok", entry["status"])
        self.assertEqual(record, entry["detail"])

    def test_archive_failure_is_not_the_run_outcome(self):
        def failing_hook(run_id):
            raise RuntimeError("already archived")
        exit_code, report = run(
            make_directive(), self.components,
            archive_hook=failing_hook)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual("completed", report["result"])
        entry = [p for p in report["phases"]
                 if p["phase"] == "archive"][0]
        self.assertEqual("failed", entry["status"])
        self.assertEqual("already archived", entry["detail"])

    def test_phase_subset_skips_unselected(self):
        exit_code, report = run(
            make_directive(phases=["mapping", "cleanup"]),
            self.components)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual(["acquire", "mapping", "cleanup", "release"],
                         self.components.calls)


class FakeDockerComponents(rs.RealComponents):
    """RealComponents with a scripted docker exec.

    eval_rc is eval_mapping's exit code; result_body is what
    reading mapping_result.json returns (None makes the read
    fail). Every command is recorded in .commands.
    """

    def __init__(self, eval_rc=0, result_body=None):
        super().__init__(target_repo=Path("/fake/target"),
                         player_repo=Path("/fake/player"),
                         container="fake-container")
        self.eval_rc = eval_rc
        self.result_body = result_body
        self.commands = []
        self.envs = []

    def _docker_exec(self, argv, env=None):
        self.commands.append(list(argv))
        self.envs.append(dict(env or {}))
        joined = " ".join(argv)
        if "&& python3 -m tools.sim_eval.eval_mapping" in joined:
            return self.eval_rc, "", "eval error text"
        if argv[0] == "cat":
            if self.result_body is None:
                return 1, "", "no such file"
            return 0, self.result_body, ""
        return 0, "", ""

    def commands_matching(self, needle):
        return [c for c in self.commands if needle in " ".join(c)]


class RealMappingEval(unittest.TestCase):
    RUN_ID = "i145-run-20261206"

    def test_pass_verdict_and_fixed_out_name(self):
        components = FakeDockerComponents(
            result_body='{"overall_pass": true}')
        self.assertTrue(
            components.run_mapping_eval(self.RUN_ID, "plain"))
        eval_commands = components.commands_matching(
            "&& python3 -m tools.sim_eval.eval_mapping")
        self.assertEqual(1, len(eval_commands))
        command = " ".join(eval_commands[0])
        self.assertIn("--out /tmp/i145-run-20261206/"
                      "mapping_result.json", command)
        self.assertIn("--grid /tmp/i145-run-20261206/"
                      "synthetic_grid.pgm", command)
        self.assertNotIn("--scenario", command)
        # The phase exit code and the manifest refresh follow,
        # mirroring the run scripts.
        record = components.commands_matching(
            "&& python3 -m tools.sim_eval.record_phase_result")
        self.assertEqual(1, len(record))
        self.assertIn("--phase mapping_eval", " ".join(record[0]))
        self.assertIn("--exit-code 0", " ".join(record[0]))
        self.assertIn("--result-file mapping_result.json",
                      " ".join(record[0]))
        manifest = components.commands_matching(
            "&& python3 -m tools.sim_eval.write_run_manifest")
        self.assertEqual(1, len(manifest))
        self.assertIn("--phase mapping_eval",
                      " ".join(manifest[0]))

    def test_scenario_flag_for_additional_scenarios(self):
        components = FakeDockerComponents(
            result_body='{"overall_pass": true}')
        self.assertTrue(
            components.run_mapping_eval(self.RUN_ID, "obstacles"))
        command = " ".join(components.commands_matching(
            "&& python3 -m tools.sim_eval.eval_mapping")[0])
        self.assertIn("--scenario obstacles", command)

    def test_fail_verdict_returns_false(self):
        components = FakeDockerComponents(
            eval_rc=1, result_body='{"overall_pass": false}')
        self.assertFalse(
            components.run_mapping_eval(self.RUN_ID, "plain"))

    def test_result_json_is_authoritative_over_exit_code(self):
        components = FakeDockerComponents(
            eval_rc=1, result_body='{"overall_pass": true}')
        self.assertTrue(
            components.run_mapping_eval(self.RUN_ID, "plain"))

    def test_eval_error_raises(self):
        components = FakeDockerComponents(eval_rc=2)
        with self.assertRaises(RuntimeError):
            components.run_mapping_eval(self.RUN_ID, "plain")

    def test_missing_result_raises(self):
        components = FakeDockerComponents(eval_rc=0,
                                          result_body=None)
        with self.assertRaises(RuntimeError):
            components.run_mapping_eval(self.RUN_ID, "plain")

    def test_unreadable_result_raises(self):
        components = FakeDockerComponents(result_body="not json")
        with self.assertRaises(RuntimeError):
            components.run_mapping_eval(self.RUN_ID, "plain")


class FakePgrepComponents(rs.RealComponents):
    """RealComponents whose docker exec answers pgrep from a script.

    pkill calls are recorded and answered with exit 1 (nothing
    matched); the pgrep check returns (rc, stdout, stderr).
    """

    def __init__(self, pgrep_result):
        super().__init__(target_repo=Path("/fake/target"),
                         player_repo=Path("/fake/player"),
                         container="fake-container",
                         sleep=lambda seconds: None)
        self.pgrep_result = pgrep_result
        self.commands = []

    def _docker_exec(self, argv, env=None):
        self.commands.append(list(argv))
        if argv[0] == "pgrep":
            return self.pgrep_result
        return 1, "", ""


class RealCleanupPgrep(unittest.TestCase):
    """cleanup_container reads pgrep exit 1 by its stderr."""

    def test_exit_1_with_empty_stderr_is_no_remaining(self):
        components = FakePgrepComponents((1, "", ""))
        result = components.cleanup_container()
        self.assertTrue(result["ok"])
        self.assertEqual([], result["remaining"])
        self.assertEqual("no sim processes remain", result["detail"])
        # The kill step is unchanged: one pkill per pattern, then pgrep.
        self.assertEqual(
            len(rs.RealComponents.KILL_PATTERNS) + 1,
            len(components.commands))

    def test_exit_1_with_stderr_is_not_ok(self):
        components = FakePgrepComponents(
            (1, "", "Error response from daemon: no such container\n"))
        result = components.cleanup_container()
        self.assertFalse(result["ok"])
        self.assertEqual([], result["remaining"])
        self.assertIn("exit 1", result["detail"])
        self.assertIn("no such container", result["detail"])


class SupplyValidation(unittest.TestCase):
    """The supply fields of format_version 2 (Issue #293)."""

    def setUp(self):
        self.components = FakeComponents()
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.profile = Path(self.tmp.name) / "profile.yaml"
        self.profile.write_text("profile: x\n", encoding="utf-8")
        self.params = Path(self.tmp.name) / "go_to_goal.yaml"
        self.params.write_text("go_to_goal: x\n", encoding="utf-8")

    def directive(self, **overrides):
        raw = make_directive(format_version=2)
        raw.update(overrides)
        return raw

    def test_profile_and_params_are_accepted(self):
        raw = self.directive()
        raw["player"]["profile"] = str(self.profile)
        raw["params"] = {"go_to_goal": str(self.params)}
        directive = rs.validate_directive(raw, self.components)
        self.assertEqual(str(self.profile), directive.player_profile)
        self.assertEqual({"go_to_goal": str(self.params)},
                         directive.params)

    def test_no_supply_by_default(self):
        directive = rs.validate_directive(self.directive(),
                                          self.components)
        self.assertIsNone(directive.player_profile)
        self.assertIsNone(directive.params)

    def test_supply_in_version_1_is_refused(self):
        raw = make_directive()
        raw["player"]["profile"] = str(self.profile)
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(raw, self.components)
        raw = make_directive()
        raw["params"] = {"go_to_goal": str(self.params)}
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(raw, self.components)

    def test_missing_files_are_refused(self):
        raw = self.directive()
        raw["player"]["profile"] = str(
            Path(self.tmp.name) / "no-such.yaml")
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(raw, self.components)
        raw = self.directive()
        raw["params"] = {"rtabmap": str(
            Path(self.tmp.name) / "no-such.yaml")}
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(raw, self.components)

    def test_unknown_params_kind_is_refused(self):
        raw = self.directive()
        raw["params"] = {"lidar": str(self.params)}
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(raw, self.components)


class SupplyFlow(unittest.TestCase):
    """The supply step inside a session (Issue #293)."""

    def setUp(self):
        self.components = FakeComponents()
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.profile = Path(self.tmp.name) / "profile.yaml"
        self.profile.write_text("profile: x\n", encoding="utf-8")
        self.gtg = Path(self.tmp.name) / "go_to_goal.yaml"
        self.gtg.write_text("go_to_goal: x\n", encoding="utf-8")
        self.base = Path(self.tmp.name) / "base_driver.yaml"
        self.base.write_text("base_driver: x\n", encoding="utf-8")

    def directive(self):
        raw = make_directive(format_version=2)
        raw["player"]["profile"] = str(self.profile)
        raw["params"] = {"go_to_goal": str(self.gtg),
                         "base_driver": str(self.base)}
        return raw

    def test_supply_runs_before_mapping_and_feeds_both_scripts(self):
        exit_code, report = run(
            self.directive(), self.components,
            mapping_eval_hook=lambda run_id: True,
            archive_hook=lambda run_id: {"run_id": run_id})
        self.assertEqual(rs.EXIT_OK, exit_code)
        for entry in report["phases"]:
            self.assertEqual("ok", entry["status"])
            assert_timing(self, entry)
        calls = self.components.calls
        self.assertLess(calls.index("deploy"), calls.index("supply"))
        self.assertLess(calls.index("supply"), calls.index("mapping"))
        self.assertEqual(str(self.profile),
                         self.components.player_profile)
        run_id = "i145-run-20261206"
        self.assertEqual(f"/tmp/{run_id}/params/go_to_goal.yaml",
                         self.components.mapping_env[
                             "DDR_PARAMS_GO_TO_GOAL"])
        self.assertEqual(f"/tmp/{run_id}/params/base_driver.yaml",
                         self.components.mapping_env[
                             "DDR_PARAMS_BASE_DRIVER"])
        self.assertEqual(f"/tmp/{run_id}/params/go_to_goal.yaml",
                         self.components.arrival_env[
                             "DDR_PARAMS_GO_TO_GOAL"])
        self.assertEqual(str(self.profile), report["supply"]["profile"])
        self.assertEqual(f"/tmp/{run_id}/params/profile.yaml",
                         report["supply"]["container"]["profile"])

    def test_no_supply_without_the_fields(self):
        exit_code, _report = run(make_directive(), self.components)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertNotIn("supply", self.components.calls)
        self.assertNotIn("DDR_PARAMS_GO_TO_GOAL",
                         self.components.mapping_env)

    def test_supply_failure_is_an_infrastructure_failure(self):
        self.components.fail_at = "supply"
        exit_code, report = run(self.directive(), self.components)
        self.assertEqual(rs.EXIT_INFRA, exit_code)
        self.assertEqual("infrastructure", report["failure_class"])
        self.assertNotIn("mapping", self.components.calls)


class SweepArgument(unittest.TestCase):
    """The sweep membership argument (Issue #293)."""

    def setUp(self):
        self.components = FakeComponents()

    def test_sweep_is_supplied_to_the_manifest_writing(self):
        sweep = {"id": "i293-sweep-20261210", "point": "g2",
                 "parameters": {
                     "profile.vehicle.wheel_diameter_m": 0.063824}}
        exit_code, report = run(make_directive(), self.components,
                                sweep=sweep)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual(sweep, report["sweep"])
        env = self.components.mapping_env
        self.assertEqual("i293-sweep-20261210", env["DDR_SWEEP_ID"])
        self.assertEqual("g2", env["DDR_SWEEP_POINT"])
        self.assertEqual(
            {"profile.vehicle.wheel_diameter_m": 0.063824},
            json.loads(env["DDR_SWEEP_PARAMETERS"]))

    def test_no_sweep_by_default(self):
        _code, report = run(make_directive(), self.components)
        self.assertNotIn("sweep", report)
        self.assertNotIn("DDR_SWEEP_ID", self.components.mapping_env)

    def test_malformed_sweep_is_a_caller_error(self):
        for bad in ({"id": "x"}, {"point": "g1", "parameters": {}},
                    {"id": "x", "point": "g1",
                     "parameters": {"a.b": [1]}}):
            with self.assertRaises(ValueError):
                run(make_directive(), self.components, sweep=bad)


if __name__ == "__main__":
    unittest.main()
class RealMappingBagRecording(unittest.TestCase):
    """DDR_RECORD_BAG passthrough to run_mapping.sh (Issue #296)."""

    RUN_ID = "i296-run-20261210"

    def test_record_bag_passed_through_when_requested(self):
        components = FakeDockerComponents()
        with mock.patch.dict(os.environ, {"DDR_RECORD_BAG": "1"}):
            components.run_mapping(self.RUN_ID, "plain", {})
        commands = components.commands_matching("run_mapping.sh")
        self.assertEqual(1, len(commands))
        self.assertEqual("1", components.envs[-1].get("RECORD_BAG"))

    def test_record_bag_absent_by_default(self):
        components = FakeDockerComponents()
        with mock.patch.dict(os.environ, {}, clear=True):
            components.run_mapping(self.RUN_ID, "plain", {})
        commands = components.commands_matching("run_mapping.sh")
        self.assertEqual(1, len(commands))
        self.assertNotIn("RECORD_BAG", components.envs[-1])
