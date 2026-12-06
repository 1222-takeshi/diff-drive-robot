import unittest
from datetime import datetime, timezone
from pathlib import Path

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
        self.cleanup_result = {"ok": True, "remaining": [],
                               "detail": "no sim processes remain"}
        self.mapping_env = None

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

    def player_launch(self, scenario):
        self.calls.append("player")
        self._maybe_fail("player")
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
        return {"target_commit": commit}

    # -- run scripts ----------------------------------------------------
    def run_mapping(self, run_id, scenario, manifest_env):
        self.calls.append("mapping")
        self._maybe_fail("mapping")
        self.mapping_env = manifest_env
        return self.mapping_rc

    def run_arrival(self, run_id, scenario):
        self.calls.append("arrival")
        self._maybe_fail("arrival")
        return self.arrival_rc

    # -- cleanup ---------------------------------------------------------
    def cleanup_container(self):
        self.calls.append("cleanup")
        return dict(self.cleanup_result)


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
        with self.assertRaises(rs.DirectiveError):
            rs.validate_directive(make_directive(run_id="../escape"),
                                  self.components)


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
        self.assertIn("cleanup", self.components.calls)

    def test_mapping_eval_gate_opens_on_pass(self):
        exit_code, report = run(
            make_directive(), self.components,
            mapping_eval_hook=lambda run_id: True)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertIn("arrival", self.components.calls)

    def test_arrival_nonzero_is_recorded_not_reinterpreted(self):
        self.components.arrival_rc = 1
        exit_code, report = run(make_directive(), self.components)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual("completed", report["result"])
        entry = [p for p in report["phases"]
                 if p["phase"] == "arrival"][0]
        self.assertEqual(1, entry["exit_code"])
        self.assertEqual("failed", entry["status"])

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

    def test_archive_hook_is_called_when_connected(self):
        archived = []
        exit_code, report = run(
            make_directive(), self.components,
            archive_hook=archived.append)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual(["i145-run-20261206"], archived)
        statuses = {p["phase"]: p["status"] for p in report["phases"]}
        self.assertEqual("ok", statuses["archive"])

    def test_phase_subset_skips_unselected(self):
        exit_code, report = run(
            make_directive(phases=["mapping", "cleanup"]),
            self.components)
        self.assertEqual(rs.EXIT_OK, exit_code)
        self.assertEqual(["acquire", "mapping", "cleanup", "release"],
                         self.components.calls)


if __name__ == "__main__":
    unittest.main()
