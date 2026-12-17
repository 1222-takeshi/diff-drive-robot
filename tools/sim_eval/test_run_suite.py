import contextlib
import copy
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import yaml

from tools.sim_eval import run_session as rs
from tools.sim_eval import run_suite
from tools.sim_eval.test_aggregate_suite import make_entry, make_summary

TARGET = "a" * 40
PLAYER = "b" * 40


def make_element(run_id, scenario="plain", **overrides):
    element = {"format_version": 1, "run_id": run_id,
               "scenario": scenario,
               "target": {"commit": "main"},
               "player": {"commit": "main", "scenario": scenario}}
    element.update(overrides)
    return element


def make_suite(elements, **overrides):
    suite = {"format_version": 1, "suite_id": "i290-suite-20261210",
             "sessions": elements}
    suite.update(overrides)
    return suite


class FakeComponents:
    """The component surface validate_suite and run_suite touch."""

    def __init__(self, archive_root):
        self.target_repo = Path("/fake/diff-drive-robot")
        self.player_repo = Path("/fake/robots-unity-sim")
        self.archive_root = Path(archive_root)
        self.commits = {(str(self.target_repo), "main"): TARGET,
                        (str(self.player_repo), "main"): PLAYER,
                        (str(self.player_repo), "HEAD"): PLAYER}
        self.existing_run_ids = set()
        self.archive_calls = []

    def resolve_commit(self, repo, ref):
        return self.commits.get((str(repo), ref))

    def run_id_exists(self, run_id):
        return run_id in self.existing_run_ids \
            or (self.archive_root / run_id).exists()

    def archive(self, run_id):
        self.archive_calls.append(run_id)
        return {"archive_dir": str(self.archive_root / run_id)}


class FakeSessionRunner:
    """Scripted sessions; each run leaves an archive directory."""

    def __init__(self, outcomes, archive_root):
        self.outcomes = outcomes
        self.archive_root = Path(archive_root)
        self.calls = []

    def __call__(self, raw, components, mapping_eval_hook=None,
                 archive_hook=None, expected_minutes=None, suite=None,
                 sweep=None):
        run_id = raw["run_id"]
        self.calls.append({"run_id": run_id, "suite": suite,
                           "sweep": sweep, "raw": raw})
        exit_code, result, failure_class = self.outcomes[run_id]
        (self.archive_root / run_id).mkdir(parents=True,
                                           exist_ok=True)
        report = {"run_id": run_id, "scenario": raw["scenario"],
                  "result": result, "failure_class": failure_class}
        return exit_code, report


OK = (rs.EXIT_OK, "completed", None)
INFRA = (rs.EXIT_INFRA, "infra_failure", "infrastructure")
ABORTED = (rs.EXIT_ABORTED, "aborted", None)
REFUSED = (rs.EXIT_REFUSED, "refused", None)


class MergeElements(unittest.TestCase):
    def test_defaults_and_overrides(self):
        raw = {"format_version": 1,
               "defaults": {"target": {"commit": "main"},
                            "player": {"commit": "main"},
                            "phases": ["player", "deploy"]},
               "sessions": [
                   {"scenario": "plain",
                    "player": {"scenario": "plain"}},
                   {"scenario": "house",
                    "player": {"scenario": "house"},
                    "target": {"commit": "other"},
                    "phases": ["player"]}]}
        elements = run_suite.build_elements(raw, ".")
        self.assertEqual("main", elements[0]["target"]["commit"])
        self.assertEqual("main", elements[0]["player"]["commit"])
        self.assertEqual("plain", elements[0]["player"]["scenario"])
        self.assertEqual(["player", "deploy"], elements[0]["phases"])
        # target merges key by key; phases are replaced as a whole.
        self.assertEqual("other", elements[1]["target"]["commit"])
        self.assertEqual(["player"], elements[1]["phases"])

    def test_referenced_directive_is_a_layer(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            (base / "one.yaml").write_text(
                yaml.safe_dump(make_element("i290-ref-1")),
                encoding="utf-8")
            raw = {"format_version": 1,
                   "defaults": {"memo": "from defaults"},
                   "sessions": [{"directive": "one.yaml",
                                 "memo": "element wins"}]}
            elements = run_suite.build_elements(raw, base)
            self.assertEqual("i290-ref-1", elements[0]["run_id"])
            self.assertEqual("element wins", elements[0]["memo"])
            self.assertNotIn("directive", elements[0])

    def test_format_version_defaults_to_1(self):
        element = make_element("i290-a")
        del element["format_version"]
        raw = {"format_version": 1, "sessions": [element]}
        elements = run_suite.build_elements(raw, ".")
        self.assertEqual(1, elements[0]["format_version"])
        retry = make_element("i290-b", format_version=2,
                             retry={"of_run_id": "i290-a",
                                    "reason": "error"})
        raw = {"format_version": 1, "sessions": [retry]}
        elements = run_suite.build_elements(raw, ".")
        self.assertEqual(2, elements[0]["format_version"])

    def test_missing_referenced_directive_is_an_error(self):
        raw = {"format_version": 1,
               "sessions": [{"directive": "no-such.yaml"}]}
        with self.assertRaises(run_suite.SuiteError):
            run_suite.build_elements(raw, ".")

    def test_sessions_must_be_a_non_empty_list(self):
        for bad in (None, [], "plain"):
            raw = {"format_version": 1, "sessions": bad}
            with self.assertRaises(run_suite.SuiteError):
                run_suite.build_elements(raw, ".")


class ValidateSuite(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.components = FakeComponents(self.tmp.name)

    def validate(self, raw):
        return run_suite.validate_suite(raw, self.components)

    def test_valid_suite(self):
        suite = self.validate(make_suite(
            [make_element("i290-a"), make_element("i290-b")]))
        self.assertEqual("i290-suite-20261210", suite.suite_id)
        self.assertEqual(["i290-a", "i290-b"],
                         [e["run_id"] for e in suite.elements])

    def test_format_version_is_required_and_known(self):
        for bad in (None, 2, "1"):
            raw = make_suite([make_element("i290-a")],
                             format_version=bad)
            with self.assertRaises(run_suite.SuiteError):
                self.validate(raw)

    def test_invalid_element_fails_the_suite(self):
        raw = make_suite([make_element("i290-a", scenario="moon")])
        with self.assertRaises(run_suite.SuiteError):
            self.validate(raw)

    def test_duplicate_run_ids_are_refused(self):
        raw = make_suite([make_element("i290-a"),
                          make_element("i290-a")])
        with self.assertRaises(run_suite.SuiteError):
            self.validate(raw)

    def test_generated_run_ids_can_collide_and_are_refused(self):
        first = make_element("x")
        del first["run_id"]
        second = make_element("y")
        del second["run_id"]
        raw = make_suite([first, second])
        with self.assertRaises(run_suite.SuiteError):
            self.validate(raw)

    def test_suite_id_must_not_equal_an_element_run_id(self):
        raw = make_suite([make_element("i290-a")], suite_id="i290-a")
        with self.assertRaises(run_suite.SuiteError):
            self.validate(raw)

    def test_suite_id_is_generated_from_the_memo(self):
        raw = make_suite([make_element("i290-a")],
                         memo="suite runner #290")
        del raw["suite_id"]
        suite = self.validate(raw)
        self.assertTrue(suite.suite_id.startswith("i290-suite-"))

    def test_suite_id_generation_avoids_taken_names(self):
        raw = make_suite([make_element("i290-a")], memo="no issue")
        del raw["suite_id"]
        suite = self.validate(raw)
        self.components.existing_run_ids.add(suite.suite_id)
        again = self.validate(raw)
        self.assertEqual(f"{suite.suite_id}-2", again.suite_id)


class RunSuite(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.components = FakeComponents(self.tmp.name)

    def run_suite(self, raw, outcomes, **kwargs):
        runner = FakeSessionRunner(outcomes, self.tmp.name)
        kwargs.setdefault("log", lambda line: None)
        kwargs.setdefault("session_runner", runner)
        code, report = run_suite.run_suite(
            raw, self.components, archive_root=self.tmp.name, **kwargs)
        return code, report, runner

    def test_elements_run_in_order_with_membership(self):
        raw = make_suite([make_element("i290-a"),
                          make_element("i290-b"),
                          make_element("i290-c")])
        outcomes = {run_id: OK
                    for run_id in ("i290-a", "i290-b", "i290-c")}
        code, report, runner = self.run_suite(raw, outcomes)
        self.assertEqual(run_suite.EXIT_OK, code)
        self.assertEqual("completed", report["result"])
        self.assertIsNone(report["abort"])
        self.assertEqual(["i290-a", "i290-b", "i290-c"],
                         [call["run_id"] for call in runner.calls])
        self.assertEqual(
            [{"id": "i290-suite-20261210", "index": 0},
             {"id": "i290-suite-20261210", "index": 1},
             {"id": "i290-suite-20261210", "index": 2}],
            [call["suite"] for call in runner.calls])
        self.assertEqual("i290-b",
                         report["elements"][1]["final_run_id"])

    def test_a_failed_element_does_not_stop_the_suite(self):
        raw = make_suite([make_element("i290-a"),
                          make_element("i290-b"),
                          make_element("i290-c")])
        outcomes = {"i290-a": OK, "i290-b": ABORTED, "i290-c": OK}
        code, report, runner = self.run_suite(raw, outcomes)
        self.assertEqual(run_suite.EXIT_ELEMENT_FAILED, code)
        self.assertEqual("completed", report["result"])
        self.assertEqual(3, len(runner.calls))

    def test_two_consecutive_infra_failures_abort(self):
        raw = make_suite([make_element("i290-a"),
                          make_element("i290-b"),
                          make_element("i290-c")])
        outcomes = {"i290-a": INFRA, "i290-b": INFRA, "i290-c": OK}
        code, report, runner = self.run_suite(raw, outcomes)
        self.assertEqual(run_suite.EXIT_INFRA_ABORT, code)
        self.assertEqual("aborted", report["result"])
        self.assertEqual("infrastructure_streak",
                         report["abort"]["reason"])
        self.assertEqual(2, len(runner.calls))
        self.assertEqual("not_run", report["elements"][2]["status"])

    def test_infra_streak_resets_on_a_clean_element(self):
        raw = make_suite([make_element(f"i290-{c}") for c in "abcd"])
        outcomes = {"i290-a": INFRA, "i290-b": OK, "i290-c": INFRA,
                    "i290-d": OK}
        code, report, runner = self.run_suite(raw, outcomes)
        self.assertEqual(run_suite.EXIT_ELEMENT_FAILED, code)
        self.assertEqual(4, len(runner.calls))

    def test_refusal_aborts_the_suite(self):
        raw = make_suite([make_element("i290-a"),
                          make_element("i290-b")])
        outcomes = {"i290-a": REFUSED, "i290-b": OK}
        code, report, runner = self.run_suite(raw, outcomes)
        self.assertEqual(run_suite.EXIT_REFUSED, code)
        self.assertEqual("refused", report["abort"]["reason"])
        self.assertEqual(1, len(runner.calls))
        self.assertEqual("not_run", report["elements"][1]["status"])

    def test_invalid_suite_runs_nothing(self):
        raw = make_suite([make_element("i290-a", scenario="moon")])
        code, report, runner = self.run_suite(raw, {})
        self.assertEqual(run_suite.EXIT_INVALID, code)
        self.assertEqual("invalid", report["result"])
        self.assertEqual([], runner.calls)

    def test_invalid_max_retries_is_an_input_error(self):
        raw = make_suite([make_element("i290-a")])
        code, report, runner = self.run_suite(
            raw, {"i290-a": OK}, max_retries=-1)
        self.assertEqual(run_suite.EXIT_INVALID, code)
        self.assertEqual([], runner.calls)


class RunSuiteRetries(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.components = FakeComponents(self.tmp.name)
        self.decisions = {}
        self.decide_calls = []

    def decide(self, run_dir, max_retries):
        run_id = Path(run_dir).name
        self.decide_calls.append(run_id)
        return self.decisions[run_id]

    def build(self, raw, decision):
        new = dict(raw)
        new["format_version"] = 2
        new["run_id"] = decision["new_run_id"]
        new["retry"] = {"of_run_id": decision["run_id"],
                        "root_run_id": decision["run_id"],
                        "reason": decision["reason"], "attempt": 1}
        return new

    def decision(self, run_id, state, allowed, new_run_id=None):
        return {"run_id": run_id, "scenario": "plain", "state": state,
                "eligible": allowed, "reason": state if allowed else None,
                "allowed": allowed, "attempt": 0,
                "new_attempt": 1 if allowed else None,
                "new_run_id": new_run_id,
                "blocked_by": None if allowed else "not eligible"}

    def run_with_reported_ids(self, archive_root, outcomes, reported_ids):
        raw = make_suite([make_element("i290-a")])
        runner = FakeSessionRunner(outcomes, archive_root)

        def run(raw, *args, **kwargs):
            code, report = runner(raw, *args, **kwargs)
            run_id = raw["run_id"]
            report["run_id"] = reported_ids.get(run_id, run_id)
            return code, report

        return run_suite.run_suite(
            raw, FakeComponents(archive_root), archive_root=archive_root,
            max_retries=2, session_runner=run, decide_retry=self.decide,
            build_retry=self.build, log=lambda line: None)

    def assert_invalid_id_record(self, records, run_id):
        self.assertEqual(1, len(records))
        record = records[0]
        self.assertEqual({"of_run_id", "decision_error"}, set(record))
        self.assertEqual(run_id, record["of_run_id"])
        self.assertIn("run_id: invalid run identifier",
                      record["decision_error"])

    def test_invalid_reported_ids_are_refused(self):
        root = Path(self.tmp.name)
        outside = root / "outside"
        outside.mkdir()
        invalid_ids = ("../outside", str(outside), "a/b", "i290-a\n",
                       "a..b", "-i290-a", 7, ["i290-a"])
        for index, run_id in enumerate(invalid_ids):
            with self.subTest(run_id=run_id):
                self.decide_calls.clear()
                code, report = self.run_with_reported_ids(
                    root / f"archive-{index}", {"i290-a": ABORTED},
                    {"i290-a": run_id})
                self.assertEqual([], self.decide_calls)
                self.assertEqual(run_suite.EXIT_ELEMENT_FAILED, code)
                self.assertEqual("completed", report["result"])
                entry = report["elements"][0]
                self.assertEqual(rs.EXIT_ABORTED, entry["final_exit_code"])
                self.assertEqual("aborted", entry["final_result"])
                self.assertEqual(run_id, entry["run_id"])
                self.assertEqual(run_id, entry["final_run_id"])
                self.assert_invalid_id_record(entry["retries"], run_id)

    def test_invalid_id_reported_by_retry_is_refused(self):
        self.decisions["i290-a"] = self.decision(
            "i290-a", "error", True, "i290-a-retry1")
        code, report = self.run_with_reported_ids(
            self.tmp.name, {"i290-a": ABORTED, "i290-a-retry1": OK},
            {"i290-a-retry1": "i290-a-retry1\n"})
        self.assertEqual(["i290-a"], self.decide_calls)
        self.assertEqual(run_suite.EXIT_OK, code)
        entry = report["elements"][0]
        self.assertEqual(rs.EXIT_OK, entry["final_exit_code"])
        self.assertEqual("i290-a-retry1\n", entry["final_run_id"])
        self.assertEqual("i290-a-retry1", entry["retries"][0]["new_run_id"])
        self.assert_invalid_id_record(entry["retries"][1:],
                                      "i290-a-retry1\n")

    def test_missing_or_unarchived_reported_id_skips_retry(self):
        for index, run_id in enumerate((None, "unarchived")):
            with self.subTest(run_id=run_id):
                code, report = self.run_with_reported_ids(
                    Path(self.tmp.name) / f"archive-{index}",
                    {"i290-a": OK}, {"i290-a": run_id})
                self.assertEqual(run_suite.EXIT_OK, code)
                self.assertEqual([], self.decide_calls)
                self.assertEqual([], report["elements"][0]["retries"])

    def test_eligible_element_is_retried_with_same_membership(self):
        raw = make_suite([make_element("i290-a")])
        outcomes = {"i290-a": ABORTED, "i290-a-retry1": OK}
        self.decisions = {
            "i290-a": self.decision("i290-a", "error", True,
                                    "i290-a-retry1"),
            "i290-a-retry1": self.decision("i290-a-retry1", "pass",
                                           False)}
        runner = FakeSessionRunner(outcomes, self.tmp.name)
        code, report = run_suite.run_suite(
            raw, self.components, archive_root=self.tmp.name,
            max_retries=2, session_runner=runner,
            decide_retry=self.decide, build_retry=self.build,
            log=lambda line: None)
        self.assertEqual(run_suite.EXIT_OK, code)
        self.assertEqual(["i290-a", "i290-a-retry1"],
                         [call["run_id"] for call in runner.calls])
        self.assertEqual({"id": "i290-suite-20261210", "index": 0},
                         runner.calls[1]["suite"])
        entry = report["elements"][0]
        self.assertEqual("i290-a-retry1", entry["final_run_id"])
        self.assertEqual(2, len(entry["retries"]))
        self.assertTrue(entry["retries"][0]["allowed"])
        self.assertFalse(entry["retries"][1]["allowed"])

    def test_no_retries_without_a_limit(self):
        raw = make_suite([make_element("i290-a")])
        runner = FakeSessionRunner({"i290-a": ABORTED}, self.tmp.name)
        code, report = run_suite.run_suite(
            raw, self.components, archive_root=self.tmp.name,
            session_runner=runner, decide_retry=self.decide,
            build_retry=self.build, log=lambda line: None)
        self.assertEqual(run_suite.EXIT_ELEMENT_FAILED, code)
        self.assertEqual([], self.decide_calls)
        self.assertEqual([], report["elements"][0]["retries"])

    def test_a_fail_is_not_retried(self):
        raw = make_suite([make_element("i290-a")])
        outcomes = {"i290-a": (rs.EXIT_OK, "completed", None)}
        self.decisions = {"i290-a": self.decision("i290-a", "fail",
                                                  False)}
        runner = FakeSessionRunner(outcomes, self.tmp.name)
        code, report = run_suite.run_suite(
            raw, self.components, archive_root=self.tmp.name,
            max_retries=2, session_runner=runner,
            decide_retry=self.decide, build_retry=self.build,
            log=lambda line: None)
        self.assertEqual(run_suite.EXIT_OK, code)
        self.assertEqual(1, len(runner.calls))
        self.assertFalse(report["elements"][0]["retries"][0]["allowed"])


SWEEP_BASES = {
    "profile": {"/**": {"ros__parameters": {
        "vehicle": {"wheel_diameter_m": 0.067183}}}},
    "base_driver": {"base_driver": {"ros__parameters": {
        "wheel_radius": 0.0335915}}},
    "go_to_goal": {"/go_to_goal": {"ros__parameters": {
        "max_linear_speed": 0.20}}},
}


def fake_base_loader(kind, target_repo, target_commit, player_repo,
                     player_commit):
    return copy.deepcopy(SWEEP_BASES[kind])


def make_sweep_suite(**sweep_overrides):
    sweep = {"id": "i293-sweep-20261210",
             "parameters": {
                 "profile.vehicle.wheel_diameter_m": [0.067183,
                                                      0.063824],
                 "base_driver.wheel_radius": [0.0335915]}}
    sweep.update(sweep_overrides)
    return make_suite([make_element("i293-sweep")], sweep=sweep)


class SweepExpansion(unittest.TestCase):
    """The sweep block of a suite directive (Issue #293)."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.components = FakeComponents(self.tmp.name)

    def validate(self, raw):
        return run_suite.validate_suite(
            raw, self.components, base_loader=fake_base_loader)

    def test_the_grid_expands_into_supplied_elements(self):
        suite = self.validate(make_sweep_suite())
        self.assertEqual(["i293-sweep-g1", "i293-sweep-g2"],
                         [e["run_id"] for e in suite.elements])
        self.assertEqual(
            [{"id": "i293-sweep-20261210", "point": "g1",
              "parameters": {
                  "profile.vehicle.wheel_diameter_m": 0.067183,
                  "base_driver.wheel_radius": 0.0335915}},
             {"id": "i293-sweep-20261210", "point": "g2",
              "parameters": {
                  "profile.vehicle.wheel_diameter_m": 0.063824,
                  "base_driver.wheel_radius": 0.0335915}}],
            suite.sweeps)
        for element, diameter in zip(suite.elements,
                                     (0.067183, 0.063824)):
            self.assertEqual(2, element["format_version"])
            profile = yaml.safe_load(
                Path(element["player"]["profile"]).read_text(
                    encoding="utf-8"))
            params = profile["/**"]["ros__parameters"]
            self.assertEqual(diameter,
                             params["vehicle"]["wheel_diameter_m"])
            base_driver = yaml.safe_load(
                Path(element["params"]["base_driver"]).read_text(
                    encoding="utf-8"))
            self.assertEqual(
                0.0335915,
                base_driver["base_driver"]["ros__parameters"]
                ["wheel_radius"])
            self.assertTrue(element["player"]["profile"].startswith(
                str(Path(self.tmp.name) / "i290-suite-20261210-supply")))

    def test_combinations_become_points(self):
        raw = make_sweep_suite()
        del raw["sweep"]["parameters"]
        raw["sweep"]["combinations"] = [
            {"go_to_goal.max_linear_speed": 0.12}]
        suite = self.validate(raw)
        self.assertEqual(["i293-sweep-g1"],
                         [e["run_id"] for e in suite.elements])
        element = suite.elements[0]
        self.assertIn("go_to_goal", element["params"])
        self.assertNotIn("profile", element["player"])

    def test_a_sweep_element_needs_an_explicit_run_id(self):
        raw = make_sweep_suite()
        del raw["sessions"][0]["run_id"]
        with self.assertRaises(run_suite.SuiteError):
            self.validate(raw)

    def test_a_retry_element_cannot_be_swept(self):
        raw = make_sweep_suite()
        raw["sessions"][0]["format_version"] = 2
        raw["sessions"][0]["retry"] = {"of_run_id": "i293-earlier",
                                       "reason": "error"}
        with self.assertRaises(run_suite.SuiteError):
            self.validate(raw)

    def test_an_unknown_parameter_fails_the_suite(self):
        raw = make_sweep_suite(parameters={
            "profile.vehicle.weight_kg": [1.0]})
        with self.assertRaises(run_suite.SuiteError):
            self.validate(raw)

    def test_the_sweep_id_defaults_to_the_suite_id(self):
        raw = make_sweep_suite()
        del raw["sweep"]["id"]
        suite = self.validate(raw)
        self.assertEqual("i290-suite-20261210",
                         suite.sweeps[0]["id"])

    def test_points_run_with_their_membership(self):
        raw = make_sweep_suite()
        outcomes = {"i293-sweep-g1": OK, "i293-sweep-g2": OK}
        runner = FakeSessionRunner(outcomes, self.tmp.name)
        code, report = run_suite.run_suite(
            raw, self.components, archive_root=self.tmp.name,
            session_runner=runner, base_loader=fake_base_loader,
            log=lambda line: None)
        self.assertEqual(run_suite.EXIT_OK, code)
        self.assertEqual(
            [{"id": "i293-sweep-20261210", "point": "g1",
              "parameters": {
                  "profile.vehicle.wheel_diameter_m": 0.067183,
                  "base_driver.wheel_radius": 0.0335915}},
             {"id": "i293-sweep-20261210", "point": "g2",
              "parameters": {
                  "profile.vehicle.wheel_diameter_m": 0.063824,
                  "base_driver.wheel_radius": 0.0335915}}],
            [call["sweep"] for call in runner.calls])
        self.assertEqual("g2", report["elements"][1]["sweep"]["point"])


class MainAggregate(unittest.TestCase):
    """--aggregate: opt-in wiring of aggregate_suite after the report."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.report_path = self.root / "suite-report.json"
        self.tables_path = self.root / "suite-report-tables.json"

    def add_run(self, run_id, status="pass"):
        run_dir = self.root / run_id
        run_dir.mkdir()
        (run_dir / "result_summary.json").write_text(json.dumps(
            make_summary([make_entry(run_id, "mapping", status,
                                     path=str(run_dir))])))

    def main(self, final_run_id, exit_code, *flags):
        report = {"tool": "tools.sim_eval.run_suite", "elements": [
            {"index": 0, "final_run_id": final_run_id},
            {"index": 1, "status": "not_run"}]}
        out, err = io.StringIO(), io.StringIO()
        with mock.patch.object(run_suite, "load_suite",
                                  return_value={}), \
                mock.patch.object(run_suite, "run_suite",
                                  return_value=(exit_code, report)), \
                contextlib.redirect_stdout(out), \
                contextlib.redirect_stderr(err):
            code = run_suite.main(
                ["suite.yaml", "--archive-root", str(self.root), *flags])
        return code, out.getvalue(), err.getvalue()

    def components_archive(self):
        return mock.patch.object(
            run_suite.rs, "RealComponents",
            side_effect=lambda **kw: mock.Mock(
                archive_root=kw["archive_root"]))

    def test_aggregate_writes_tables_and_prints_markdown(self):
        self.add_run("el-1", "fail")
        with self.components_archive():
            code, out, _ = self.main(
                "el-1", run_suite.EXIT_ELEMENT_FAILED,
                "--report", str(self.report_path), "--aggregate")
        self.assertEqual(run_suite.EXIT_ELEMENT_FAILED, code)
        tables = json.loads(self.tables_path.read_text())
        self.assertEqual(["el-1"], [r["run_id"] for r in tables["runs"]])
        self.assertEqual("fail", tables["runs"][0]["kinds"]["mapping"]
                         ["status"])
        self.assertIn("## Suite aggregation", out)

    def test_default_does_not_aggregate(self):
        self.add_run("el-1")
        with self.components_archive():
            code, out, _ = self.main(
                "el-1", run_suite.EXIT_OK,
                "--report", str(self.report_path))
        self.assertEqual(run_suite.EXIT_OK, code)
        self.assertFalse(self.tables_path.exists())
        self.assertNotIn("Suite aggregation", out)

    def test_aggregation_failure_keeps_suite_exit_code(self):
        # The final run is not under the archive root.
        with self.components_archive():
            code, _, err = self.main(
                "gone-1", run_suite.EXIT_OK,
                "--report", str(self.report_path), "--aggregate")
            self.assertEqual(run_suite.EXIT_AGGREGATE_FAILED, code)
            self.assertIn("aggregation failed", err)
            code, _, _ = self.main(
                "gone-1", run_suite.EXIT_INFRA_ABORT,
                "--report", str(self.report_path), "--aggregate")
        self.assertEqual(run_suite.EXIT_INFRA_ABORT, code)
        self.assertFalse(self.tables_path.exists())

    def test_invalid_suite_is_not_aggregated(self):
        with self.components_archive():
            code, out, err = self.main(
                "el-1", run_suite.EXIT_INVALID,
                "--report", str(self.report_path), "--aggregate")
        self.assertEqual(run_suite.EXIT_INVALID, code)
        self.assertEqual("", err)
        self.assertNotIn("Suite aggregation", out)
        self.assertFalse(self.tables_path.exists())

    def test_aggregate_needs_report(self):
        with contextlib.redirect_stderr(io.StringIO()), \
                self.assertRaises(SystemExit) as cm:
            run_suite.main(["suite.yaml", "--aggregate"])
        self.assertEqual(2, cm.exception.code)


if __name__ == "__main__":
    unittest.main()
