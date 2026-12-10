import hashlib
import json
import tempfile
import unittest
from pathlib import Path

import yaml

from tools.sim_eval import run_loop
from tools.sim_eval import run_suite

SHA_A = "a" * 40
SHA_B = "b" * 40


def write_summary(run_dir, run_id, scenario, subject, started_at,
                  entries):
    """Write a result_summary.json holding the given entries.

    `entries` are (kind, status, metrics) or (kind, status,
    metrics, canonical) tuples."""
    payload = {"format": "result-summary", "version": 1,
               "status": "confirmed",
               "generated_at": started_at,
               "generator": {"name": "test", "version": "1"},
               "entries": []}
    for spec in entries:
        kind, status, metrics = spec[0], spec[1], spec[2]
        canonical = spec[3] if len(spec) > 3 else True
        payload["entries"].append({
            "run": {"run_id": run_id, "robot": "diffdrive",
                    "repo": "diff-drive-robot", "mode": None,
                    "started_at": started_at,
                    "scenario": {"name": scenario},
                    "subject": {"git_sha": subject},
                    "path": str(run_dir)},
            "evaluation": {"kind": kind,
                           "tool": {"name": "test",
                                    "repo": "diff-drive-robot"},
                           "phase": kind},
            "verdict": {"status": status,
                        "source": {"file": "x.json", "field": "y"},
                        "criterion_ref": {"document": None,
                                          "embedded_values": None},
                        "reasons": []},
            "metrics": metrics,
            "exit_code": 0,
            "artifacts": ["x.json"],
            "canonical": canonical})
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "result_summary.json").write_text(
        json.dumps(payload), encoding="utf-8")


def write_baseline(path, runs, **overrides):
    data = {"format": "loop-baseline", "version": 1,
            "loop_id": "i301-loop-20261210",
            "runs": runs}
    data.update(overrides)
    path.write_text(json.dumps(data), encoding="utf-8")


def make_loop(suite="suite.yaml", baseline="baseline.json",
              **overrides):
    raw = {"format_version": 1, "loop_id": "i301-loop-20261210",
           "suite": suite, "baseline": baseline}
    raw.update(overrides)
    return raw


class FakeComponents:
    def __init__(self, archive_root):
        self.archive_root = Path(archive_root)


class FakeSuiteRunner:
    """Stands in for run_suite.run_suite: fabricates the suite
    report and the archived runs' summaries."""

    def __init__(self, archive_root, exit_code, runs):
        """`runs` are (run_id, scenario, subject, started_at,
        entries) tuples to archive."""
        self.archive_root = Path(archive_root)
        self.exit_code = exit_code
        self.runs = runs
        self.calls = []

    def __call__(self, raw_suite, components, base_dir,
                 max_retries, expected_minutes, archive_root):
        self.calls.append({"raw_suite": raw_suite,
                           "base_dir": base_dir,
                           "max_retries": max_retries})
        elements = []
        for index, (run_id, scenario, subject, started_at,
                    entries) in enumerate(self.runs):
            write_summary(self.archive_root / run_id, run_id,
                          scenario, subject, started_at, entries)
            elements.append({
                "index": index, "run_id": run_id,
                "scenario": scenario, "exit_code": 0,
                "result": "completed", "failure_class": None,
                "retries": [], "final_run_id": run_id,
                "final_exit_code": 0, "final_result": "completed",
                "final_failure_class": None})
        report = {"tool": "tools.sim_eval.run_suite",
                  "suite_id": "i301-suite-20261210",
                  "result": "completed", "abort": None,
                  "elements": elements}
        return self.exit_code, report


BASE_RUN = ("base-1", "plain", SHA_A, "2026-12-09T00:00:00+00:00",
            [("mapping", "pass", {"wall_reproduction_min": 0.99}),
             ("arrival", "pass", {"successes": 9})])
CUR_OK = ("cur-1", "plain", SHA_B, "2026-12-10T00:00:00+00:00",
          [("mapping", "pass", {"wall_reproduction_min": 0.98}),
           ("arrival", "pass", {"successes": 9})])


class LoopTestCase(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.archive = self.root / "archive"
        self.archive.mkdir()
        (self.root / "suite.yaml").write_text(
            yaml.safe_dump({"format_version": 1,
                            "suite_id": "i301-suite-20261210",
                            "sessions": [{"scenario": "plain"}]}),
            encoding="utf-8")
        self.components = FakeComponents(self.archive)

    def write_baseline_runs(self, runs):
        for run_id, scenario, subject, started_at, entries in runs:
            write_summary(self.archive / run_id, run_id, scenario,
                          subject, started_at, entries)
        write_baseline(self.root / "baseline.json",
                       [r[0] for r in runs])

    def run_loop(self, runner, raw=None, **kwargs):
        return run_loop.run_loop(
            raw if raw is not None else make_loop(),
            self.components, base_dir=str(self.root),
            archive_root=self.archive, suite_runner=runner,
            log=lambda line: None, **kwargs)


class TestValidateLoop(LoopTestCase):
    def test_minimal(self):
        loop = run_loop.validate_loop(make_loop(),
                                      base_dir=str(self.root))
        self.assertEqual(loop.loop_id, "i301-loop-20261210")
        self.assertEqual(loop.suite_path, self.root / "suite.yaml")
        self.assertEqual(loop.metric_rules, [])

    def test_default_loop_id_from_memo(self):
        raw = make_loop()
        del raw["loop_id"]
        raw["memo"] = "watch for Issue #301"
        loop = run_loop.validate_loop(raw, base_dir=str(self.root))
        self.assertTrue(loop.loop_id.startswith("i301-loop-"))

    def test_missing_suite(self):
        raw = make_loop()
        del raw["suite"]
        with self.assertRaises(run_loop.LoopError):
            run_loop.validate_loop(raw, base_dir=str(self.root))

    def test_suite_sha256_absent(self):
        loop = run_loop.validate_loop(make_loop(),
                                      base_dir=str(self.root))
        self.assertIsNone(loop.suite_sha256)

    def test_suite_sha256_accepted_and_normalized(self):
        digest = "AB" * 32
        loop = run_loop.validate_loop(
            make_loop(suite_sha256=digest), base_dir=str(self.root))
        self.assertEqual(loop.suite_sha256, digest.lower())

    def test_suite_sha256_malformed(self):
        for bad in ("abc", "g" * 64, "a" * 63, "a" * 65, 1234):
            with self.assertRaises(run_loop.LoopError):
                run_loop.validate_loop(
                    make_loop(suite_sha256=bad),
                    base_dir=str(self.root))

    def test_unknown_version(self):
        with self.assertRaises(run_loop.LoopError):
            run_loop.validate_loop(make_loop(format_version=9),
                                   base_dir=str(self.root))

    def test_bad_metric_rules(self):
        bad = [{"kind": "mapping", "metric": "m",
                "direction": "sideways", "max_regression": 0.1},
               {"kind": "mapping", "metric": "m",
                "direction": "higher_is_better",
                "max_regression": -0.1},
               {"kind": "mapping", "metric": "m",
                "direction": "higher_is_better",
                "max_regression": True}]
        for rule in bad:
            with self.assertRaises(run_loop.LoopError):
                run_loop.validate_loop(
                    make_loop(regression={"metric_rules": [rule]}),
                    base_dir=str(self.root))


class TestLoadBaseline(LoopTestCase):
    def test_entries_and_problems(self):
        self.write_baseline_runs([BASE_RUN])
        write_baseline(self.root / "baseline.json",
                       ["base-1", "ghost-run"])
        loaded = run_loop.load_baseline(self.root / "baseline.json",
                                        self.archive)
        self.assertEqual(len(loaded["entries"]), 2)
        self.assertEqual(loaded["problems"],
                         [{"run_id": "ghost-run",
                           "problem": "missing_summary"}])

    def test_wrong_format(self):
        (self.root / "baseline.json").write_text(
            json.dumps({"format": "other", "version": 1,
                        "runs": ["x"]}), encoding="utf-8")
        with self.assertRaises(run_loop.LoopError):
            run_loop.load_baseline(self.root / "baseline.json",
                                   self.archive)

    def test_non_canonical_entries_are_skipped(self):
        run_dir = self.archive / "base-1"
        write_summary(run_dir, "base-1", "plain", SHA_A,
                      "2026-12-09T00:00:00+00:00",
                      [("mapping", "pass", {}, True),
                       ("mapping", "fail", {}, False)])
        entries, problems = run_loop.load_run_entries(
            ["base-1"], self.archive)
        self.assertEqual(len(entries), 1)
        self.assertEqual(entries[0]["status"], "pass")
        self.assertEqual(problems, [])


class TestCompareAndDetect(unittest.TestCase):
    def view(self, run_id, scenario, kind, status, metrics=None,
             started_at="2026-12-10T00:00:00+00:00", subject=SHA_A):
        return {"run_id": run_id, "scenario": scenario,
                "subject": subject, "started_at": started_at,
                "kind": kind, "status": status,
                "metrics": metrics or {}}

    def test_pairing_missing_and_new(self):
        baseline = [self.view("b1", "plain", "mapping", "pass"),
                    self.view("b1", "plain", "arrival", "pass")]
        current = [self.view("c1", "plain", "mapping", "fail"),
                   self.view("c1", "house", "mapping", "pass")]
        cells, superseded = run_loop.compare_entry_sets(baseline,
                                                        current)
        by_key = {(c["scenario"], c["kind"]): c for c in cells}
        self.assertEqual(
            by_key[("plain", "mapping")]["current"]["status"],
            "fail")
        self.assertIsNone(by_key[("plain", "arrival")]["current"])
        self.assertIsNone(by_key[("house", "mapping")]["baseline"])
        findings, notes = run_loop.detect_regressions(cells, [])
        types = {(f["scenario"], f["kind"], f["type"])
                 for f in findings}
        self.assertIn(("plain", "mapping", "status_regression"),
                      types)
        self.assertIn(("plain", "arrival", "missing_entry"), types)
        self.assertEqual([n["type"] for n in notes], ["new_entry"])

    def test_latest_started_at_represents_the_side(self):
        baseline = [
            self.view("b-old", "plain", "mapping", "fail",
                      started_at="2026-12-01T00:00:00+00:00"),
            self.view("b-new", "plain", "mapping", "pass",
                      started_at="2026-12-09T00:00:00+00:00")]
        cells, superseded = run_loop.compare_entry_sets(baseline,
                                                        [])
        self.assertEqual(cells[0]["baseline"]["run_id"], "b-new")
        self.assertEqual(superseded["baseline"][0]["run_id"],
                         "b-old")

    def test_metric_rules(self):
        rules = [{"kind": "mapping",
                  "metric": "wall_reproduction_min",
                  "direction": "higher_is_better",
                  "max_regression": 0.02},
                 {"kind": "arrival", "metric": "stats.contacts",
                  "direction": "lower_is_better",
                  "max_regression": 0}]
        baseline = [
            self.view("b1", "plain", "mapping", "pass",
                      {"wall_reproduction_min": 0.99}),
            self.view("b1", "plain", "arrival", "pass",
                      {"stats": {"contacts": 0}})]
        current = [
            self.view("c1", "plain", "mapping", "pass",
                      {"wall_reproduction_min": 0.95}),
            self.view("c1", "plain", "arrival", "pass",
                      {"stats": {"contacts": 0}})]
        cells, _ = run_loop.compare_entry_sets(baseline, current)
        findings, _ = run_loop.detect_regressions(cells, rules)
        self.assertEqual(len(findings), 1)
        self.assertEqual(findings[0]["type"], "metric_regression")
        self.assertAlmostEqual(findings[0]["delta"], -0.04)

    def test_metric_within_tolerance_and_improvement(self):
        rules = [{"kind": "mapping", "metric": "m",
                  "direction": "higher_is_better",
                  "max_regression": 0.05}]
        baseline = [self.view("b1", "plain", "mapping", "fail",
                              {"m": 0.90})]
        current = [self.view("c1", "plain", "mapping", "pass",
                             {"m": 0.87})]
        cells, _ = run_loop.compare_entry_sets(baseline, current)
        findings, notes = run_loop.detect_regressions(cells, rules)
        self.assertEqual(findings, [])
        self.assertEqual([n["type"] for n in notes],
                         ["improvement"])


class TestRunLoop(LoopTestCase):
    def test_no_regressions(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [CUR_OK])
        exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_OK)
        self.assertEqual(report["result"], "no_regressions")
        self.assertEqual(report["findings"], [])
        self.assertEqual(report["current"]["runs"], ["cur-1"])
        self.assertEqual(len(runner.calls), 1)

    def test_status_regression(self):
        self.write_baseline_runs([BASE_RUN])
        cur = ("cur-1", "plain", SHA_B, "2026-12-10T00:00:00+00:00",
               [("mapping", "fail", {"wall_reproduction_min": 0.5}),
                ("arrival", "pass", {"successes": 9})])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [cur])
        exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_REGRESSIONS)
        self.assertEqual(report["result"], "regressions")
        self.assertEqual([f["type"] for f in report["findings"]],
                         ["status_regression"])

    def test_suite_aborted_still_compares(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive,
                                 run_suite.EXIT_REFUSED, [CUR_OK])
        exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_ABORTED)
        self.assertEqual(report["result"], "aborted")
        self.assertIn("comparison", report)

    def test_suite_invalid(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive,
                                 run_suite.EXIT_INVALID, [])
        exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_INVALID)
        self.assertEqual(report["result"], "invalid")

    def test_invalid_directive(self):
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [])
        exit_code, report = self.run_loop(
            runner, raw=make_loop(format_version=9))
        self.assertEqual(exit_code, run_loop.EXIT_INVALID)
        self.assertEqual(runner.calls, [])

    def test_baseline_without_entries_is_invalid(self):
        write_baseline(self.root / "baseline.json", ["ghost-run"])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [CUR_OK])
        exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_INVALID)
        self.assertEqual(runner.calls, [])

    def suite_digest(self):
        return hashlib.sha256(
            (self.root / "suite.yaml").read_bytes()).hexdigest()

    def test_suite_sha256_match_runs(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [CUR_OK])
        exit_code, report = self.run_loop(
            runner, raw=make_loop(suite_sha256=self.suite_digest()))
        self.assertEqual(exit_code, run_loop.EXIT_OK)
        self.assertEqual(len(runner.calls), 1)
        self.assertEqual(report["suite"]["sha256"],
                         {"declared": self.suite_digest(),
                          "actual": self.suite_digest()})

    def test_suite_sha256_mismatch_refuses_to_run(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [CUR_OK])
        declared = "0" * 64
        exit_code, report = self.run_loop(
            runner, raw=make_loop(suite_sha256=declared))
        self.assertEqual(exit_code, run_loop.EXIT_INVALID)
        self.assertEqual(report["result"], "invalid")
        self.assertEqual(runner.calls, [])
        self.assertIn("suite_sha256 mismatch", report["detail"])
        self.assertEqual(report["suite"]["sha256"],
                         {"declared": declared,
                          "actual": self.suite_digest()})

    def test_no_suite_sha256_in_report_when_undeclared(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [CUR_OK])
        exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_OK)
        self.assertNotIn("sha256", report["suite"])

    def test_summary_renders(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [CUR_OK])
        _, report = self.run_loop(runner)
        text = run_loop.render_summary(report)
        self.assertIn("i301-loop-20261210", text)
        self.assertIn("no_regressions", text)
        self.assertIn("plain", text)


if __name__ == "__main__":
    unittest.main()
