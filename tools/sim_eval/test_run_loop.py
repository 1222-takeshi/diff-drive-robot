import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml

from tools.sim_eval import run_loop
from tools.sim_eval import run_suite

SHA_A = "a" * 40
SHA_B = "b" * 40
INVALID_RUN_IDS = ("abc\n", "../escape", "a/b", "/tmp/abc", "a..b",
                   "-abc", ".abc", "_abc")
VALID_RUN_IDS = ["a.b_c-1", "cur-1-retry1", "1run"]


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


def write_manifest(run_dir, retry=None):
    """Write a run_manifest.json; `retry` is the retry lineage
    block ({"of_run_id": ..., "attempt": N}) or None for an
    original run."""
    data = {"run_id": run_dir.name}
    if retry is not None:
        data["retry"] = retry
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "run_manifest.json").write_text(
        json.dumps(data), encoding="utf-8")


def make_loop(suite="suite.yaml", baseline="baseline.json",
              **overrides):
    raw = {"format_version": 1, "loop_id": "i301-loop-20261210",
           "suite": suite, "baseline": baseline}
    raw.update(overrides)
    return raw


def make_replay(**overrides):
    raw = {"format_version": 2, "mode": "replay",
           "loop_id": "i319-loop-replay-20261210",
           "baseline": "baseline.json",
           "replay": {"current_runs": ["cur-1"]}}
    raw.update(overrides)
    return raw


class FakeComponents:
    def __init__(self, archive_root):
        self.archive_root = Path(archive_root)


class FakeSuiteRunner:
    """Stands in for run_suite.run_suite: fabricates the suite
    report and the archived runs' summaries."""

    def __init__(self, archive_root, exit_code, runs,
                 manifests=None):
        """`runs` are (run_id, scenario, subject, started_at,
        entries) tuples to archive. `manifests` optionally maps
        a run_id to the retry lineage block its run_manifest
        should carry."""
        self.archive_root = Path(archive_root)
        self.exit_code = exit_code
        self.runs = runs
        self.manifests = manifests or {}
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
            if run_id in self.manifests:
                write_manifest(self.archive_root / run_id,
                               retry=self.manifests[run_id])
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

    def test_replay_directive(self):
        loop = run_loop.validate_loop(make_replay(),
                                      base_dir=str(self.root))
        self.assertEqual(loop.mode, "replay")
        self.assertIsNone(loop.suite_path)
        self.assertEqual(loop.replay_current_runs, ["cur-1"])

    def test_replay_requires_version_2(self):
        with self.assertRaises(run_loop.LoopError):
            run_loop.validate_loop(make_replay(format_version=1),
                                   base_dir=str(self.root))

    def test_replay_refuses_a_suite(self):
        for extra in ({"suite": "suite.yaml"},
                      {"suite_sha256": "a" * 64}):
            with self.assertRaises(run_loop.LoopError):
                run_loop.validate_loop(make_replay(**extra),
                                       base_dir=str(self.root))

    def test_replay_current_runs_are_checked(self):
        for bad in (None, [], [""], ["cur-1", "cur-1"], "cur-1"):
            raw = make_replay(replay={"current_runs": bad})
            with self.assertRaises(run_loop.LoopError):
                run_loop.validate_loop(raw, base_dir=str(self.root))

    def test_replay_rejects_invalid_run_ids(self):
        for bad in INVALID_RUN_IDS:
            with self.subTest(run_id=bad):
                raw = make_replay(
                    replay={"current_runs": ["cur-1", bad]})
                with self.assertRaisesRegex(run_loop.LoopError,
                                            "invalid run identifier"):
                    run_loop.validate_loop(raw,
                                           base_dir=str(self.root))

    def test_replay_accepts_valid_run_ids(self):
        raw = make_replay(replay={"current_runs": VALID_RUN_IDS})
        loop = run_loop.validate_loop(raw, base_dir=str(self.root))
        self.assertEqual(loop.replay_current_runs, VALID_RUN_IDS)

    def test_execute_refuses_a_replay_block(self):
        raw = make_loop(format_version=2,
                        replay={"current_runs": ["cur-1"]})
        with self.assertRaises(run_loop.LoopError):
            run_loop.validate_loop(raw, base_dir=str(self.root))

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


class TestLoadLoop(LoopTestCase):
    def test_non_utf8_directive_is_a_loop_error(self):
        path = self.root / "loop.yaml"
        path.write_bytes(b"memo: \xff\n")
        with self.assertRaisesRegex(run_loop.LoopError,
                                    "cannot read loop directive"):
            run_loop.load_loop(path)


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

    def test_non_utf8_definition_is_a_loop_error(self):
        path = self.root / "baseline.json"
        path.write_bytes(b'{"memo": "\xff"}')
        with self.assertRaisesRegex(run_loop.LoopError,
                                    "cannot read baseline definition"):
            run_loop.load_baseline(path, self.archive)

    def test_rejects_invalid_run_ids_before_reading_any_run(self):
        path = self.root / "baseline.json"
        for bad in INVALID_RUN_IDS:
            with self.subTest(run_id=bad):
                write_baseline(path, ["base-1", bad])
                with patch.object(run_loop, "load_run_entries") as load:
                    with self.assertRaisesRegex(
                            run_loop.LoopError,
                            "invalid run identifier"):
                        run_loop.load_baseline(path, self.archive)
                    load.assert_not_called()

    def test_accepts_valid_run_ids(self):
        path = self.root / "baseline.json"
        write_baseline(path, VALID_RUN_IDS)
        loaded = run_loop.load_baseline(path, self.archive)
        self.assertEqual(loaded["runs"], VALID_RUN_IDS)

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

    def test_malformed_entries_container_is_one_problem(self):
        self.write_baseline_runs([BASE_RUN])
        run_dir = self.archive / "bad-run"
        run_dir.mkdir()
        path = run_dir / run_loop.SUMMARY_NAME
        # Falsey non-lists previously fell back to an empty list.
        for value in (5, True, "raw-value", {"raw-key": 1}, 0, False, ""):
            with self.subTest(value=value):
                path.write_text(json.dumps({
                    "format": run_loop.SUMMARY_FORMAT, "entries": value,
                }), encoding="utf-8")
                entries, problems = run_loop.load_run_entries(
                    ["bad-run", "base-1"], self.archive)
                self.assertEqual([entry["run_id"] for entry in entries],
                                 ["base-1", "base-1"])
                self.assertEqual(problems, [
                    {"run_id": "bad-run", "problem": "malformed_entries"},
                ])

    def test_absent_null_and_empty_entries_have_no_canonical_entries(self):
        run_dir = self.archive / "base-1"
        run_dir.mkdir()
        path = run_dir / run_loop.SUMMARY_NAME
        for fields in ({}, {"entries": None}, {"entries": []}):
            with self.subTest(fields=fields):
                path.write_text(json.dumps({
                    "format": run_loop.SUMMARY_FORMAT, **fields,
                }), encoding="utf-8")
                entries, problems = run_loop.load_run_entries(
                    ["base-1"], self.archive)
                self.assertEqual(entries, [])
                self.assertEqual(problems, [
                    {"run_id": "base-1", "problem": "no_canonical_entries"},
                ])

    def test_run_id_mismatch_leaves_no_canonical_entries(self):
        for internal_id in ("Base-1", 7):
            with self.subTest(internal_id=internal_id):
                write_summary(self.archive / "base-1", internal_id,
                              *BASE_RUN[1:4], [("mapping", "pass", {})])
                entries, problems = run_loop.load_run_entries(
                    ["base-1"], self.archive)
                self.assertEqual(entries, [])
                self.assertEqual(problems, [
                    {"run_id": "base-1", "problem": "run_id_mismatch"},
                    {"run_id": "base-1", "problem": "no_canonical_entries"},
                ])

    def test_mismatches_preserve_matching_entry_order(self):
        self.write_baseline_runs([BASE_RUN])
        path = self.archive / "base-1" / run_loop.SUMMARY_NAME
        summary = json.loads(path.read_text(encoding="utf-8"))
        first, last = summary["entries"]
        mismatch = {**first, "run": {**first["run"], "run_id": "other"}}
        summary["entries"] = [
            first, mismatch, {**mismatch, "canonical": False}, last]
        path.write_text(json.dumps(summary), encoding="utf-8")

        entries, problems = run_loop.load_run_entries(["base-1"], self.archive)
        self.assertEqual([(e["kind"], e["run_id"]) for e in entries],
                         [(e["evaluation"]["kind"], "base-1")
                          for e in (first, last)])
        self.assertEqual(problems, [
            {"run_id": "base-1", "problem": "run_id_mismatch"},
        ])

    def test_non_string_scenario_or_kind_is_a_malformed_entry(self):
        self.write_baseline_runs([BASE_RUN])
        path = self.archive / "base-1" / run_loop.SUMMARY_NAME
        for field in ("scenario", "kind"):
            for value in (["x"], {"x": 1}, 3, None):
                with self.subTest(field=field, value=value):
                    summary = json.loads(path.read_text(encoding="utf-8"))
                    first = summary["entries"][0]
                    if field == "scenario":
                        first["run"]["scenario"]["name"] = value
                    else:
                        first["evaluation"]["kind"] = value
                    path.write_text(json.dumps(summary), encoding="utf-8")
                    entries, problems = run_loop.load_run_entries(
                        ["base-1"], self.archive)
                    self.assertEqual([e["kind"] for e in entries],
                                     ["arrival"])
                    self.assertEqual(problems, [
                        {"run_id": "base-1",
                         "problem": "malformed_entry"}])
                    self.write_baseline_runs([BASE_RUN])

    def test_attempt_comes_from_the_manifest_lineage(self):
        self.write_baseline_runs([BASE_RUN])
        entries, _ = run_loop.load_run_entries(["base-1"],
                                               self.archive)
        self.assertEqual([e["attempt"] for e in entries], [0, 0])
        write_manifest(self.archive / "base-1",
                       retry={"of_run_id": "base-0",
                              "root_run_id": "base-0",
                              "attempt": 2})
        entries, _ = run_loop.load_run_entries(["base-1"],
                                               self.archive)
        self.assertEqual([e["attempt"] for e in entries], [2, 2])

    def test_attempt_ignores_manifest_for_another_run(self):
        self.write_baseline_runs([BASE_RUN])
        other_run = self.archive / "base-2"
        write_manifest(other_run, retry={"of_run_id": "base-0", "attempt": 2})
        manifest = other_run / run_loop.MANIFEST_NAME
        (self.archive / "base-1" / manifest.name).write_bytes(
            manifest.read_bytes())

        entries, problems = run_loop.load_run_entries(["base-1"], self.archive)
        self.assertEqual([e["attempt"] for e in entries], [0, 0])
        self.assertEqual(problems, [])

    def test_non_utf8_summary_is_an_unreadable_summary(self):
        self.write_baseline_runs([BASE_RUN])
        bad = self.archive / "bad-1"
        bad.mkdir()
        # Cut in the middle of a multibyte character.
        (bad / run_loop.SUMMARY_NAME).write_bytes(
            '{"memo": "あ'.encode("utf-8")[:-1])

        entries, problems = run_loop.load_run_entries(
            ["bad-1", "base-1"], self.archive)
        self.assertEqual([e["run_id"] for e in entries],
                         ["base-1", "base-1"])
        self.assertEqual(
            [(p["run_id"], p["problem"]) for p in problems],
            [("bad-1", "unreadable_summary")])

    def test_non_utf8_manifest_reads_as_attempt_zero(self):
        self.write_baseline_runs([BASE_RUN])
        (self.archive / "base-1" / run_loop.MANIFEST_NAME).write_bytes(
            b"\xff")

        entries, problems = run_loop.load_run_entries(["base-1"], self.archive)
        self.assertEqual([e["attempt"] for e in entries], [0, 0])
        self.assertEqual(problems, [])

    def test_invalid_run_ids_are_skipped_before_loading(self):
        for run_dir in (self.archive, self.root / "outside"):
            write_summary(run_dir, *BASE_RUN)
        invalid_ids = ("", "../outside", str(self.root / "outside"),
                       "a/b", "abc\n", "a..b", 7, ["cur-1"])

        for run_id in invalid_ids:
            with self.subTest(run_id=run_id):
                entries, problems = run_loop.load_run_entries(
                    [run_id], self.archive)
                self.assertEqual(entries, [])
                self.assertEqual(problems, [
                    {"run_id": run_id, "problem": "invalid_run_id"}])

    def test_run_attempt_reading(self):
        run_dir = self.archive / "run-x"
        self.assertEqual(run_loop._run_attempt(run_dir), 0)
        write_manifest(run_dir)
        self.assertEqual(run_loop._run_attempt(run_dir), 0)
        write_manifest(run_dir, retry={"of_run_id": "run-w",
                                       "attempt": 3})
        self.assertEqual(run_loop._run_attempt(run_dir), 3)
        write_manifest(run_dir, retry={"of_run_id": "run-w"})
        self.assertEqual(run_loop._run_attempt(run_dir), 1)

    def test_run_attempt_requires_exact_manifest_identity(self):
        run_dir = self.archive / "7"
        run_dir.mkdir()
        manifest = run_dir / run_loop.MANIFEST_NAME
        for identity in ({}, {"run_id": 7}, {"run_id": "7 "}):
            with self.subTest(identity=identity):
                manifest.write_text(json.dumps({
                    **identity, "retry": {"of_run_id": "6", "attempt": 3},
                }), encoding="utf-8")
                self.assertEqual(run_loop._run_attempt(run_dir), 0)


class TestCompareAndDetect(unittest.TestCase):
    def view(self, run_id, scenario, kind, status, metrics=None,
             started_at="2026-12-10T00:00:00+00:00", subject=SHA_A,
             attempt=0):
        return {"run_id": run_id, "scenario": scenario,
                "subject": subject, "started_at": started_at,
                "kind": kind, "status": status,
                "metrics": metrics or {}, "attempt": attempt}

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

    def test_findings_carry_provenance(self):
        rules = [{"kind": "mapping", "metric": "m",
                  "direction": "higher_is_better",
                  "max_regression": 0.02}]
        baseline = [
            self.view("b1", "plain", "mapping", "pass",
                      {"m": 0.99}, subject=SHA_A, attempt=1),
            self.view("b1", "plain", "arrival", "pass",
                      subject=SHA_A, attempt=1)]
        current = [
            self.view("c1", "plain", "mapping", "fail",
                      {"m": 0.90}, subject=SHA_B, attempt=2)]
        cells, _ = run_loop.compare_entry_sets(baseline, current)
        # Cells are sorted by (scenario, kind): arrival first.
        self.assertEqual(cells[1]["baseline"]["attempt"], 1)
        self.assertEqual(cells[1]["current"]["attempt"], 2)
        findings, _ = run_loop.detect_regressions(cells, rules)
        by_type = {}
        for finding in findings:
            by_type.setdefault(finding["type"], []).append(finding)
        status = by_type["status_regression"][0]
        self.assertEqual(status["cell_ref"], "/comparison/cells/1")
        self.assertEqual(status["baseline_subject"], SHA_A)
        self.assertEqual(status["current_subject"], SHA_B)
        self.assertEqual(status["baseline_attempt"], 1)
        self.assertEqual(status["current_attempt"], 2)
        metric = by_type["metric_regression"][0]
        self.assertEqual(metric["cell_ref"], "/comparison/cells/1")
        self.assertEqual(metric["baseline_attempt"], 1)
        self.assertEqual(metric["current_attempt"], 2)
        missing = by_type["missing_entry"][0]
        self.assertEqual(missing["cell_ref"],
                         "/comparison/cells/0")
        self.assertEqual(missing["baseline_subject"], SHA_A)
        self.assertEqual(missing["baseline_attempt"], 1)
        self.assertNotIn("current_subject", missing)
        self.assertNotIn("current_attempt", missing)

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

    def assert_invalid_suite_return(self, value):
        exit_code, report = self.run_loop(lambda *args, **kwargs: value)
        self.assertEqual(exit_code, run_loop.EXIT_INVALID)
        self.assertEqual(report["result"], "invalid")
        self.assertEqual(report["detail"],
                         "the suite runner returned an invalid outcome")
        self.assertIn("finished_at", report)
        for field in ("current", "comparison", "findings", "notes"):
            self.assertNotIn(field, report)
        suite_path = self.root / "suite.yaml"
        self.assertEqual(report["suite"], {
            "directive": str(suite_path),
            "sha256": {"actual": run_loop.file_sha256(suite_path)},
        })
        self.assertIn("- 結果: invalid", run_loop.render_summary(report))

    def test_malformed_suite_return_shape_is_invalid(self):
        self.write_baseline_runs([BASE_RUN])
        for value in (None, 23, "ab", {"a": 1, "b": 2}, (), (0,),
                      (0, {}, "extra"), {0, 1}):
            with self.subTest(suite_return=value):
                self.assert_invalid_suite_return(value)

    def test_malformed_suite_exit_code_is_invalid(self):
        class IntSubclass(int):
            pass

        self.write_baseline_runs([BASE_RUN])
        for code in (True, False, 2.0, "0", None, 99, -1,
                     IntSubclass(run_suite.EXIT_OK)):
            with self.subTest(suite_exit=code):
                self.assert_invalid_suite_return((code, {"elements": []}))

    def test_list_suite_return_compares_normally(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK, [CUR_OK])
        exit_code, report = self.run_loop(lambda *args: list(runner(*args)))
        self.assertEqual(exit_code, run_loop.EXIT_OK)
        self.assertEqual(report["result"], "no_regressions")
        self.assertEqual(report["suite"]["exit_code"], run_suite.EXIT_OK)
        self.assertEqual(report["suite"]["report"]["result"], "completed")
        self.assertEqual(report["current"]["runs"], ["cur-1"])
        self.assertEqual(len(report["comparison"]["cells"]), 2)

    def test_suite_element_failed_still_compares(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_ELEMENT_FAILED,
                                 [CUR_OK])
        exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_OK)
        self.assertEqual(report["result"], "no_regressions")
        self.assertEqual(report["current"]["runs"], ["cur-1"])
        self.assertEqual(len(report["comparison"]["cells"]), 2)

    def test_invalid_current_run_id_does_not_prevent_comparison(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [CUR_OK])

        def suite_runner(*args, **kwargs):
            exit_code, report = runner(*args, **kwargs)
            report["elements"][:0] = [
                {"final_run_id": 7}, {}, {"final_run_id": None}]
            return exit_code, report

        exit_code, report = self.run_loop(suite_runner)
        self.assertEqual(exit_code, run_loop.EXIT_OK)
        self.assertEqual(report["current"], {
            "runs": [7, "cur-1"],
            "problems": [{"run_id": 7, "problem": "invalid_run_id"}],
        })
        cells = report["comparison"]["cells"]
        self.assertEqual(
            [(cell["kind"], cell["baseline"]["run_id"],
              cell["current"]["run_id"]) for cell in cells],
            [("arrival", "base-1", "cur-1"),
             ("mapping", "base-1", "cur-1")])

    def current_runs_line(self, report):
        lines = [line for line in
                 run_loop.render_summary(report).splitlines()
                 if line.startswith("- 今回の run: ")]
        self.assertEqual(len(lines), 1)
        return lines[0]

    def test_non_string_current_run_ids_render_as_placeholder(self):
        self.write_baseline_runs([BASE_RUN])
        raw_ids = [987654321, True, ["raw-list-id"],
                   {"raw-dict-key": "raw-dict-value"}]
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK, [CUR_OK])

        def suite_runner(*args, **kwargs):
            exit_code, report = runner(*args, **kwargs)
            elements = [{"final_run_id": raw} for raw in raw_ids]
            report["elements"][:0] = elements[:2]
            report["elements"].extend(elements[2:])
            return exit_code, report

        exit_code, report = self.run_loop(suite_runner)
        self.assertEqual(exit_code, run_loop.EXIT_OK)
        self.assertEqual(report["result"], "no_regressions")
        runs = raw_ids[:2] + ["cur-1"] + raw_ids[2:]
        self.assertEqual(report["current"], {
            "runs": runs,
            "problems": [{"run_id": raw, "problem": "invalid_run_id"}
                         for raw in raw_ids],
        })
        placeholder = "（非文字列の run ID）"
        self.assertEqual(
            self.current_runs_line(report),
            "- 今回の run: " + ", ".join(
                [placeholder, placeholder, "cur-1",
                 placeholder, placeholder]))
        summary = run_loop.render_summary(report)
        for raw_text in ("987654321", "raw-list-id", "raw-dict-key",
                         "raw-dict-value"):
            self.assertNotIn(raw_text, summary)
        # Rendering leaves the report itself untouched.
        self.assertEqual(report["current"]["runs"], runs)

    def test_only_non_string_current_run_id_still_renders(self):
        self.write_baseline_runs([BASE_RUN])
        empty_exit, empty = self.run_with_elements(elements=[])
        exit_code, report = self.run_with_elements(
            elements=[{"final_run_id": 987654321}])
        self.assertEqual(exit_code, empty_exit)
        self.assertEqual(report["result"], empty["result"])
        self.assertEqual(report["comparison"], empty["comparison"])
        self.assertEqual(report["findings"], empty["findings"])
        self.assertEqual(report["current"], {
            "runs": [987654321],
            "problems": [{"run_id": 987654321,
                          "problem": "invalid_run_id"}],
        })
        self.assertEqual(self.current_runs_line(report),
                         "- 今回の run: （非文字列の run ID）")
        self.assertNotIn("987654321", run_loop.render_summary(report))

    def test_malformed_suite_elements_do_not_prevent_comparison(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK, [CUR_OK])

        def suite_runner(*args, **kwargs):
            exit_code, report = runner(*args, **kwargs)
            report["elements"][:0] = ["raw element", 23, {"final_run_id": 7}]
            report["elements"].extend([["raw list"], None, True,
                                       {"final_run_id": "cur-1"}])
            return exit_code, report

        exit_code, report = self.run_loop(suite_runner)
        self.assertEqual(exit_code, run_loop.EXIT_OK)
        self.assertEqual(report["result"], "no_regressions")
        # Element problems come first, followed by archive-loading problems.
        self.assertEqual(report["current"], {
            "runs": [7, "cur-1"],
            "problems": [{"run_id": None, "problem": "malformed_element"}] * 5
            + [{"run_id": 7, "problem": "invalid_run_id"}],
        })
        cells = report["comparison"]["cells"]
        self.assertEqual(
            [cell["current"]["run_id"] for cell in cells],
            ["cur-1", "cur-1"])

    def run_with_elements(self, suite_exit=run_suite.EXIT_OK, **fields):
        """One round whose suite report carries exactly `fields`
        in place of the fabricated elements list."""
        runner = FakeSuiteRunner(self.archive, suite_exit, [CUR_OK])

        def suite_runner(*args, **kwargs):
            exit_code, report = runner(*args, **kwargs)
            del report["elements"]
            report.update(fields)
            return exit_code, report

        return self.run_loop(suite_runner)

    def test_malformed_suite_elements_container_is_one_problem(self):
        self.write_baseline_runs([BASE_RUN])
        empty_exit, empty = self.run_with_elements(elements=[])
        for value in (23, 1.5, True, "raw", {"final_run_id": "cur-1"},
                      0, False, "", {}):
            with self.subTest(elements=value):
                exit_code, report = self.run_with_elements(elements=value)
                self.assertEqual(exit_code, empty_exit)
                self.assertEqual(report["result"], empty["result"])
                self.assertEqual(report["current"], {
                    "runs": [],
                    "problems": [{"run_id": None,
                                  "problem": "malformed_elements"}],
                })
                self.assertEqual(report["comparison"], empty["comparison"])
                self.assertEqual(report["findings"], empty["findings"])

    def run_with_suite_report(self, value, suite_exit=run_suite.EXIT_OK):
        return self.run_loop(lambda *args, **kwargs: (suite_exit, value))

    def test_malformed_suite_report_is_one_problem(self):
        self.write_baseline_runs([BASE_RUN])
        empty_exit, empty = self.run_with_elements(elements=[])
        for value in ("raw report", ["raw list"], 23, None, True, False):
            with self.subTest(suite_report=value):
                exit_code, report = self.run_with_suite_report(value)
                self.assertEqual(exit_code, empty_exit)
                self.assertEqual(report["result"], empty["result"])
                self.assertEqual(report["current"], {
                    "runs": [],
                    "problems": [{"run_id": None,
                                  "problem": "malformed_suite_report"}],
                })
                self.assertEqual(report["comparison"], empty["comparison"])
                self.assertEqual(report["findings"], empty["findings"])
                self.assertNotIn("- スイート:", run_loop.render_summary(report))

    def test_suite_aborted_with_malformed_report_stays_aborted(self):
        self.write_baseline_runs([BASE_RUN])
        exit_code, report = self.run_with_suite_report(
            "raw report", suite_exit=run_suite.EXIT_REFUSED)
        self.assertEqual(exit_code, run_loop.EXIT_ABORTED)
        self.assertEqual(report["result"], "aborted")
        self.assertEqual(report["current"]["problems"], [
            {"run_id": None, "problem": "malformed_suite_report"},
        ])

    def test_suite_invalid_with_malformed_report_stays_invalid(self):
        self.write_baseline_runs([BASE_RUN])
        exit_code, report = self.run_with_suite_report(
            "raw report", suite_exit=run_suite.EXIT_INVALID)
        self.assertEqual(exit_code, run_loop.EXIT_INVALID)
        self.assertEqual(report["result"], "invalid")
        summary = run_loop.render_summary(report)
        self.assertIn("- 結果: invalid", summary)
        self.assertNotIn("- スイート:", summary)

    def test_absent_or_none_suite_elements_are_not_a_problem(self):
        self.write_baseline_runs([BASE_RUN])
        for fields in ({}, {"elements": None}):
            with self.subTest(fields=fields):
                _, report = self.run_with_elements(**fields)
                self.assertEqual(report["current"],
                                 {"runs": [], "problems": []})

    def test_tuple_suite_elements_are_scanned(self):
        self.write_baseline_runs([BASE_RUN])
        exit_code, report = self.run_with_elements(
            elements=({"final_run_id": "cur-1"},))
        self.assertEqual(exit_code, run_loop.EXIT_OK)
        self.assertEqual(report["current"],
                         {"runs": ["cur-1"], "problems": []})

    def test_suite_aborted_with_malformed_elements_stays_aborted(self):
        self.write_baseline_runs([BASE_RUN])
        exit_code, report = self.run_with_elements(
            suite_exit=run_suite.EXIT_REFUSED, elements=23)
        self.assertEqual(exit_code, run_loop.EXIT_ABORTED)
        self.assertEqual(report["result"], "aborted")
        self.assertEqual(report["current"]["problems"],
                         [{"run_id": None, "problem": "malformed_elements"}])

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

    def test_non_utf8_baseline_definition_is_invalid(self):
        (self.root / "baseline.json").write_bytes(b"\xff")
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [CUR_OK])
        exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_INVALID)
        self.assertEqual(report["result"], "invalid")
        self.assertIn("cannot read baseline definition",
                      report["detail"])
        self.assertEqual(runner.calls, [])

    def test_baseline_without_entries_is_invalid(self):
        write_baseline(self.root / "baseline.json", ["ghost-run"])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [CUR_OK])
        exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_INVALID)
        self.assertEqual(runner.calls, [])

    def write_outside_run(self):
        """A readable run beside the archive root, reachable only
        through traversal."""
        write_summary(self.root / "outside", "outside", "plain",
                      SHA_A, "2026-12-09T00:00:00+00:00",
                      BASE_RUN[4])

    def test_escaping_baseline_run_is_invalid_before_the_suite(self):
        self.write_outside_run()
        write_baseline(self.root / "baseline.json", ["../outside"])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [CUR_OK])
        with patch.object(run_loop, "load_run_entries") as load:
            exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_INVALID)
        self.assertEqual(report["result"], "invalid")
        self.assertIn("invalid run identifier", report["detail"])
        load.assert_not_called()
        self.assertEqual(runner.calls, [])

    def test_escaping_replay_run_is_invalid_before_reading(self):
        self.write_baseline_runs([BASE_RUN])
        self.write_outside_run()
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK, [])
        with patch.object(run_loop, "load_run_entries") as load, \
                patch.object(run_loop, "file_sha256") as digest:
            exit_code, report = self.run_loop(
                runner,
                raw=make_replay(
                    replay={"current_runs": ["../outside"]}))
        self.assertEqual(exit_code, run_loop.EXIT_INVALID)
        self.assertEqual(report["result"], "invalid")
        self.assertIn("invalid run identifier", report["detail"])
        load.assert_not_called()
        digest.assert_not_called()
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

    def test_suite_actual_hash_recorded_when_undeclared(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [CUR_OK])
        exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_OK)
        self.assertEqual(report["suite"]["sha256"],
                         {"actual": self.suite_digest()})

    def test_report_versions_recorded(self):
        self.write_baseline_runs([BASE_RUN])
        runner = FakeSuiteRunner(self.archive, run_suite.EXIT_OK,
                                 [CUR_OK])
        exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_OK)
        self.assertEqual(report["report_format_version"],
                         run_loop.REPORT_FORMAT_VERSION)
        self.assertEqual(report["loop_format_version"], 1)

    def test_finding_provenance_end_to_end(self):
        self.write_baseline_runs([BASE_RUN])
        write_manifest(self.archive / "base-1",
                       retry={"of_run_id": "base-0",
                              "root_run_id": "base-0",
                              "attempt": 1})
        cur = ("cur-1", "plain", SHA_B,
               "2026-12-10T00:00:00+00:00",
               [("mapping", "fail",
                 {"wall_reproduction_min": 0.5}),
                ("arrival", "pass", {"successes": 9})])
        runner = FakeSuiteRunner(
            self.archive, run_suite.EXIT_OK, [cur],
            manifests={"cur-1": {"of_run_id": "cur-0",
                                 "root_run_id": "cur-0",
                                 "attempt": 2}})
        exit_code, report = self.run_loop(runner)
        self.assertEqual(exit_code, run_loop.EXIT_REGRESSIONS)
        finding = report["findings"][0]
        self.assertEqual(finding["type"], "status_regression")
        self.assertEqual(finding["baseline_subject"], SHA_A)
        self.assertEqual(finding["current_subject"], SHA_B)
        self.assertEqual(finding["baseline_attempt"], 1)
        self.assertEqual(finding["current_attempt"], 2)
        cells = report["comparison"]["cells"]
        index = int(finding["cell_ref"].rsplit("/", 1)[1])
        self.assertEqual(cells[index]["scenario"],
                         finding["scenario"])
        self.assertEqual(cells[index]["kind"], finding["kind"])

    def test_replay_compares_archived_runs_without_executing(self):
        self.write_baseline_runs([BASE_RUN])
        write_manifest(self.archive / "base-1")
        write_summary(self.archive / "cur-1", "cur-1", "plain",
                      SHA_B, "2026-12-10T00:00:00+00:00",
                      [("mapping", "fail",
                        {"wall_reproduction_min": 1.0})])
        write_manifest(self.archive / "cur-1")
        directive = self.root / "replay.yaml"
        directive.write_text(yaml.safe_dump(make_replay()),
                             encoding="utf-8")

        def forbidden_runner(*args):
            raise AssertionError("a replay must not execute")

        exit_code, report = self.run_loop(
            forbidden_runner, raw=make_replay(),
            directive_path=directive)
        self.assertEqual(exit_code, run_loop.EXIT_REGRESSIONS)
        self.assertEqual(report["result"], "regressions")
        self.assertEqual(report["mode"], "replay")
        self.assertEqual(report["loop_format_version"], 2)
        self.assertNotIn("suite", report)
        self.assertNotIn("max_retries", report)
        self.assertFalse(report["replay"]["executed"])
        self.assertEqual(report["replay"]["current_runs"], ["cur-1"])
        self.assertEqual(
            {(f["kind"], f["type"]) for f in report["findings"]},
            {("mapping", "status_regression"),
             ("arrival", "missing_entry")})
        inputs = {(i["role"], i.get("run_id")): i
                  for i in report["replay"]["inputs"]}
        self.assertEqual(
            inputs[("loop_directive", None)]["sha256"],
            hashlib.sha256(directive.read_bytes()).hexdigest())
        self.assertEqual(
            inputs[("baseline_definition", None)]["sha256"],
            hashlib.sha256(
                (self.root / "baseline.json").read_bytes()
            ).hexdigest())
        for role, run_id in (("baseline_summary", "base-1"),
                             ("baseline_manifest", "base-1"),
                             ("current_summary", "cur-1"),
                             ("current_manifest", "cur-1")):
            path = Path(inputs[(role, run_id)]["path"])
            self.assertEqual(
                inputs[(role, run_id)]["sha256"],
                hashlib.sha256(path.read_bytes()).hexdigest())
        self.assertIn("スイートは実行していない",
                      run_loop.render_summary(report))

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
