import io
import json
import tempfile
import unittest
from contextlib import redirect_stderr
from pathlib import Path
from unittest.mock import patch

from tools.sim_eval import aggregate_suite as agg


SHA_A = "a" * 40
SHA_B = "b" * 40


def make_entry(run_id, kind, status, sha=SHA_A, scenario="plain",
               canonical=True, source_file=None, metrics=None,
               path=None, started_at="2026-12-10T00:00:00+09:00"):
    if source_file is None:
        source_file = {"arrival": "arrival_result.json",
                       "mapping": "mapping_result.json",
                       "odometry": "odom_result.json"}[kind]
    entry = {
        "run": {"run_id": run_id, "robot": "diffdrive",
                "repo": "diff-drive-robot", "mode": None,
                "started_at": started_at,
                "scenario": {"name": scenario},
                "subject": {"git_sha": sha},
                "path": path or f"/archive/{run_id}"},
        "evaluation": {"kind": kind,
                       "tool": {"name": "tool.py",
                                "repo": "diff-drive-robot"}},
        "verdict": {"status": status,
                    "source": {"file": source_file, "field": "overall"},
                    "criterion_ref": {"document": None,
                                      "embedded_values": None}},
        "metrics": metrics or {},
        "exit_code": None,
        "artifacts": [source_file],
    }
    if canonical is not None:
        entry["canonical"] = canonical
    return entry


def make_summary(entries):
    return {"format": "result-summary", "version": 1,
            "status": "confirmed",
            "generated_at": "2026-12-10T00:00:00+09:00",
            "generator": {"name": "convert_result_summary.py",
                          "version": "1"},
            "entries": entries}


def write_json(path, payload):
    Path(path).write_text(json.dumps(payload), encoding="utf-8")


class AggregationCountsTest(unittest.TestCase):
    """Counts follow format section 7: canonical entries only."""

    def test_canonical_only_counting(self):
        entries = [
            make_entry("run-1", "mapping", "pass"),
            # A non-canonical duplicate of the same run/kind is
            # listed but never counted.
            make_entry("run-1", "mapping", "fail", canonical=False,
                       source_file="eval_result2.json"),
            make_entry("run-1", "arrival", "pass",
                       metrics={"successes": 9, "trials": 9}),
            make_entry("run-2", "mapping", "fail"),
            # No canonical file determined for run-3's mapping:
            # kept in the table, counted nowhere.
            make_entry("run-3", "mapping", "pass", canonical=False),
            make_entry("run-3", "mapping", "fail", canonical=False,
                       source_file="eval_result2.json"),
        ]
        tables = agg.build_tables(entries, generated_at="t")
        counts = tables["counts"]["by_kind"]
        self.assertEqual(counts["mapping"]["runs"], 2)
        self.assertEqual(counts["mapping"]["pass"], 1)
        self.assertEqual(counts["mapping"]["fail"], 1)
        self.assertEqual(counts["arrival"]["runs"], 1)
        self.assertEqual(counts["arrival"]["pass"], 1)
        total = tables["counts"]["total"]
        self.assertEqual(total["runs"], 2)
        self.assertEqual(total["pass"], 2)
        self.assertEqual(total["fail"], 1)

    def test_run_row_keeps_non_canonical_entries_visible(self):
        entries = [
            make_entry("run-1", "mapping", "pass"),
            make_entry("run-1", "mapping", "fail", canonical=False,
                       source_file="eval_result2.json"),
        ]
        tables = agg.build_tables(entries, generated_at="t")
        slot = tables["runs"][0]["kinds"]["mapping"]
        self.assertTrue(slot["counted"])
        self.assertEqual(slot["status"], "pass")
        self.assertEqual(len(slot["entries"]), 2)
        self.assertEqual(
            {e["source_file"] for e in slot["entries"]},
            {"mapping_result.json", "eval_result2.json"})

    def test_all_statuses_counted(self):
        entries = [
            make_entry("run-1", "odometry", "invalid"),
            make_entry("run-2", "odometry", "unjudged"),
            make_entry("run-3", "odometry", "error",
                       source_file="odom_result.json"),
        ]
        tables = agg.build_tables(entries, generated_at="t")
        counts = tables["counts"]["by_kind"]["odometry"]
        self.assertEqual(counts["runs"], 3)
        self.assertEqual(counts["invalid"], 1)
        self.assertEqual(counts["unjudged"], 1)
        self.assertEqual(counts["error"], 1)


class MissingCanonicalFlagTest(unittest.TestCase):
    """Older summaries without the flag: re-derive per section 7."""

    def test_manifest_pointed_file_wins(self):
        with tempfile.TemporaryDirectory() as tmp:
            run_dir = Path(tmp) / "run-x"
            run_dir.mkdir()
            write_json(run_dir / "run_manifest.json", {
                "run_id": "run-x",
                "phase_results": [
                    {"phase": "mapping",
                     "tool": "eval_mapping.py",
                     "result_file": "mapping_result.json",
                     "exit_code": 0}]})
            entries = [
                make_entry("run-x", "mapping", "fail", canonical=None,
                           path=str(run_dir)),
                make_entry("run-x", "mapping", "pass", canonical=None,
                           source_file="eval_result.json",
                           path=str(run_dir)),
            ]
            tables = agg.build_tables(entries, generated_at="t")
            slot = tables["runs"][0]["kinds"]["mapping"]
            self.assertTrue(slot["counted"])
            self.assertEqual(slot["status"], "fail")
            counts = tables["counts"]["by_kind"]["mapping"]
            self.assertEqual(counts["runs"], 1)
            self.assertEqual(counts["fail"], 1)

    def test_undecidable_group_is_not_counted(self):
        entries = [
            make_entry("run-y", "mapping", "pass", canonical=None,
                       source_file="eval_result_a.json",
                       path="/nonexistent/run-y"),
            make_entry("run-y", "mapping", "fail", canonical=None,
                       source_file="eval_result_b.json",
                       path="/nonexistent/run-y"),
        ]
        tables = agg.build_tables(entries, generated_at="t")
        slot = tables["runs"][0]["kinds"]["mapping"]
        self.assertFalse(slot["counted"])
        self.assertIsNone(slot["status"])
        self.assertNotIn("mapping", tables["counts"]["by_kind"])


class ComparisonTest(unittest.TestCase):
    def test_grouped_by_scenario_kind_and_version(self):
        entries = [
            make_entry("run-1", "mapping", "pass", sha=SHA_A,
                       metrics={"wall_reproduction_min": 0.9,
                                "checks": {"walls": True}}),
            make_entry("run-2", "mapping", "fail", sha=SHA_B,
                       metrics={"wall_reproduction_min": 0.7}),
            make_entry("run-3", "mapping", "pass", sha=SHA_B,
                       metrics={"wall_reproduction_min": 0.8}),
            # Not counted -> not part of the comparison.
            make_entry("run-4", "mapping", "pass", sha=SHA_B,
                       canonical=False),
            make_entry("run-1", "arrival", "pass", sha=SHA_A,
                       metrics={"successes": 9, "trials": 9,
                                "contacts": 0}),
        ]
        tables = agg.build_tables(entries, generated_at="t")
        groups = {(g["scenario"], g["kind"]): g
                  for g in tables["comparison"]}
        self.assertEqual(set(groups), {("plain", "mapping"),
                                       ("plain", "arrival")})
        mapping = groups[("plain", "mapping")]
        versions = {v["git_sha"]: v for v in mapping["versions"]}
        self.assertEqual(set(versions), {SHA_A, SHA_B})
        self.assertEqual(len(versions[SHA_A]["runs"]), 1)
        self.assertEqual(len(versions[SHA_B]["runs"]), 2)
        run2 = [r for r in versions[SHA_B]["runs"]
                if r["run_id"] == "run-2"][0]
        self.assertEqual(run2["status"], "fail")
        self.assertEqual(run2["metrics"]["wall_reproduction_min"], 0.7)
        run1 = versions[SHA_A]["runs"][0]
        self.assertEqual(run1["metrics"]["checks.walls"], True)
        arrival = groups[("plain", "arrival")]
        self.assertEqual(
            arrival["versions"][0]["runs"][0]["metrics"]["successes"], 9)


class LoadingTest(unittest.TestCase):
    def test_summary_file_and_run_dir_inputs(self):
        with tempfile.TemporaryDirectory() as tmp:
            run_dir = Path(tmp) / "run-1"
            run_dir.mkdir()
            write_json(run_dir / "result_summary.json", make_summary([
                make_entry("run-1", "mapping", "pass",
                           path=str(run_dir))]))
            other = Path(tmp) / "loose.json"
            write_json(other, make_summary([
                make_entry("run-2", "arrival", "fail")]))
            entries = agg.collect_entries(
                [str(run_dir), str(other)], [], Path(tmp))
            self.assertEqual(len(entries), 2)
            tables = agg.build_tables(entries, generated_at="t")
            self.assertEqual(tables["counts"]["total"]["runs"], 2)

    def test_run_dir_without_summary_uses_converter(self):
        with tempfile.TemporaryDirectory() as tmp:
            run_dir = Path(tmp) / "run-raw"
            run_dir.mkdir()
            write_json(run_dir / "mapping_result.json", {
                "scenario": "plain",
                "checks": {"wall_reproduction": True},
                "overall_pass": True,
                "wall_reproduction": {"east": 1.0, "west": 1.0,
                                      "north": 1.0, "south": 1.0}})
            entries = agg.collect_entries([str(run_dir)], [], Path(tmp))
            tables = agg.build_tables(entries, generated_at="t")
            self.assertEqual(
                tables["counts"]["by_kind"]["mapping"]["pass"], 1)

    def test_manual_trial_dirs_group_by_scenario_record(self):
        # Manual trial dirs (no scenario.txt, no manifest) hold
        # scenario_record.json; they must not mix into one group.
        with tempfile.TemporaryDirectory() as tmp:
            dirs = []
            for name in ("S01", "S02"):
                run_dir = Path(tmp) / name
                run_dir.mkdir()
                write_json(run_dir / "scenario_record.json",
                           {"scenario": name})
                write_json(run_dir / "odom_result.json", {
                    "errors": {"pos_max": 0.1, "final_pos": 0.01},
                    "overall_pass": None})
                dirs.append(str(run_dir))
            tables = agg.build_tables(
                agg.collect_entries(dirs, [], Path(tmp)), generated_at="t")
            self.assertEqual([r["scenario"] for r in tables["runs"]],
                             ["S01", "S02"])
            self.assertEqual([g["scenario"] for g in tables["comparison"]],
                             ["S01", "S02"])
            self.assertEqual(
                tables["counts"]["by_kind"]["odometry"]["unjudged"], 2)

    def test_suite_report_input_takes_final_runs(self):
        with tempfile.TemporaryDirectory() as tmp:
            archive = Path(tmp)
            for run_id, status in (("el-1", "pass"),
                                   ("el-1-retry1", "fail"),
                                   ("a.b_c-1", "fail")):
                run_dir = archive / run_id
                run_dir.mkdir()
                write_json(run_dir / "result_summary.json",
                           make_summary([make_entry(
                               run_id, "mapping", status,
                               path=str(run_dir))]))
            report = {"tool": "tools.sim_eval.run_suite",
                      "elements": [
                          {"index": 0, "run_id": "el-1",
                           "final_run_id": "el-1-retry1"},
                          {"index": 1, "run_id": "a.b_c-1",
                           "final_run_id": "a.b_c-1"},
                          {"index": 2, "status": "not_run"},
                          {"index": 3, "final_run_id": None},
                          {"index": 4, "final_run_id": ""}]}
            report_path = archive / "suite-report.json"
            write_json(report_path, report)
            entries = agg.collect_entries(
                [], [str(report_path)], archive)
            run_ids = {e["run"]["run_id"] for e in entries}
            self.assertEqual(run_ids, {"el-1-retry1", "a.b_c-1"})

            expected = agg.build_tables(entries, generated_at="t")
            session = {"result": "completed",
                       "phases": [{"phase": "player", "status": "ok",
                                   "exit_code": None,
                                   "detail": {"built": True, "pid": 42}},
                                  {"phase": "mapping", "status": "ok",
                                   "exit_code": 0, "detail": None}],
                       "cleanup": {"container": {"ok": True},
                                   "player_stopped": True}}
            report["elements"][0].update({
                "session": session,
                "retries": [{"of_run_id": "el-1",
                             "new_run_id": "el-1-retry1",
                             "session": session}]})
            write_json(report_path, report)
            before = agg.collect_entries([], [str(report_path)], archive)
            timing = {"clock": "wall",
                      "started_at": "2026-12-10T12:00:00+09:00",
                      "finished_at": "2026-12-10T12:00:01+09:00",
                      "duration_sec": 1.0}
            for phase in session["phases"]:
                phase["timing"] = timing
            session["phases"][0]["build"] = {
                "timing": timing,
                "steps": [{"name": "BuildScene", "status": "ok",
                           "exit_code": 0, "timing": timing}]}
            session["cleanup"]["timing"] = timing
            write_json(report_path, report)
            after = agg.collect_entries([], [str(report_path)], archive)
            self.assertEqual(expected, agg.build_tables(before, generated_at="t"))
            self.assertEqual(expected, agg.build_tables(after, generated_at="t"))

    def test_suite_report_rejects_invalid_final_run_ids(self):
        invalid_ids = ("abc\n", "../escape", "a/b", "/tmp/abc", "a..b",
                       "-abc", ".abc", 7, ["abc"], {"x": 1}, 0, False, [])
        with tempfile.TemporaryDirectory() as tmp:
            archive = Path(tmp)
            report_path = archive / "suite-report.json"
            for run_id in invalid_ids:
                with self.subTest(run_id=run_id):
                    write_json(report_path, {
                        "elements": [{"final_run_id": run_id}]})
                    with self.assertRaisesRegex(
                            agg.AggregateError, "invalid run identifier"):
                        agg.entries_from_suite_report(report_path, archive)

    def test_invalid_final_run_id_aborts_aggregation(self):
        with tempfile.TemporaryDirectory() as tmp:
            archive = Path(tmp)
            run_dir = archive / "run-1"
            run_dir.mkdir()
            write_json(run_dir / "result_summary.json", make_summary([
                make_entry("run-1", "mapping", "pass", path=str(run_dir))]))
            report_path = archive / "suite-report.json"
            write_json(report_path, {"elements": [
                {"final_run_id": "run-1"}, {"final_run_id": False}]})
            with self.assertRaisesRegex(
                    agg.AggregateError, "invalid run identifier"):
                agg.collect_entries([], [str(report_path)], archive)

    def test_suite_report_rejects_escape_before_reading_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            archive = Path(tmp) / "archive"
            archive.mkdir()
            outside = Path(tmp) / "outside"
            outside.mkdir()
            write_json(outside / "result_summary.json", make_summary([
                make_entry("outside", "mapping", "pass", path=str(outside))]))
            report_path = archive / "suite-report.json"
            write_json(report_path, {
                "elements": [{"final_run_id": "../outside"}]})
            with patch.object(agg, "summary_for_run_dir",
                              wraps=agg.summary_for_run_dir) as load_run:
                with self.assertRaisesRegex(
                        agg.AggregateError, "invalid run identifier"):
                    agg.entries_from_suite_report(report_path, archive)
                load_run.assert_not_called()

    def test_suite_report_rejects_absent_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            archive = Path(tmp)
            report_path = archive / "suite-report.json"
            write_json(report_path, {
                "elements": [{"final_run_id": "missing-run"}]})
            with self.assertRaisesRegex(
                    agg.AggregateError, "run missing-run .* not under"):
                agg.entries_from_suite_report(report_path, archive)

    def test_main_returns_two_for_invalid_final_run_id(self):
        with tempfile.TemporaryDirectory() as tmp:
            report_path = Path(tmp) / "suite-report.json"
            write_json(report_path, {"elements": [{"final_run_id": 7}]})
            with redirect_stderr(io.StringIO()) as stderr:
                self.assertEqual(agg.main([
                    "--suite-report", str(report_path),
                    "--archive-root", tmp]), 2)
            self.assertIn("invalid run identifier", stderr.getvalue())

    def test_duplicate_run_is_aggregated_once(self):
        with tempfile.TemporaryDirectory() as tmp:
            run_dir = Path(tmp) / "run-1"
            run_dir.mkdir()
            write_json(run_dir / "result_summary.json", make_summary([
                make_entry("run-1", "mapping", "pass",
                           path=str(run_dir))]))
            entries = agg.collect_entries(
                [str(run_dir), str(run_dir / "result_summary.json")],
                [], Path(tmp))
            self.assertEqual(len(entries), 1)

    def test_rejects_other_format_versions(self):
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / "bad.json"
            write_json(bad, {"format": "result-summary", "version": 2,
                             "entries": []})
            with self.assertRaises(agg.AggregateError):
                agg.collect_entries([str(bad)], [], Path(tmp))

    def test_missing_input_is_an_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(agg.AggregateError):
                agg.collect_entries([str(Path(tmp) / "nope")], [],
                                    Path(tmp))


class MarkdownTest(unittest.TestCase):
    def test_rendering(self):
        entries = [
            make_entry("run-1", "mapping", "pass",
                       metrics={"wall_reproduction_min": 1.0}),
            make_entry("run-1", "mapping", "fail", canonical=False,
                       source_file="eval_result2.json"),
            make_entry("run-2", "mapping", "pass", canonical=False),
        ]
        tables = agg.build_tables(entries, generated_at="t")
        text = agg.render_markdown(tables)
        self.assertIn("## Suite aggregation", text)
        self.assertIn("| run-1 | plain |", text)
        self.assertIn("not counted", text)
        self.assertIn("## Version comparison", text)
        self.assertIn("### plain / mapping", text)
        self.assertIn("wall_reproduction_min", text)


class FlattenMetricsTest(unittest.TestCase):
    def test_nested_scalars(self):
        flat = agg.flatten_metrics({
            "successes": 9,
            "checks": {"a": True, "b": False},
            "errors": {"pos_max": 0.05, "note": None},
            "targets": {"east": {"rate": 1.0, "total": 82}},
            "reasons": ["x"],
        })
        self.assertEqual(flat["successes"], 9)
        self.assertEqual(flat["checks.a"], True)
        self.assertEqual(flat["errors.pos_max"], 0.05)
        self.assertNotIn("errors.note", flat)
        self.assertEqual(flat["targets.east.rate"], 1.0)
        self.assertNotIn("reasons", flat)


if __name__ == "__main__":
    unittest.main()
