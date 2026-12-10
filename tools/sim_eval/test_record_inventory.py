import json
import os
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from tools.sim_eval import record_inventory as inventory

EXPECTED_FILES = {
    "run_manifest.json", "phase_results.json", "phases.json",
    "result_summary.json", "scenario.yaml", "scenario.txt", "params",
    "mapping_result.json", "arrival_result.json", "arrival_probe_result.json",
    "events.jsonl", "arrival_dynamic", "dynamic_result.json",
    "footprint_observation.json", "encounter_observation.json",
    "truth.csv", "odom.csv", "rtabmap.db",
}
FORBIDDEN_KEYS = {
    "verdict", "pass", "fail", "passed", "failed", "overall_pass", "ok",
    "complete", "completed", "completeness", "quality", "score", "grade",
    "valid", "invalid", "judgement", "judgment", "criteria", "threshold",
    "metrics", "embedded_values",
}
FORBIDDEN_SUBSTRINGS = (
    "verdict", "pass", "fail", "quality", "complete", "judg",
)


def all_keys(value):
    if isinstance(value, dict):
        return set(value).union(*(all_keys(v) for v in value.values()), set())
    if isinstance(value, list):
        return set().union(*(all_keys(v) for v in value), set())
    return set()


def assert_no_verdict_keys(case, payload):
    found = all_keys(payload)
    case.assertFalse(found & FORBIDDEN_KEYS, f"forbidden keys: {found & FORBIDDEN_KEYS}")
    bad = {k for k in found if any(sub in k.lower() for sub in FORBIDDEN_SUBSTRINGS)}
    case.assertFalse(bad, f"verdict-ish keys: {bad}")


class RecordInventoryTest(unittest.TestCase):
    def _write_full_run(self, path: Path, run_id="run-full-01"):
        path.mkdir(parents=True, exist_ok=True)
        (path / "params").mkdir()
        dyn = path / "arrival_dynamic"
        dyn.mkdir()
        (dyn / "events.jsonl").write_text("", encoding="utf-8")
        (dyn / "actor_X1.csv").write_text("sec,nanosec,x,y,yaw\n", encoding="utf-8")
        for name in (
            "phases.json", "scenario.yaml", "scenario.txt",
            "mapping_result.json", "arrival_result.json",
            "arrival_probe_result.json", "events.jsonl",
            "dynamic_result.json", "footprint_observation.json",
            "encounter_observation.json", "truth.csv", "odom.csv",
            "rtabmap.db", "actor_B.csv", "actor_A.csv",
        ):
            (path / name).write_text("{}", encoding="utf-8")
        (path / "run_manifest.json").write_text(json.dumps({
            "run_id": run_id,
            "scenario": {"name": "obstacles", "definition": "scenario.yaml"},
            "target": {"commit": "aaa111"},
            "player": {"commit": "bbb222", "unity_version": "6000.0.1f1"},
            "environment": {"container": "rus-ros-jazzy"},
            "started_at": "2026-12-06T13:00:00+09:00",
            "finished_at": "2026-12-06T13:10:00+09:00",
            "suite": {"id": "s1", "index": 0},
            "sweep": {"id": "sw1", "point": "g1", "parameters": {"x": 1}},
        }), encoding="utf-8")
        (path / "phase_results.json").write_text(json.dumps([
            {"phase": "drive", "exit_code": 0, "result_file": "/tmp/r/phases.json"},
            {"phase": "win", "exit_code": 0, "result_file": r"C:\runs\r1\phases.json "},
            {"phase": "mapping", "exit_code": 0, "result_file": "missing.json"},
            {"phase": "bad_dir", "exit_code": 0, "result_file": "/tmp/dir/"},
            {"phase": "dotdot", "exit_code": 0, "result_file": ".."},
            {"phase": "blank", "exit_code": 0, "result_file": "   "},
            {"phase": "cleanup", "exit_code": 0, "result_file": None},
            {"phase": "non_str", "exit_code": True, "result_file": 123},
        ]), encoding="utf-8")
        (path / "result_summary.json").write_text(json.dumps({
            "format": "result-summary", "version": 1, "status": "confirmed",
            "entries": [{
                "evaluation": {"kind": "mapping"},
                "verdict": {
                    "status": "pass",
                    "criterion_ref": {"document": None, "embedded_values": {"a": 1}},
                },
                "metrics": {"wall_reproduction_min": 0.9},
            }],
        }), encoding="utf-8")
        return path

    def test_full_run_inventory(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = self._write_full_run(root / "run-full-01")
            out = root / "inventory.json"
            self.assertEqual(inventory.main([str(run), "--out", str(out)]), 0)
            data = json.loads(out.read_text(encoding="utf-8"))

        assert_no_verdict_keys(self, data)
        self.assertEqual(data["kind"], "record_inventory")
        self.assertIsInstance(data["note"], str)
        self.assertEqual(data["counts"], {
            "runs": 1, "with_manifest": 1, "with_phase_results": 1,
            "with_result_summary": 1, "with_supplied_reference": 0,
            "result_summary_entries_total": 1,
            "by_record_type": {"sim_run": 1},
        })
        rec = data["runs"][0]
        self.assertEqual(rec["run_dir"], "run-full-01")
        self.assertEqual(rec["record_type"], "sim_run")
        self.assertEqual(rec["inventory_scope"], "sim_run")
        self.assertEqual(rec["signature_files"], ["phase_results.json", "run_manifest.json"])
        self.assertIsNone(rec["supplied_reference"])
        self.assertEqual(set(rec["files"]), EXPECTED_FILES)
        self.assertTrue(all(rec["files"].values()))
        self.assertEqual(rec["missing_files"], [])
        self.assertEqual(rec["actor_csv_files"], ["actor_A.csv", "actor_B.csv"])
        self.assertEqual(rec["arrival_dynamic_files"], ["actor_X1.csv", "events.jsonl"])
        self.assertEqual(rec["manifest"], {
            "run_id": "run-full-01", "scenario_name": "obstacles",
            "scenario_definition": "scenario.yaml", "target_commit": "aaa111",
            "player_commit": "bbb222", "player_unity_version": "6000.0.1f1",
            "started_at": "2026-12-06T13:00:00+09:00",
            "finished_at": "2026-12-06T13:10:00+09:00",
            "has_suite": True, "has_sweep": True,
            "environment_container": "rus-ros-jazzy",
        })
        self.assertIsNone(rec["manifest_error"])
        self.assertEqual(
            [p["result_file_present"] for p in rec["phase_results"]],
            [True, True, False, False, False, None, None, None],
        )
        self.assertIsNone(rec["phase_results"][-1]["exit_code"])
        self.assertEqual(rec["result_summary"], {
            "version": 1, "status": "confirmed", "entries_count": 1,
            "entry_kinds": ["mapping"], "criterion_ref_documents": [None],
        })

    def test_missing_files_type_mismatches_and_empty_records_stay_distinct(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            empty_run = root / "old-run"
            empty_run.mkdir()
            partial = root / "partial-run"
            partial.mkdir()
            (partial / "arrival_dynamic").mkdir()
            (partial / "params").write_text("file-not-dir", encoding="utf-8")
            (partial / "run_manifest.json").mkdir()
            (partial / "truth.csv").write_text("sec,nanosec,x,y,yaw\n", encoding="utf-8")
            (partial / "phase_results.json").write_text("[]", encoding="utf-8")
            (partial / "result_summary.json").write_text(
                json.dumps({"version": 1, "status": "confirmed", "entries": []}),
                encoding="utf-8",
            )
            minimal = root / "minimal-manifest"
            minimal.mkdir()
            (minimal / "run_manifest.json").write_text(
                json.dumps({
                    "run_id": {"verdict": "fail"}, "scenario": "plain",
                    "suite": False, "sweep": "",
                }),
                encoding="utf-8",
            )
            out = root / "inv.json"
            rc = inventory.main(
                [str(empty_run), str(partial), str(minimal), "--out", str(out)])
            self.assertEqual(rc, 0)
            data = json.loads(out.read_text(encoding="utf-8"))

        assert_no_verdict_keys(self, data)
        self.assertEqual(
            [r["run_dir"] for r in data["runs"]],
            ["old-run", "partial-run", "minimal-manifest"],
        )
        r0, r1, r2 = data["runs"]
        self.assertFalse(any(r0["files"].values()))
        self.assertEqual(r0["record_type"], "unknown")
        self.assertEqual(r0["inventory_scope"], "not_applicable")
        self.assertEqual(r0["signature_files"], [])
        self.assertIsNone(r0["missing_files"])
        self.assertIsNone(r0["arrival_dynamic_files"])
        self.assertEqual(r0["actor_csv_files"], [])
        self.assertIsNone(r0["manifest"])
        self.assertIsNone(r0["manifest_error"])

        self.assertFalse(r1["files"]["params"])
        self.assertFalse(r1["files"]["run_manifest.json"])
        self.assertEqual(r1["signature_files"], ["phase_results.json"])
        self.assertEqual(r1["missing_files"], sorted(EXPECTED_FILES - {
            "arrival_dynamic", "truth.csv", "phase_results.json", "result_summary.json",
        }))
        self.assertEqual(r1["arrival_dynamic_files"], [])
        self.assertEqual(r1["phase_results"], [])
        self.assertIsNone(r1["phase_results_error"])
        self.assertEqual(r1["result_summary"]["entries_count"], 0)
        self.assertEqual(r1["result_summary"]["entry_kinds"], [])
        self.assertEqual(r1["result_summary"]["criterion_ref_documents"], [])

        self.assertIsNone(r2["manifest"]["run_id"])
        self.assertEqual(r2["signature_files"], ["run_manifest.json"])
        self.assertEqual(r2["manifest"]["scenario_name"], "plain")
        self.assertFalse(r2["manifest"]["has_suite"])
        self.assertFalse(r2["manifest"]["has_sweep"])
        self.assertEqual(data["counts"]["runs"], 3)
        self.assertEqual(data["counts"]["with_manifest"], 1)
        self.assertEqual(data["counts"]["with_phase_results"], 1)
        self.assertEqual(data["counts"]["with_result_summary"], 1)
        self.assertEqual(list(data["counts"]["by_record_type"].items()),
                         [("sim_run", 2), ("unknown", 1)])

    def test_specific_record_types_use_presence_and_keep_structural_facts(self):
        cases = {
            "reevaluation": ("reeval_result.json", "run_manifest.json",
                             "result_summary.json", "mapping_result.json"),
            "loop_report": ("loop-report.json", "loop.yaml", "baseline.json", "loop-summary.md"),
            "ros_scenario_collection": ("deploy_record.json", "run/"),
            "ros_scenario_trial": ("scenario_record.json", "odom_result.json",
                                   "odom.csv", "truth.csv", "reset.json"),
        }
        with TemporaryDirectory() as tmp:
            paths = []
            for record_type, names in cases.items():
                path = Path(tmp) / record_type
                path.mkdir()
                paths.append(path)
                for name in names:
                    if name == "run/":
                        for scenario in ("S01", "S02", "S03", "S04"):
                            (path / name / scenario).mkdir(parents=True)
                    else:
                        (path / name).write_text(
                            "unparseable" if name == names[0] else "{}", encoding="utf-8")
            wrong_shape = Path(tmp) / "wrong-shape"
            wrong_shape.mkdir()
            (wrong_shape / "deploy_record.json").touch()
            (wrong_shape / "run").touch()
            data = inventory.build_inventory([*paths, wrong_shape])

        assert_no_verdict_keys(self, data)
        self.assertEqual(data["counts"]["by_record_type"], dict.fromkeys((*cases, "unknown"), 1))
        self.assertEqual(data["runs"][-1]["record_type"], "unknown")
        for rec, (record_type, names) in zip(data["runs"], cases.items()):
            with self.subTest(record_type=record_type):
                self.assertEqual(rec["record_type"], record_type)
                self.assertEqual(rec["inventory_scope"], "not_applicable")
                self.assertEqual(rec["signature_files"], sorted(n.rstrip("/") for n in names))
                self.assertIsNone(rec["missing_files"])
        reeval = data["runs"][0]
        self.assertTrue(reeval["files"]["mapping_result.json"])
        self.assertIsNotNone(reeval["manifest"])
        self.assertEqual(reeval["result_summary"]["entries_count"], 0)

    def test_unparseable_records_report_errors_without_failing(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            cases = [
                ("bad-json", "{not json", '{"wrong": "type"}', '{"entries": "bad"}'),
                ("nan-and-shapes", '{"run_id": NaN}', '[1]', '[]'),
                ("bad-utf8", b"\xff\xfe", b"\xff\xfe", '{"entries": ["bad"]}'),
            ]
            run_dirs = []
            for name, m_val, p_val, s_val in cases:
                d = root / name
                d.mkdir()
                for fname, payload in (
                    ("run_manifest.json", m_val),
                    ("phase_results.json", p_val),
                    ("result_summary.json", s_val),
                ):
                    if isinstance(payload, bytes):
                        (d / fname).write_bytes(payload)
                    else:
                        (d / fname).write_text(payload, encoding="utf-8")
                run_dirs.append(str(d))
            out = root / "inv.json"
            self.assertEqual(inventory.main(run_dirs + ["--out", str(out)]), 0)
            data = json.loads(out.read_text(encoding="utf-8"))

        assert_no_verdict_keys(self, data)
        for rec in data["runs"]:
            self.assertTrue(rec["files"]["run_manifest.json"])
            self.assertTrue(rec["files"]["phase_results.json"])
            self.assertTrue(rec["files"]["result_summary.json"])
            self.assertIsNone(rec["manifest"])
            self.assertIsInstance(rec["manifest_error"], str)
            self.assertIsNone(rec["phase_results"])
            self.assertIsInstance(rec["phase_results_error"], str)
            self.assertIsNone(rec["result_summary"])
            self.assertIsInstance(rec["result_summary_error"], str)
        self.assertEqual(data["counts"]["with_manifest"], 0)
        self.assertEqual(data["counts"]["with_phase_results"], 0)
        self.assertEqual(data["counts"]["with_result_summary"], 0)
        self.assertEqual(data["counts"]["result_summary_entries_total"], 0)

    def test_supplied_reference_separation_and_summary_kinds_without_verdicts(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            run_a = root / "dir-a"
            run_a.mkdir()
            (run_a / "run_manifest.json").write_text(
                json.dumps({"run_id": "manifest-id-1"}), encoding="utf-8")
            summary_text = json.dumps({
                "format": "result-summary", "version": 1, "status": "confirmed",
                "entries": [
                    {
                        "evaluation": {"kind": "mapping"},
                        "verdict": {
                            "status": "fail",
                            "criterion_ref": {
                                "document": "docs/reg.md",
                                "embedded_values": {"min_wall": 0.8},
                            },
                        },
                        "metrics": {"wall_reproduction_min": 0.4},
                    },
                    {
                        "evaluation": {"kind": "mapping"},
                        "verdict": {
                            "status": "pass",
                            "criterion_ref": {"document": {"verdict": "leak"}},
                        },
                    },
                    {
                        "evaluation": {"kind": "arrival"},
                        "verdict": {
                            "status": "pass",
                            "criterion_ref": {
                                "document": None,
                                "embedded_values": {"min_successes": 8},
                            },
                        },
                        "metrics": {"successes": 9},
                    },
                ],
            })
            (run_a / "result_summary.json").write_text(summary_text, encoding="utf-8")
            run_b = root / "basename-id-2"
            run_b.mkdir()
            (run_b / "run_manifest.json").write_text(
                json.dumps({"run_id": "other-id"}), encoding="utf-8")
            run_c = root / "unreferenced-run"
            run_c.mkdir()
            out = root / "inv.json"
            rc = inventory.main([
                str(run_a), str(run_b), str(run_c), "--out", str(out),
                "--reference", "manifest-id-1=https://example.invalid/issues/1?a=1",
                "--reference", "dir-a=https://example.invalid/should-not-win",
                "--reference", "basename-id-2=https://example.invalid/issues/2",
            ])
            self.assertEqual(rc, 0)
            data = json.loads(out.read_text(encoding="utf-8"))
            self.assertEqual(
                (run_a / "result_summary.json").read_text(encoding="utf-8"),
                summary_text,
            )

        assert_no_verdict_keys(self, data)
        rec_a, rec_b, rec_c = data["runs"]
        self.assertEqual(
            rec_a["supplied_reference"], "https://example.invalid/issues/1?a=1")
        self.assertNotIn("supplied_reference", rec_a["manifest"])
        self.assertEqual(rec_b["supplied_reference"], "https://example.invalid/issues/2")
        self.assertIsNone(rec_c["supplied_reference"])
        self.assertEqual(rec_a["result_summary"], {
            "version": 1, "status": "confirmed", "entries_count": 3,
            "entry_kinds": ["arrival", "mapping", "mapping"],
            "criterion_ref_documents": ["docs/reg.md", None, None],
        })
        self.assertEqual(data["counts"]["with_supplied_reference"], 2)
        self.assertEqual(data["counts"]["result_summary_entries_total"], 3)

    def test_refusals_and_input_errors_exit_2(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = root / "run-1"
            run.mkdir()
            (run / "arrival_dynamic").mkdir()
            plain_file = root / "not_a_dir.txt"
            plain_file.write_text("x", encoding="utf-8")
            link_into_run = root / "sneaky_link"
            link_into_run.symlink_to(run)
            outside_target = root / "outside_target.json"
            link_out_of_run = run / "escape_link.json"
            link_out_of_run.symlink_to(outside_target)
            hardlink_src = root / "hl_src.json"
            hardlink_src.write_text("{}", encoding="utf-8")
            hardlink_dst = root / "hl_dst.json"
            os.link(hardlink_src, hardlink_dst)
            outside_dir = root / "existing_dir"
            outside_dir.mkdir()
            safe_out = root / "out.json"

            cases = [
                [str(run), "--out", str(run / "inv.json")],
                [str(run), "--out", str(run / "arrival_dynamic" / "inv.json")],
                [str(run), "--out", str(run)],
                [str(run), "--out", str(link_into_run / "inv.json")],
                [str(run), "--out", str(link_out_of_run)],
                [str(run), "--out", str(hardlink_dst)],
                [str(run), "--out", str(outside_dir)],
                [str(run), "--out", str(root / "no_such_parent" / "inv.json")],
                [str(root / "does-not-exist"), "--out", str(safe_out)],
                [str(plain_file), "--out", str(safe_out)],
                [str(run), "--out", str(safe_out), "--reference", "no-equals"],
                [str(run), "--out", str(safe_out), "--reference", "=https://example.invalid"],
                [str(run), "--out", str(safe_out), "--reference", "run-1="],
                [str(run), "--out", str(safe_out),
                 "--reference", "run-1=https://a", "--reference", "run-1=https://b"],
            ]
            for argv in cases:
                with self.subTest(argv=argv):
                    self.assertEqual(inventory.main(argv), 2)
            with self.assertRaises(SystemExit) as ctx:
                inventory.main([str(run)])
            self.assertEqual(ctx.exception.code, 2)
            self.assertFalse((run / "inv.json").exists())
            self.assertFalse((run / "arrival_dynamic" / "inv.json").exists())
            self.assertFalse(outside_target.exists())
            self.assertFalse(safe_out.exists())


if __name__ == "__main__":
    unittest.main()
