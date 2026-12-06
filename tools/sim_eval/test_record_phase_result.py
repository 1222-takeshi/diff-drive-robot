import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from record_phase_result import append_record, build_record, load_records, main  # noqa: E402


class BuildRecord(unittest.TestCase):
    def test_fields(self):
        record = build_record("drive", "tools.sim_eval.drive_mapping",
                              "python3 -m tools.sim_eval.drive_mapping x", 0,
                              "phases.json")
        self.assertEqual({
            "phase": "drive",
            "tool": "tools.sim_eval.drive_mapping",
            "command": "python3 -m tools.sim_eval.drive_mapping x",
            "exit_code": 0,
            "result_file": "phases.json",
        }, record)

    def test_result_file_defaults_to_none(self):
        record = build_record("check", "tools.sim_eval.check_tf", "cmd", 1)
        self.assertIsNone(record["result_file"])

    def test_exit_code_recorded_verbatim(self):
        # 2 keeps its ambiguity (usage error vs invalid measurement);
        # the record must not interpret it.
        self.assertEqual(2, build_record("arrival", "t", "c", 2)["exit_code"])


class AppendRecord(unittest.TestCase):
    def test_creates_file_and_appends_in_order(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "phase_results.json"
            append_record(path, build_record("drive", "t1", "c1", 0, "a.json"))
            records = append_record(
                path, build_record("arrival", "t2", "c2", 1, "b.json"))
            self.assertEqual(["drive", "arrival"],
                             [r["phase"] for r in records])
            self.assertEqual(records,
                             json.loads(path.read_text(encoding="utf-8")))

    def test_load_missing_file_is_empty(self):
        with tempfile.TemporaryDirectory() as directory:
            self.assertEqual([], load_records(Path(directory) / "none.json"))

    def test_non_list_file_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "phase_results.json"
            path.write_text('{"phase": "drive"}\n', encoding="utf-8")
            with self.assertRaises(ValueError):
                append_record(path, build_record("arrival", "t", "c", 0))


class Main(unittest.TestCase):
    def test_main_appends_and_returns_zero(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "phase_results.json"
            rc = main([str(path), "--phase", "arrival",
                       "--tool", "tools.sim_eval.verify_arrival",
                       "--command", "python3 -m tools.sim_eval.verify_arrival",
                       "--exit-code", "2",
                       "--result-file", "arrival_result.json"])
            self.assertEqual(0, rc)
            records = load_records(path)
            self.assertEqual(1, len(records))
            self.assertEqual(2, records[0]["exit_code"])
            self.assertEqual("arrival_result.json",
                             records[0]["result_file"])

    def test_main_on_corrupt_file_returns_2_and_keeps_file(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "phase_results.json"
            path.write_text("not json\n", encoding="utf-8")
            rc = main([str(path), "--phase", "drive", "--tool", "t",
                       "--command", "c", "--exit-code", "0"])
            self.assertEqual(2, rc)
            self.assertEqual("not json\n", path.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
