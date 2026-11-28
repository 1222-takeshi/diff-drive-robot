import csv
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from record_rtabmap_info import (  # noqa: E402
    InfoRecorder, extract_processing_time, info_row)


class InfoRow(unittest.TestCase):
    def test_extracts_fields_as_ints(self):
        row = info_row((1700000000, 42, 17, 5))
        self.assertEqual([1700000000, 42, 17, 5], row)
        self.assertTrue(all(type(value) is int for value in row))


class ProcessingTime(unittest.TestCase):
    def test_finds_processing_time_key(self):
        stats = {"Loop/VisualWords": 123.0, "Rtabmap/ProcessingTime": 0.25}
        self.assertEqual(0.25, extract_processing_time(stats))

    def test_key_matching_is_case_insensitive(self):
        self.assertEqual(0.5, extract_processing_time({"processing_time": 0.5}))

    def test_missing_key_returns_none(self):
        self.assertIsNone(extract_processing_time({"Loop/VisualWords": 1.0}))
        self.assertIsNone(extract_processing_time({}))


class Recorder(unittest.TestCase):
    def test_writes_csv_and_stats_sidecar(self):
        recorder = InfoRecorder()
        recorder.record_info((10, 5, 1, 0), {"a": 1.0})
        recorder.record_info((11, 6, 2, 7), {"a": 2.0})

        with tempfile.TemporaryDirectory() as directory:
            base = str(Path(directory) / "info")
            count = recorder.save(base)
            with open(base + ".csv", encoding="utf-8", newline="") as f:
                rows = list(csv.reader(f))
            with open(base + "_stats.json", encoding="utf-8") as f:
                stats = json.load(f)

        self.assertEqual(2, count)
        self.assertEqual([
            ["sec", "nanosec", "ref_id", "loop_closure_id"],
            ["10", "5", "1", "0"],
            ["11", "6", "2", "7"],
        ], rows)
        self.assertEqual([{"a": 1.0}, {"a": 2.0}], stats)


if __name__ == "__main__":
    unittest.main()
