import csv
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from record_map_pose import MapPoseRecorder, map_pose_row  # noqa: E402


class MapPoseRow(unittest.TestCase):
    def test_full_sample(self):
        component = math.sqrt(0.5)
        row = map_pose_row((1700000000, 42,
                            (1.0, 2.0, 0, 0, component, component),
                            (0.5, -0.5, 0, 0, 0, 1)))
        self.assertEqual([1700000000, 42, 1.0, 2.0], row[:4])
        self.assertAlmostEqual(math.pi / 2, row[4])
        self.assertEqual([0.5, -0.5, 0.0], row[5:])

    def test_missing_correction_leaves_empty_fields(self):
        row = map_pose_row((1700000000, 42, (1.0, 2.0, 0, 0, 0, 1), None))
        self.assertEqual([1700000000, 42, 1.0, 2.0, 0.0, "", "", ""], row)


class Recorder(unittest.TestCase):
    def test_csv_header_and_rows(self):
        recorder = MapPoseRecorder()
        recorder.record((10, 5, (1.0, 2.0, 0, 0, 0, 1), None))

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "map_pose.csv"
            count = recorder.save(path)
            with path.open(encoding="utf-8", newline="") as f:
                rows = list(csv.reader(f))

        self.assertEqual(1, count)
        self.assertEqual([
            ["sec", "nanosec", "opt_x", "opt_y", "opt_yaw",
             "corr_x", "corr_y", "corr_yaw"],
            ["10", "5", "1.0", "2.0", "0.0", "", "", ""],
        ], rows)


if __name__ == "__main__":
    unittest.main()
