import csv
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from record_truth import SampleRecorder, truth_row, yaw_from_quaternion  # noqa: E402


class TruthRow(unittest.TestCase):
    def test_extracts_stamp_and_planar_pose(self):
        component = math.sqrt(0.5)
        row = truth_row((1700000000, 999999999, 1.25, -2.5,
                         0, 0, component, component))
        self.assertEqual([1700000000, 999999999, 1.25, -2.5], row[:4])
        self.assertIs(type(row[0]), int)
        self.assertIs(type(row[1]), int)
        self.assertAlmostEqual(math.pi / 2, row[4])


class Yaw(unittest.TestCase):
    def test_planar_rotations(self):
        for angle in (0, math.pi / 2, -math.pi / 3):
            with self.subTest(angle=angle):
                self.assertAlmostEqual(angle, yaw_from_quaternion(
                    0, 0, math.sin(angle / 2), math.cos(angle / 2)))

    def test_maps_negative_pi_to_positive_pi(self):
        self.assertEqual(math.pi, yaw_from_quaternion(-0.0, 0.0, -1.0, 0.0))


class Recorder(unittest.TestCase):
    def test_csv_header_and_receipt_order(self):
        recorder = SampleRecorder()
        for nanosec, x in ((999999999, 1), (999999999, 2), (999999998, 3)):
            recorder.record_truth((1700000000, nanosec, x, -0.5, 0, 0, 0, 1))

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "truth.csv"
            count = recorder.save(path)
            with path.open(encoding="utf-8", newline="") as f:
                rows = list(csv.reader(f))

        self.assertEqual(3, count)
        self.assertEqual([
            ["sec", "nanosec", "x", "y", "yaw"],
            ["1700000000", "999999999", "1.0", "-0.5", "0.0"],
            ["1700000000", "999999999", "2.0", "-0.5", "0.0"],
            ["1700000000", "999999998", "3.0", "-0.5", "0.0"],
        ], rows)


if __name__ == "__main__":
    unittest.main()
