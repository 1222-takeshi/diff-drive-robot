import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from eval_mapping import (  # noqa: E402
    SIZE, closure_events, judge_mapping, judge_misclosures, nearest_pose,
    parse_pgm, pose_error, processing_time_summary, wall_cells,
    wall_reproduction, wrap_angle)


def series(duration=100, step=1.0, pose=(0.0, 0.0, 0.0)):
    return [(t * step, pose[0], pose[1], pose[2])
            for t in range(int(duration / step) + 1)]


def grid_pixels(occupied_walls=()):
    pixels = bytearray([254] * (SIZE * SIZE))
    walls = wall_cells()
    for name in occupied_walls:
        for col, row in walls[name]:
            pixels[row * SIZE + col] = 0
    return bytes(pixels)


class WrapAndError(unittest.TestCase):
    def test_wrap(self):
        self.assertEqual(math.pi, wrap_angle(-math.pi))
        self.assertAlmostEqual(0.2, wrap_angle(0.2))

    def test_pose_error(self):
        pos, yaw = pose_error((0.0, 1.0, 2.0, 0.5), (0.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(math.hypot(1.0, 2.0), pos)
        self.assertAlmostEqual(0.5, yaw)

    def test_nearest_pose_tolerance(self):
        samples = series(10)
        self.assertIsNotNone(nearest_pose(samples, 5.4))
        self.assertIsNone(nearest_pose(samples, 50.0))


class ClosureEvents(unittest.TestCase):
    def test_only_positive_ids(self):
        rows = [(1.0, 1, 0), (2.0, 2, 7), (3.0, 3, 0), (4.0, 4, 9)]
        self.assertEqual([2.0, 4.0], closure_events(rows))


class Misclosures(unittest.TestCase):
    def test_no_worsening_when_estimate_matches_truth(self):
        truth = series(100)
        judged = judge_misclosures([50.0], truth, truth)
        self.assertTrue(judged[0]["judgeable"])
        self.assertFalse(judged[0]["worsened"])

    def test_worsening_when_estimate_jumps_away(self):
        truth = series(100)
        optimized = [(t, 1.0 if t >= 52 else 0.0, 0.0, 0.0)
                     for (t, *_rest) in truth]
        judged = judge_misclosures([50.0], optimized, truth)
        self.assertTrue(judged[0]["judgeable"])
        self.assertTrue(judged[0]["worsened"])

    def test_unjudgeable_without_samples(self):
        judged = judge_misclosures([500.0], series(10), series(10))
        self.assertFalse(judged[0]["judgeable"])


class Pgm(unittest.TestCase):
    def test_parse_with_comment(self):
        data = b"P5\n# comment\n2 2\n255\n" + bytes([0, 254, 128, 0])
        width, height, pixels = parse_pgm(data)
        self.assertEqual((2, 2), (width, height))
        self.assertEqual(bytes([0, 254, 128, 0]), pixels)

    def test_rejects_non_p5(self):
        with self.assertRaises(ValueError):
            parse_pgm(b"P2\n2 2\n255\n0 0 0 0")


class WallReproduction(unittest.TestCase):
    def test_wall_cell_counts(self):
        walls = wall_cells()
        for cells in walls.values():
            self.assertEqual(82, len(cells))

    def test_full_and_empty_walls(self):
        rates = wall_reproduction(grid_pixels(("east",)), SIZE, SIZE)
        self.assertEqual(1.0, rates["east"])
        self.assertEqual(0.0, rates["west"])
        # The corner cell is shared with the adjoining wall.
        self.assertAlmostEqual(1 / 82, rates["north"])

    def test_empty_grid_scores_zero(self):
        rates = wall_reproduction(grid_pixels(()), SIZE, SIZE)
        self.assertTrue(all(rate == 0.0 for rate in rates.values()))


class ProcessingTime(unittest.TestCase):
    def test_summary(self):
        stats = [{"ProcessingTime": 0.1}, {"ProcessingTime": 0.3},
                 {"Other": 1.0}]
        summary = processing_time_summary(stats)
        self.assertEqual(0.2, summary["median"])
        self.assertEqual(0.3, summary["max"])
        self.assertEqual(2, summary["count"])

    def test_missing(self):
        self.assertIsNone(processing_time_summary([{"Other": 1.0}]))


class JudgeMapping(unittest.TestCase):
    def _inputs(self, pixels):
        truth = series(100)
        return dict(
            truth=truth, odom=truth, optimized=truth, correction=[],
            info_rows=[(10.0, 1, 0), (50.0, 2, 5)],
            stats_list=[{"ProcessingTime": 0.01}] * 3,
            pixels=pixels, width=SIZE, height=SIZE,
            phases={"run_start": 0.0, "lap2_start": 40.0, "run_end": 100.0})

    def test_all_criteria_pass(self):
        result = judge_mapping(**self._inputs(
            grid_pixels(("east", "west", "north", "south"))))
        self.assertTrue(result["overall_pass"])
        self.assertEqual(1, result["loop_closures"]["lap2"])

    def test_missing_wall_fails(self):
        result = judge_mapping(**self._inputs(
            grid_pixels(("east", "west", "north"))))
        self.assertFalse(result["overall_pass"])
        self.assertFalse(result["checks"]["wall_reproduction"])
        self.assertTrue(result["checks"]["final_pose"])


if __name__ == "__main__":
    unittest.main()
