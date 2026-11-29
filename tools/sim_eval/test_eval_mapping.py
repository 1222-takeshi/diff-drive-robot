import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from eval_mapping import (  # noqa: E402
    SIZE, closure_events, doorway_occupied_counts, evaluated_faces,
    judge_mapping, judge_misclosures, judge_scenario_mapping,
    load_scenario, nearest_pose, object_target_cells, parse_pgm,
    pose_error, processing_time_summary, rect_cells, reproduction_counts,
    scenario_file, scenario_targets, wall_cells, wall_reproduction,
    wrap_angle)

SCENARIOS_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "scenarios")


def load_registered(name):
    return load_scenario(os.path.join(SCENARIOS_DIR, name + ".yaml"))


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


class ScenarioTargets(unittest.TestCase):
    """Target cells of the registered scenarios (Issue #182).

    The counts are the ones fixed in docs/sim-cam-extra-scenarios.md;
    the implementation must reproduce them from the definitions.
    """

    def test_walls_unchanged_in_scenarios(self):
        for name in ("obstacles", "house"):
            targets = scenario_targets(load_registered(name))
            for wall in ("east", "west", "north", "south"):
                self.assertEqual(82, len(targets[wall]), f"{name}/{wall}")

    def test_registered_object_counts_obstacles(self):
        targets = scenario_targets(load_registered("obstacles"))
        expected = {"A1": 28, "A2": 28, "A3": 16, "A4": 16, "A5": 16}
        for name, count in expected.items():
            self.assertEqual(count, len(targets[name]), name)

    def test_registered_object_counts_house(self):
        targets = scenario_targets(load_registered("house"))
        expected = {"P1a": 88, "P1b": 36, "P2": 36, "P3": 30}
        for name, count in expected.items():
            self.assertEqual(count, len(targets[name]), name)

    def test_faces_without_enterable_space_are_excluded(self):
        scenario = load_registered("obstacles")
        objects = {obj["name"]: obj for obj in scenario["objects"]}
        # The wall-side faces sit 0.25 m from a wall (< 0.35 m).
        self.assertEqual({"W", "N", "S"},
                         evaluated_faces(objects["A3"], scenario["objects"]))
        self.assertEqual({"E", "N", "S"},
                         evaluated_faces(objects["A4"], scenario["objects"]))
        self.assertEqual({"E", "W", "S"},
                         evaluated_faces(objects["A5"], scenario["objects"]))
        # A1 and A2 are fully approachable.
        for name in ("A1", "A2"):
            self.assertEqual({"E", "W", "N", "S"},
                             evaluated_faces(objects[name],
                                             scenario["objects"]))

    def test_object_cells_are_footprint_perimeter(self):
        scenario = load_registered("obstacles")
        objects = {obj["name"]: obj for obj in scenario["objects"]}
        cells = object_target_cells(objects["A1"], scenario["objects"])
        # A1's footprint spans cols/rows 57..64 on the 0.05 m
        # grid. A corner cell is a target; an interior cell is
        # not: sonar endpoints only land on faces.
        self.assertIn((57, 57), cells)
        self.assertNotIn((60, 60), cells)

    def test_scenario_file_resolves_names(self):
        path = scenario_file("obstacles")
        self.assertTrue(path.endswith("scenarios/obstacles.yaml"))
        self.assertEqual("obstacles", load_scenario(path)["scenario"])


def scenario_grid(scenario, occupied_targets=()):
    pixels = bytearray([254] * (SIZE * SIZE))
    targets = scenario_targets(scenario)
    for name in occupied_targets:
        for col, row in targets[name]:
            pixels[row * SIZE + col] = 0
    return bytes(pixels)


class ScenarioReproduction(unittest.TestCase):
    def _judge(self, scenario, pixels):
        truth = series(100)
        return judge_scenario_mapping(
            truth=truth, odom=truth, optimized=truth, correction=[],
            info_rows=[(10.0, 1, 0), (50.0, 2, 5)],
            stats_list=[{"ProcessingTime": 0.01}] * 3,
            pixels=pixels, width=SIZE, height=SIZE,
            phases={"run_start": 0.0, "lap2_start": 40.0,
                    "run_end": 100.0},
            scenario=scenario)

    def test_full_reproduction_passes(self):
        scenario = load_registered("obstacles")
        all_targets = list(scenario_targets(scenario))
        result = self._judge(scenario, scenario_grid(scenario, all_targets))
        self.assertTrue(result["overall_pass"])
        for entry in result["targets"].values():
            self.assertEqual(1.0, entry["rate"])

    def test_empty_grid_fails(self):
        scenario = load_registered("obstacles")
        result = self._judge(scenario, scenario_grid(scenario, ()))
        self.assertFalse(result["overall_pass"])
        self.assertFalse(result["checks"]["reproduction"])

    def test_one_missing_object_fails(self):
        scenario = load_registered("obstacles")
        occupied = [name for name in scenario_targets(scenario)
                    if name != "A3"]
        result = self._judge(scenario, scenario_grid(scenario, occupied))
        self.assertFalse(result["overall_pass"])
        self.assertEqual(0.0, result["targets"]["A3"]["rate"])
        self.assertEqual(16, result["targets"]["A3"]["total"])

    def test_records_are_not_judged(self):
        # No loop closure in lap 2 and a huge final pose error
        # would fail the registered verification, but the scenario
        # verdict is the reproduction rate only.
        scenario = load_registered("house")
        all_targets = list(scenario_targets(scenario))
        truth = series(100)
        shifted = [(t, x + 5.0, y, yaw) for (t, x, y, yaw) in truth]
        result = judge_scenario_mapping(
            truth=truth, odom=truth, optimized=shifted, correction=[],
            info_rows=[], stats_list=[],
            pixels=scenario_grid(scenario, all_targets),
            width=SIZE, height=SIZE,
            phases={"run_start": 0.0, "lap2_start": 40.0,
                    "run_end": 100.0},
            scenario=scenario)
        self.assertTrue(result["overall_pass"])
        self.assertEqual(0, result["records"]["loop_closures"]["lap2"])
        self.assertGreater(
            result["records"]["final_pose"]["optimized_pos_error"], 1.0)


class DoorwayOccupied(unittest.TestCase):
    def test_counts_occupied_cells_in_rect(self):
        scenario = load_registered("house")
        pixels = bytearray([254] * (SIZE * SIZE))
        d1 = rect_cells(tuple(scenario["doorways"][0]["rect"]))
        for col, row in d1:
            pixels[row * SIZE + col] = 0
        counts = doorway_occupied_counts(
            bytes(pixels), SIZE, SIZE, scenario)
        self.assertEqual(len(d1), counts["D1"])
        self.assertEqual(0, counts["D2"])

    def test_obstacles_scenario_has_no_doorways(self):
        scenario = load_registered("obstacles")
        counts = doorway_occupied_counts(
            grid_pixels(()), SIZE, SIZE, scenario)
        self.assertEqual({}, counts)


class ReproductionCounts(unittest.TestCase):
    def test_counts_match_wall_reproduction(self):
        # The generalized path must agree with the original
        # wall-only computation on the plain room (regression).
        pixels = grid_pixels(("east", "north"))
        counts = reproduction_counts(pixels, SIZE, SIZE, wall_cells())
        rates = wall_reproduction(pixels, SIZE, SIZE)
        for name, rate in rates.items():
            occupied, total = counts[name]
            self.assertEqual(82, total)
            self.assertAlmostEqual(rate, occupied / total)


if __name__ == "__main__":
    unittest.main()
