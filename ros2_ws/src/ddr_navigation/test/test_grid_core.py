import importlib.util
import math
import os
import tempfile
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
_CORE = os.path.join(
    _HERE, os.pardir, "ddr_navigation", "grid_core.py"
)


def _load_core():
    spec = importlib.util.spec_from_file_location("grid_core", _CORE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


gc = _load_core()


class TestGridSpec(unittest.TestCase):
    def test_center_cell(self):
        spec = gc.GridSpec()
        self.assertEqual(spec.world_to_cell(0.0, 0.0), (50, 50))

    def test_inner_wall_corner(self):
        # The room's inner wall faces are at |x| = |y| = 2.0 m.
        spec = gc.GridSpec()
        self.assertEqual(spec.world_to_cell(-2.0, -2.0), (10, 10))
        self.assertEqual(spec.world_to_cell(2.0, 2.0), (90, 90))

    def test_outside_is_none(self):
        spec = gc.GridSpec()
        self.assertIsNone(spec.world_to_cell(2.6, 0.0))
        self.assertIsNone(spec.world_to_cell(0.0, -2.6))

    def test_cell_center_round_trip(self):
        spec = gc.GridSpec()
        for cell in [(0, 0), (50, 50), (99, 99), (10, 90)]:
            center = spec.cell_center(*cell)
            self.assertEqual(spec.world_to_cell(*center), cell)


class TestCloudLayer(unittest.TestCase):
    def test_height_band_filters_floor_and_high_points(self):
        grid = gc.SyntheticGrid()
        count = grid.set_cloud_points(
            [(0.0, 0.0, 0.0),      # floor: below the band
             (0.5, 0.0, 0.5),      # inside the band
             (1.0, 0.0, 2.0)],     # above the band
            z_min=0.03, z_max=1.0)
        self.assertEqual(count, 1)
        spec = grid.spec
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(0.5, 0.0)), gc.OCCUPIED)
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(0.0, 0.0)), gc.UNKNOWN)
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(1.0, 0.0)), gc.UNKNOWN)

    def test_cloud_layer_is_replaced_not_accumulated(self):
        grid = gc.SyntheticGrid()
        grid.set_cloud_points([(0.5, 0.0, 0.5)], 0.03, 1.0)
        grid.set_cloud_points([(1.0, 0.0, 0.5)], 0.03, 1.0)
        spec = grid.spec
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(0.5, 0.0)), gc.UNKNOWN)
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(1.0, 0.0)), gc.OCCUPIED)

    def test_cloud_cells_survive_trajectory_carving(self):
        grid = gc.SyntheticGrid()
        grid.set_cloud_points([(0.5, 0.0, 0.5)], 0.03, 1.0)
        for _ in range(5):
            grid.carve_trajectory(0.5, 0.0, 0.12)
        spec = grid.spec
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(0.5, 0.0)), gc.OCCUPIED)


class TestSonarLayer(unittest.TestCase):
    def test_hit_places_endpoint_and_carves_beam(self):
        grid = gc.SyntheticGrid()
        hit = grid.add_sonar_reading(0.0, 0.0, 0.0, 1.0, 4.0)
        self.assertTrue(hit)
        spec = grid.spec
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(1.0, 0.0)), gc.OCCUPIED)
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(0.5, 0.0)), gc.FREE)

    def test_no_return_only_carves(self):
        grid = gc.SyntheticGrid()
        hit = grid.add_sonar_reading(0.0, 0.0, 0.0, float("inf"), 4.0)
        self.assertFalse(hit)
        occupied, free, _ = grid.counts()
        self.assertEqual(occupied, 0)
        self.assertGreater(free, 0)

    def test_max_range_reading_is_no_return(self):
        grid = gc.SyntheticGrid()
        hit = grid.add_sonar_reading(0.0, 0.0, 0.0, 4.0, 4.0)
        self.assertFalse(hit)
        self.assertEqual(grid.counts()[0], 0)

    def test_angled_reading(self):
        grid = gc.SyntheticGrid()
        hit = grid.add_sonar_reading(0.0, 0.0, 1.5707963267948966,
                                     1.0, 4.0)
        self.assertTrue(hit)
        spec = grid.spec
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(0.0, 1.0)), gc.OCCUPIED)

    def test_trajectory_can_outvote_a_spurious_hit(self):
        # One sonar hit (e.g. the beam cone grazing the floor) must
        # not permanently block a cell the robot actually crosses.
        grid = gc.SyntheticGrid()
        grid.add_sonar_reading(-0.5, 0.0, 0.0, 0.5, 4.0)
        spec = grid.spec
        cell = spec.world_to_cell(0.0, 0.0)
        self.assertEqual(grid.value_at(*cell), gc.OCCUPIED)
        for _ in range(3):
            grid.carve_trajectory(0.0, 0.0, 0.12)
        self.assertEqual(grid.value_at(*cell), gc.FREE)


class TestHitWeight(unittest.TestCase):
    """hit_weight: a hit is a stronger observation than a pass."""

    def _grid_with_crossings(self, hit_weight, crossings):
        # One hit ending on the cell at (0.5, 0.0), then `crossings`
        # beams that pass through that cell on their way to a
        # farther endpoint at (1.0, 0.0).
        grid = gc.SyntheticGrid(hit_weight=hit_weight)
        grid.add_sonar_reading(0.0, 0.0, 0.0, 0.5, 4.0)
        for _ in range(crossings):
            grid.add_sonar_reading(-0.5, 0.0, 0.0, 1.5, 4.0)
        return grid, grid.spec.world_to_cell(0.5, 0.0)

    def test_default_weight_is_plain_majority(self):
        grid, cell = self._grid_with_crossings(1.0, 1)
        self.assertEqual(grid.value_at(*cell), gc.UNKNOWN)
        grid, cell = self._grid_with_crossings(1.0, 2)
        self.assertEqual(grid.value_at(*cell), gc.FREE)

    def test_weight_two_hit_beats_one_crossing(self):
        grid, cell = self._grid_with_crossings(2.0, 1)
        self.assertEqual(grid.value_at(*cell), gc.OCCUPIED)

    def test_weight_two_hit_ties_two_crossings(self):
        grid, cell = self._grid_with_crossings(2.0, 2)
        self.assertEqual(grid.value_at(*cell), gc.UNKNOWN)

    def test_weight_two_hit_loses_to_three_crossings(self):
        grid, cell = self._grid_with_crossings(2.0, 3)
        self.assertEqual(grid.value_at(*cell), gc.FREE)

    def test_trajectory_carve_still_overrules_weighted_hit(self):
        # The carve accumulates at timer rate, so a cell the robot
        # actually crosses is freed even with weighted hits.
        grid = gc.SyntheticGrid(hit_weight=2.0)
        grid.add_sonar_reading(-0.5, 0.0, 0.0, 0.5, 4.0)
        cell = grid.spec.world_to_cell(0.0, 0.0)
        self.assertEqual(grid.value_at(*cell), gc.OCCUPIED)
        for _ in range(3):
            grid.carve_trajectory(0.0, 0.0, 0.12)
        self.assertEqual(grid.value_at(*cell), gc.FREE)

    def test_non_positive_weight_rejected(self):
        with self.assertRaises(ValueError):
            gc.SyntheticGrid(hit_weight=0.0)


class TestBoundaryTolerance(unittest.TestCase):
    """boundary_tolerance: a hit near its cell's far edge also
    votes for the cell beyond the edge."""

    def test_default_is_off(self):
        # Endpoint 0.01 m short of the far edge of its cell: with
        # the default tolerance the neighbour stays untouched.
        grid = gc.SyntheticGrid()
        grid.add_sonar_reading(0.0, 0.0, 0.0, 1.99, 4.0)
        spec = grid.spec
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(1.99, 0.0)), gc.OCCUPIED)
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(2.01, 0.0)), gc.UNKNOWN)

    def test_endpoint_within_tolerance_votes_neighbour(self):
        grid = gc.SyntheticGrid(boundary_tolerance=0.02)
        grid.add_sonar_reading(0.0, 0.0, 0.0, 1.99, 4.0)
        spec = grid.spec
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(1.99, 0.0)), gc.OCCUPIED)
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(2.01, 0.0)), gc.OCCUPIED)

    def test_endpoint_beyond_tolerance_does_not_extend(self):
        # The endpoint is 0.03 m short of the far edge; a tolerance
        # of 0.02 must not extend the vote (no unconditional
        # one-cell dilation).
        grid = gc.SyntheticGrid(boundary_tolerance=0.02)
        grid.add_sonar_reading(0.0, 0.0, 0.0, 1.97, 4.0)
        spec = grid.spec
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(1.97, 0.0)), gc.OCCUPIED)
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(2.01, 0.0)), gc.UNKNOWN)

    def test_negative_direction(self):
        grid = gc.SyntheticGrid(boundary_tolerance=0.02)
        grid.add_sonar_reading(0.0, 0.0, math.pi, 1.99, 4.0)
        spec = grid.spec
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(-1.99, 0.0)), gc.OCCUPIED)
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(-2.01, 0.0)), gc.OCCUPIED)

    def test_diagonal_beam_steps_to_diagonal_cell(self):
        # Endpoint equidistant from both far edges (the ray leaves
        # through the corner): the diagonal cell is the neighbour.
        grid = gc.SyntheticGrid(boundary_tolerance=0.02)
        reach = 0.99 * math.sqrt(2.0)
        grid.add_sonar_reading(0.0, 0.0, math.pi / 4.0, reach, 4.0)
        spec = grid.spec
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(0.99, 0.99)), gc.OCCUPIED)
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(1.01, 1.01)), gc.OCCUPIED)

    def test_neighbour_outside_grid_is_skipped(self):
        grid = gc.SyntheticGrid(boundary_tolerance=0.02)
        hit = grid.add_sonar_reading(2.3, 0.0, 0.0, 0.19, 4.0)
        self.assertTrue(hit)
        spec = grid.spec
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(2.49, 0.0)), gc.OCCUPIED)

    def test_no_return_never_votes_neighbour(self):
        grid = gc.SyntheticGrid(boundary_tolerance=0.02)
        hit = grid.add_sonar_reading(0.0, 0.0, 0.0, float("inf"), 4.0)
        self.assertFalse(hit)
        self.assertEqual(grid.counts()[0], 0)

    def test_neighbour_vote_is_a_plain_vote(self):
        # The boundary vote competes like any other hit vote: the
        # trajectory carve can still overrule it.
        grid = gc.SyntheticGrid(boundary_tolerance=0.02)
        grid.add_sonar_reading(0.0, 0.0, 0.0, 1.99, 4.0)
        cell = grid.spec.world_to_cell(2.01, 0.0)
        self.assertEqual(grid.value_at(*cell), gc.OCCUPIED)
        center = grid.spec.cell_center(*cell)
        for _ in range(2):
            grid.carve_trajectory(center[0], center[1], 0.02)
        self.assertEqual(grid.value_at(*cell), gc.FREE)

    def test_negative_tolerance_rejected(self):
        with self.assertRaises(ValueError):
            gc.SyntheticGrid(boundary_tolerance=-0.01)


class TestTrajectory(unittest.TestCase):
    def test_carve_marks_disk_free(self):
        grid = gc.SyntheticGrid()
        grid.carve_trajectory(0.0, 0.0, 0.12)
        spec = grid.spec
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(0.0, 0.0)), gc.FREE)
        self.assertEqual(
            grid.value_at(*spec.world_to_cell(0.5, 0.0)), gc.UNKNOWN)


class TestMapFiles(unittest.TestCase):
    def test_pgm_round_trip(self):
        grid = gc.SyntheticGrid()
        grid.set_cloud_points([(2.0, 2.0, 0.5), (-2.0, -2.0, 0.5)],
                              0.03, 1.0)
        grid.add_sonar_reading(0.0, 0.0, 0.0, 1.0, 4.0)
        grid.carve_trajectory(0.0, 0.0, 0.12)
        with tempfile.TemporaryDirectory() as tmp:
            pgm_path = grid.write_map_files(tmp, "synthetic_grid")
            self.assertTrue(os.path.exists(pgm_path))
            yaml_path = os.path.join(tmp, "synthetic_grid.yaml")
            self.assertTrue(os.path.exists(yaml_path))
            with open(yaml_path, encoding="utf-8") as f:
                yaml_text = f.read()
            self.assertIn("image: synthetic_grid.pgm", yaml_text)
            self.assertIn("resolution: 0.05", yaml_text)
            self.assertIn("origin: [-2.5, -2.5, 0.0]", yaml_text)
            width, height, pixels = gc.load_pgm(pgm_path)
            self.assertEqual((width, height), (100, 100))
            self.assertEqual(gc.values_from_pgm(width, height, pixels),
                             grid.occupancy_data())

    def test_wall_cells_land_on_truth_lines(self):
        # Occupied cells from points on the room's inner wall faces
        # (|x| = 2.0 or |y| = 2.0) must fall in the wall band of the
        # grid so wall reproduction can be measured against them.
        grid = gc.SyntheticGrid()
        points = [(2.0, y, 0.5) for y in (-1.0, 0.0, 1.0)]
        points += [(x, -2.0, 0.5) for x in (-1.0, 0.0, 1.0)]
        grid.set_cloud_points(points, 0.03, 1.0)
        spec = grid.spec
        for x, y in [(2.0, 0.0), (0.0, -2.0)]:
            col, row = spec.world_to_cell(x, y)
            self.assertEqual(grid.value_at(col, row), gc.OCCUPIED)


class TestOccupancyLayout(unittest.TestCase):
    def test_row_zero_is_lowest_y(self):
        grid = gc.SyntheticGrid()
        grid.set_cloud_points([(-2.0, -2.0, 0.5)], 0.03, 1.0)
        data = grid.occupancy_data()
        # Cell (10, 10) -> index 10 * 100 + 10.
        self.assertEqual(data[10 * 100 + 10], gc.OCCUPIED)
        self.assertEqual(data[0], gc.UNKNOWN)


if __name__ == "__main__":
    unittest.main()
