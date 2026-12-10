import json
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from reconstruct_grid import (  # noqa: E402
    build_grid, carve_series, compare_values, compose_pose,
    interpolate_pose, load_map_pose_csv, load_params, load_sonar_csv,
    main, odom_in_map_series, parse_params_text, reconstruct)

from ddr_navigation.grid_core import FREE, OCCUPIED, UNKNOWN  # noqa: E402

PARAMS_TEXT = """\
# comment line
/synthetic_grid:
  ros__parameters:
    use_sim_time: true
    sonar_topics: [/sonar/front, /sonar/front_left, /sonar/front_right]
    sonar_offset_x: [0.10, 0.10, 0.10]
    sonar_offset_y: [0.0, 0.05, -0.05]
    sonar_offset_yaw: [0.0, 0.7853981633974483, -0.7853981633974483]
    sonar_offset_tilt: [0.12217304763960307, 0.12217304763960307,
                        0.12217304763960307]
    sonar_hit_weight: 2.0
    sonar_boundary_tolerance: 0.02
    resolution: 0.05
    unrelated_key: 42
"""


def make_params(**overrides):
    params = {
        "sonar_topics": ["/sonar/front", "/sonar/front_left",
                         "/sonar/front_right"],
        "sonar_offset_x": [0.10, 0.10, 0.10],
        "sonar_offset_y": [0.0, 0.05, -0.05],
        "sonar_offset_yaw": [0.0, 0.7853981633974483,
                             -0.7853981633974483],
        "sonar_offset_tilt": [0.0, 0.0, 0.0],
        "sonar_hit_weight": 2.0,
        "sonar_boundary_tolerance": 0.0,
        "resolution": 0.05,
        "grid_width": 100,
        "grid_height": 100,
        "origin_x": -2.5,
        "origin_y": -2.5,
        "cloud_z_min": 0.03,
        "cloud_z_max": 1.0,
        "trajectory_radius": 0.12,
        "trajectory_period_sec": 0.2,
    }
    params.update(overrides)
    return params


def constant_series(pose=(0.0, 0.0, 0.0), start=0.0, end=10.0,
                    step=1.0):
    count = int((end - start) / step) + 1
    return [(start + i * step, pose[0], pose[1], pose[2])
            for i in range(count)]


def reading(topic="/sonar/front", stamp=5.0, range_m=1.0,
            fallback=False):
    return {"topic": topic, "stamp": stamp, "range_m": range_m,
            "fallback": fallback}


class ParseParams(unittest.TestCase):
    def test_scalars_and_lists(self):
        parsed = parse_params_text(PARAMS_TEXT)
        self.assertEqual(2.0, parsed["sonar_hit_weight"])
        self.assertEqual(0.02, parsed["sonar_boundary_tolerance"])
        self.assertEqual([0.0, 0.05, -0.05], parsed["sonar_offset_y"])
        self.assertEqual("/sonar/front", parsed["sonar_topics"][0])
        self.assertNotIn("unrelated_key", parsed)
        self.assertNotIn("use_sim_time", parsed)

    def test_wrapped_list(self):
        parsed = parse_params_text(PARAMS_TEXT)
        self.assertEqual(3, len(parsed["sonar_offset_tilt"]))
        self.assertAlmostEqual(0.12217304763960307,
                               parsed["sonar_offset_tilt"][2])

    def test_defaults_without_file(self):
        params = load_params(None)
        self.assertEqual(1.0, params["sonar_hit_weight"])
        self.assertEqual(0.0, params["sonar_boundary_tolerance"])

    def test_length_mismatch_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "params.yaml"
            path.write_text(
                "sonar_topics: [/sonar/front]\n"
                "sonar_offset_x: [0.10, 0.10]\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                load_params(path)


class LoadSonar(unittest.TestCase):
    def test_rows(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "sonar_stamps.csv"
            path.write_text(
                "topic,stamp_sec,range_m,tf_fallback\n"
                "/sonar/front,54.000000,1.899156,0\n"
                "/sonar/front_left,54.500000,,1\n"
                "/sonar/front_right,55.000000,inf,0\n",
                encoding="utf-8")
            rows = load_sonar_csv(path)
        self.assertEqual(3, len(rows))
        self.assertAlmostEqual(1.899156, rows[0]["range_m"])
        self.assertIsNone(rows[1]["range_m"])
        self.assertTrue(rows[1]["fallback"])
        self.assertTrue(math.isinf(rows[2]["range_m"]))

    def test_bad_header(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "sonar_stamps.csv"
            path.write_text("a,b,c\n1,2,3\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                load_sonar_csv(path)


class InterpolatePose(unittest.TestCase):
    def test_midpoint(self):
        series = [(0.0, 0.0, 0.0, 0.0), (2.0, 2.0, 4.0, 0.4)]
        pose = interpolate_pose(series, [0.0, 2.0], 1.0)
        self.assertAlmostEqual(1.0, pose[0])
        self.assertAlmostEqual(2.0, pose[1])
        self.assertAlmostEqual(0.2, pose[2])

    def test_yaw_shortest_arc(self):
        series = [(0.0, 0.0, 0.0, 3.10), (2.0, 0.0, 0.0, -3.10)]
        pose = interpolate_pose(series, [0.0, 2.0], 1.0)
        self.assertAlmostEqual(math.pi, abs(pose[2]))

    def test_outside_span(self):
        series = [(1.0, 0.0, 0.0, 0.0), (2.0, 0.0, 0.0, 0.0)]
        self.assertIsNone(interpolate_pose(series, [1.0, 2.0], 0.5))
        self.assertIsNone(interpolate_pose(series, [1.0, 2.0], 2.5))


class ComposeAndOdomSeries(unittest.TestCase):
    def test_compose(self):
        x, y, yaw = compose_pose((1.0, 0.0, math.pi / 2),
                                 (1.0, 0.0, 0.0))
        self.assertAlmostEqual(1.0, x)
        self.assertAlmostEqual(1.0, y)
        self.assertAlmostEqual(math.pi / 2, yaw)

    def test_no_correction_is_identity(self):
        odom = constant_series((0.5, -0.5, 0.3))
        self.assertEqual(odom, odom_in_map_series(odom, []))

    def test_constant_correction_applies(self):
        odom = [(0.0, 1.0, 0.0, 0.0), (1.0, 1.0, 0.0, 0.0)]
        correction = [(0.0, 0.0, 2.0, 0.0), (1.0, 0.0, 2.0, 0.0)]
        composed = odom_in_map_series(odom, correction)
        self.assertAlmostEqual(2.0, composed[0][2])


class BuildGrid(unittest.TestCase):
    def test_hit_endpoint_occupied(self):
        grid, stats = build_grid([reading(range_m=1.02)],
                                 constant_series(), make_params(), 4.0)
        # Sensor at (0.10, 0, 0); endpoint (1.12, 0) -> cell (72, 50).
        self.assertEqual(OCCUPIED, grid.value_at(72, 50))
        self.assertEqual(1, stats["placed"])
        self.assertEqual(1, stats["hits"])

    def test_no_return_carves_free(self):
        grid, stats = build_grid([reading(range_m=None)],
                                 constant_series(), make_params(), 4.0)
        # The beam crosses cell (60, 50) (x in [0.5, 0.55)) freely.
        self.assertEqual(FREE, grid.value_at(60, 50))
        self.assertEqual(0, stats["hits"])

    def test_skips(self):
        rows = [reading(stamp=99.0),
                reading(topic="/sonar/unknown")]
        _grid, stats = build_grid(rows, constant_series(),
                                  make_params(), 4.0)
        self.assertEqual(1, stats["skipped_no_pose"])
        self.assertEqual(1, stats["skipped_unknown_topic"])

    def test_boundary_tolerance_votes_neighbour(self):
        # Endpoint at x = 1.99: its cell is [1.95, 2.00); the far
        # edge is 0.01 m ahead, within the 0.02 m tolerance.
        rows = [reading(range_m=1.89)]
        grid, _stats = build_grid(
            rows, constant_series(),
            make_params(sonar_boundary_tolerance=0.02), 4.0)
        self.assertEqual(OCCUPIED, grid.value_at(90, 50))
        grid, _stats = build_grid(
            rows, constant_series(),
            make_params(sonar_boundary_tolerance=0.0), 4.0)
        self.assertEqual(UNKNOWN, grid.value_at(90, 50))

    def test_cloud_layer(self):
        grid, stats = build_grid(
            [], constant_series(), make_params(), 4.0,
            cloud_points=[(1.0, 1.0, 0.5), (0.0, 0.0, 0.0)])
        # (1.0, 1.0) is inside the height band; (0, 0, 0) is not.
        self.assertEqual(OCCUPIED, grid.value_at(70, 70))
        self.assertEqual(1, stats["cloud_cells"])


class CarveSeries(unittest.TestCase):
    def test_period_stepping(self):
        class FakeGrid:
            def __init__(self):
                self.carved = []

            def carve_trajectory(self, x, y, radius):
                self.carved.append((x, y))

        grid = FakeGrid()
        series = [(0.0, 0.0, 0.0, 0.0), (0.1, 1.0, 0.0, 0.0),
                  (0.2, 2.0, 0.0, 0.0), (0.3, 3.0, 0.0, 0.0)]
        self.assertEqual(2, carve_series(grid, series, 0.12, 0.2))
        self.assertEqual([(0.0, 0.0), (2.0, 0.0)], grid.carved)


class CompareValues(unittest.TestCase):
    def test_identical(self):
        values = [FREE, OCCUPIED, UNKNOWN, OCCUPIED]
        result = compare_values(values, list(values))
        self.assertEqual(1.0, result["agreement"])
        self.assertEqual(1.0, result["occupied_iou"])

    def test_difference(self):
        result = compare_values([OCCUPIED, FREE], [FREE, FREE])
        self.assertEqual(0.5, result["agreement"])
        self.assertEqual(0.0, result["occupied_iou"])
        self.assertEqual(1, result["occupied_reconstructed"])


class LoadMapPose(unittest.TestCase):
    def test_correction_rows(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "map_pose.csv"
            path.write_text(
                "sec,nanosec,opt_x,opt_y,opt_yaw,corr_x,corr_y,corr_yaw\n"
                "10,0,1.0,2.0,0.5,,,\n"
                "11,0,1.1,2.0,0.5,0.1,0.0,0.01\n", encoding="utf-8")
            optimized, correction = load_map_pose_csv(path)
        self.assertEqual(2, len(optimized))
        self.assertEqual(1, len(correction))


class MainCli(unittest.TestCase):
    def test_missing_inputs_exit_2(self):
        with tempfile.TemporaryDirectory() as directory:
            code = main([str(Path(directory) / "nope"),
                         "--out-dir", str(Path(directory) / "out")])
        self.assertEqual(2, code)

    def _write_run_dir(self, directory):
        run_dir = Path(directory) / "run"
        run_dir.mkdir()
        (run_dir / "sonar_stamps.csv").write_text(
            "topic,stamp_sec,range_m,tf_fallback\n"
            "/sonar/front,5.000000,1.000000,0\n", encoding="utf-8")
        rows = ["sec,nanosec,opt_x,opt_y,opt_yaw,"
                "corr_x,corr_y,corr_yaw"]
        pose_rows = ["sec,nanosec,x,y,yaw"]
        for sec in range(11):
            rows.append(f"{sec},0,0.0,0.0,0.0,0.0,0.0,0.0")
            pose_rows.append(f"{sec},0,0.0,0.0,0.0")
        (run_dir / "map_pose.csv").write_text(
            "\n".join(rows) + "\n", encoding="utf-8")
        (run_dir / "odom.csv").write_text(
            "\n".join(pose_rows) + "\n", encoding="utf-8")
        return run_dir

    def test_full_run_writes_grid_and_report(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = self._write_run_dir(directory)
            out_dir = Path(directory) / "out"
            code = main([str(run_dir), "--out-dir", str(out_dir)])
            self.assertEqual(0, code)
            self.assertTrue((out_dir / "synthetic_grid.pgm").is_file())
            report = json.loads(
                (out_dir / "reconstruction.json").read_text(
                    encoding="utf-8"))
            self.assertEqual("odom", report["pose_source"])
            self.assertEqual(1, report["sonar"]["placed"])
            self.assertIsNone(report["live_comparison"])

    def test_until_excludes_late_readings(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = self._write_run_dir(directory)
            with open(run_dir / "sonar_stamps.csv", "a",
                      encoding="utf-8") as f:
                f.write("/sonar/front,9.000000,1.000000,0\n")
            report = reconstruct(run_dir, Path(directory) / "out",
                                 until=6.0)
            self.assertEqual(2, report["sonar"]["recorded_total"])
            self.assertEqual(1, report["sonar"]["total"])
            self.assertEqual(1, report["sonar"]["skipped_after_until"])
            self.assertEqual(6.0, report["until"])


if __name__ == "__main__":
    unittest.main()
