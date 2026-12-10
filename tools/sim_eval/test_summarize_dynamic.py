import json
import shutil
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from tools.sim_eval import summarize_dynamic

SCENARIOS = Path(__file__).parent / "scenarios"

# A 1 m room on a 0.1 m grid over [0, 1]^2, so the cell arithmetic
# of the grid sections can be checked by hand.
SCENARIO = """\
scenario: probe_test
objects:
  - name: B
    kind: box
    center: [0.95, 0.05]
    size: [0.10, 0.10]
    height: 0.40
actors:
  - name: A
    kind: box
    size: [0.20, 0.0]
    height: 0.40
    waypoints: [[0.05, 0.95], [0.35, 0.95]]
    speed: 0.20
    start: {type: at_start}
  - name: C
    kind: box
    size: [0.20, 0.20]
    height: 0.40
    waypoints: [[0.50, 0.50]]
    start: {type: hidden}
doorways:
  - name: D
    rect: [0.80, 0.0, 1.0, 0.20]
events:
  - name: E1
    trigger: {type: time, at: 120.0}
    repeat_every: 30.0
    actions: [{type: show, target: B}]
  - name: E2
    trigger: {type: ego_within, center: [0.5, 0.5], radius: 0.25}
    actions: [{type: hide, target: A}]
"""


def write_run(directory):
    run = Path(directory)
    (run / "scenario.yaml").write_text(SCENARIO, encoding="utf-8")
    (run / "events.jsonl").write_text(
        '{"name": "E1", "sim_time": 120.0, "trigger": "time",'
        ' "actions": ["show"]}\n'
        '{"name": "X", "sim_time": 130.0, "trigger": "time",'
        ' "actions": ["show"]}\n'
        '{"name": "E1", "sim_time": 150.0, "trigger": "time",'
        ' "actions": ["show"]}\n', encoding="utf-8")
    (run / "actor_A.csv").write_text(
        "sec,nanosec,x,y,yaw\n"
        "0,0,0.05,0.95,0.7\n"
        "2,0,0.25,0.95,0.7\n"
        "5,0,0.25,0.95,0.7\n", encoding="utf-8")
    (run / "actor_C.csv").write_text("sec,nanosec,x,y,yaw\n",
                                     encoding="utf-8")
    (run / "actor_Z.csv").write_text("sec,nanosec,x,y,yaw\n",
                                     encoding="utf-8")
    (run / "truth.csv").write_text(
        "sec,nanosec,x,y,yaw\n0,0,0.0,0.0,0.0\n"
        "1,500000000,0.3,0.4,0.1\n", encoding="utf-8")
    pixels = bytearray([254] * 100)
    pixels[0] = 0            # (0, 0), on A's path
    pixels[1] = 128          # (1, 0), on A's path
    pixels[1 * 10 + 2] = 0   # (2, 1), in A's vicinity
    pixels[9 * 10 + 9] = 0   # (9, 9), in D's rect and B's footprint
    (run / "synthetic_grid.pgm").write_bytes(
        b"P5\n10 10\n255\n" + bytes(pixels))
    (run / "synthetic_grid.yaml").write_text(
        "image: synthetic_grid.pgm\nresolution: 0.1\n"
        "origin: [0.0, 0.0, 0.0]\nnegate: 0\n", encoding="utf-8")
    (run / "sonar_stamps.csv").write_text(
        "topic,stamp_sec,range_m,tf_fallback\n"
        "/sonar/front,1.0,1.5,0\n"
        "/sonar/front_left,2.0,inf,1\n"
        "/sonar/front,3.0,,0\n", encoding="utf-8")
    return run


def all_keys(value):
    if isinstance(value, dict):
        keys = set(value)
        for item in value.values():
            keys |= all_keys(item)
        return keys
    if isinstance(value, list):
        keys = set()
        for item in value:
            keys |= all_keys(item)
        return keys
    return set()


class FullRun(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.result = summarize_dynamic.summarize(
            write_run(self.temp.name))

    def tearDown(self):
        self.temp.cleanup()

    def test_no_judgement_and_nothing_missing(self):
        self.assertEqual(self.result["missing_files"], [])
        self.assertEqual(self.result["undeclared_actor_files"],
                         ["actor_Z.csv"])
        self.assertFalse(all_keys(self.result) & {
            "status", "pass", "fail", "passed", "verdict", "criteria",
            "contact", "threshold", "overlap", "overall_pass"})

    def test_events(self):
        events = self.result["events"]
        self.assertEqual(events["record_count"], 3)
        self.assertEqual(events["by_name"]["E1"],
                         {"count": 2, "sim_times": [120.0, 150.0]})
        self.assertEqual(events["by_name"]["E2"],
                         {"count": 0, "sim_times": []})
        self.assertEqual(events["undeclared_names"], ["X"])

    def test_actor_series(self):
        actor = self.result["actors"]["A"]
        self.assertEqual(actor["sample_count"], 3)
        self.assertEqual(actor["first"], {"sim_time": 0.0, "x": 0.05,
                                          "y": 0.95, "yaw": 0.7})
        self.assertEqual(actor["last"]["sim_time"], 5.0)
        self.assertEqual(actor["x_range"], [0.05, 0.25])
        self.assertEqual(actor["yaw_range"], [0.7, 0.7])
        self.assertAlmostEqual(actor["path_length_m"], 0.20)
        self.assertEqual(actor["median_sample_interval_sec"], 2.5)
        self.assertEqual(actor["max_sample_interval_sec"], 3.0)
        distances = [entry["min_distance_m"]
                     for entry in actor["waypoint_min_distances"]]
        self.assertAlmostEqual(distances[0], 0.0)
        self.assertAlmostEqual(distances[1], 0.10)
        empty = self.result["actors"]["C"]
        self.assertEqual(empty["sample_count"], 0)
        self.assertIsNone(empty["first"])
        self.assertIsNone(
            empty["waypoint_min_distances"][0]["min_distance_m"])

    def test_grid(self):
        grid = self.result["grid"]
        self.assertEqual((grid["width"], grid["height"]), (10, 10))
        self.assertEqual(grid["cells"], {
            "cell_count": 100, "occupied": 3, "unknown": 1,
            "free": 96, "other": 0})
        # Half diagonal 0.1 m around (0.05, 0.95) and (0.25, 0.95):
        # (0,0) (1,0) (0,1) and (1,0) (2,0) (3,0) (2,1).
        vicinity = grid["actor_path_vicinity"]["A"]
        self.assertAlmostEqual(vicinity["radius_m"], 0.10)
        self.assertEqual(vicinity["cell_count"], 6)
        self.assertEqual(vicinity["occupied"], 2)
        self.assertEqual(vicinity["unknown"], 1)
        self.assertIsNone(grid["actor_path_vicinity"]["C"])
        self.assertEqual(grid["doorways"]["D"]["cell_count"], 4)
        self.assertEqual(grid["doorways"]["D"]["occupied"], 1)
        self.assertEqual(grid["objects"]["B"], {
            "cell_count": 1, "occupied": 1, "unknown": 0,
            "free": 0, "other": 0})

    def test_truth_and_sonar(self):
        self.assertEqual(self.result["ego_truth_file"], "truth.csv")
        self.assertEqual(self.result["ego_truth"]["sample_count"], 2)
        self.assertAlmostEqual(
            self.result["ego_truth"]["path_length_m"], 0.5)
        sonar = self.result["sonar"]
        self.assertEqual(sonar["reading_count"], 3)
        self.assertEqual(sonar["topics"],
                         {"/sonar/front": 2, "/sonar/front_left": 1})
        self.assertEqual(sonar["finite_range_count"], 1)
        self.assertEqual(sonar["range_m"], [1.5, 1.5])
        self.assertEqual(sonar["tf_fallback_count"], 1)


class CenterDistance(unittest.TestCase):
    def test_minimum_uses_the_interpolated_ego_position(self):
        # Only the actor samples inside the ego range are compared,
        # and the minimum sits between ego samples: at 2.5 s the
        # ego is interpolated to (2.5, 0.0), not snapped to an end.
        result = summarize_dynamic.center_distance_summary(
            [(0.0, 0.0, 0.0, 0.0), (10.0, 10.0, 0.0, 0.0)],
            [(-1.0, 0.0, 0.0, 0.0), (2.5, 2.5, 0.3, 0.0),
             (5.0, 5.0, 1.0, 0.0), (11.0, 10.0, 0.0, 0.0)])
        self.assertEqual(result["compared_sample_count"], 2)
        self.assertAlmostEqual(result["min_center_distance_m"], 0.3)
        self.assertEqual(result["sim_time"], 2.5)
        self.assertEqual(result["ego_position"], {"x": 2.5, "y": 0.0})
        self.assertEqual(result["actor_position"], {"x": 2.5, "y": 0.3})

    def test_exact_and_duplicate_ego_times(self):
        result = summarize_dynamic.center_distance_summary(
            [(0.0, 0.0, 0.0, 0.0), (5.0, 5.0, 0.0, 0.0),
             (5.0, 9.0, 9.0, 0.0), (10.0, 10.0, 0.0, 0.0)],
            [(5.0, 5.0, 0.2, 0.0)])
        self.assertEqual(result["compared_sample_count"], 1)
        self.assertAlmostEqual(result["min_center_distance_m"], 0.2)
        self.assertEqual(result["ego_position"], {"x": 5.0, "y": 0.0})

    def test_no_overlap_and_empty_series(self):
        empty = {"compared_sample_count": 0,
                 "min_center_distance_m": None, "sim_time": None,
                 "ego_position": None, "actor_position": None}
        ego = [(0.0, 0.0, 0.0, 0.0), (1.0, 1.0, 0.0, 0.0)]
        self.assertEqual(summarize_dynamic.center_distance_summary(
            ego, [(2.0, 0.0, 0.0, 0.0)]), empty)
        self.assertEqual(summarize_dynamic.center_distance_summary(
            ego, []), empty)
        self.assertEqual(summarize_dynamic.center_distance_summary(
            [], ego), empty)

    def test_explicit_arrival_truth_replaces_the_default(self):
        # An arrival_dynamic/ directory has no truth.csv of its own;
        # naming arrival_probe_truth.csv (with its trial column)
        # supplies the ego truth, so truth.csv is not missing.
        with TemporaryDirectory() as directory:
            run = write_run(directory)
            (run / "truth.csv").unlink()
            arrival = run / "arrival_probe_truth.csv"
            arrival.write_text(
                "trial,sec,nanosec,x,y,yaw\n"
                "1,0,0,0.0,0.0,0.0\n"
                "1,4,0,0.5,1.9,0.1\n", encoding="utf-8")
            result = summarize_dynamic.summarize(run, arrival)
        self.assertEqual(result["missing_files"], [])
        self.assertEqual(result["ego_truth_file"],
                         "arrival_probe_truth.csv")
        self.assertEqual(result["ego_truth"]["sample_count"], 2)
        # A is recorded at 0, 2 and 5 s; the ego range ends at 4 s
        # and the interpolated ego position at 2 s is A's own.
        distance = result["ego_actor_center_distances"]["A"]
        self.assertEqual(distance["compared_sample_count"], 2)
        self.assertAlmostEqual(distance["min_center_distance_m"], 0.0)
        self.assertEqual(distance["sim_time"], 2.0)
        self.assertEqual(distance["ego_position"],
                         {"x": 0.25, "y": 0.95})
        self.assertEqual(distance["actor_position"],
                         {"x": 0.25, "y": 0.95})
        self.assertEqual(
            result["ego_actor_center_distances"]["C"]
            ["compared_sample_count"], 0)
        self.assertFalse(all_keys(result) & {
            "status", "pass", "fail", "verdict", "criteria",
            "contact", "threshold", "overlap"})

    def test_explicit_ego_truth_must_exist(self):
        with TemporaryDirectory() as directory:
            run = write_run(directory)
            missing = run / "arrival_probe_truth.csv"
            with self.assertRaises(ValueError):
                summarize_dynamic.summarize(run, missing)
            self.assertEqual(summarize_dynamic.main(
                [str(run), "--ego-truth", str(missing)]), 2)


class MissingFiles(unittest.TestCase):
    def test_probe_declaration_alone(self):
        with TemporaryDirectory() as directory:
            run = Path(directory)
            shutil.copyfile(SCENARIOS / "dynamic_probe.yaml",
                            run / "scenario.yaml")
            self.assertEqual(summarize_dynamic.main([str(run)]), 0)
            result = json.loads(
                (run / "dynamic_result.json").read_text())
        self.assertEqual(result["scenario"], "dynamic_probe")
        self.assertEqual(result["missing_files"], [
            "events.jsonl", "actor_T1.csv", "actor_H1.csv",
            "actor_DP1.csv", "truth.csv", "synthetic_grid.pgm",
            "synthetic_grid.yaml", "sonar_stamps.csv"])
        self.assertEqual(result["actors"],
                         {"T1": None, "H1": None, "DP1": None})
        for section in ("events", "ego_truth", "grid", "sonar"):
            self.assertIsNone(result[section])
        self.assertIsNone(result["ego_truth_file"])
        self.assertEqual(result["ego_actor_center_distances"],
                         {"T1": None, "H1": None, "DP1": None})

    def test_grid_without_its_yaml_keeps_the_totals(self):
        with TemporaryDirectory() as directory:
            run = write_run(directory)
            (run / "synthetic_grid.yaml").unlink()
            result = summarize_dynamic.summarize(run)
        self.assertEqual(result["missing_files"],
                         ["synthetic_grid.yaml"])
        self.assertEqual(result["grid"]["cells"]["occupied"], 3)
        self.assertIsNone(result["grid"]["actor_path_vicinity"])
        self.assertIsNone(result["grid"]["doorways"])

    def test_no_scenario_is_an_input_error(self):
        with TemporaryDirectory() as directory:
            with self.assertRaises(ValueError):
                summarize_dynamic.summarize(directory)
            self.assertEqual(summarize_dynamic.main([directory]), 2)
