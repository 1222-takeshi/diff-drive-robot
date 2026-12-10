import json
import math
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from tools.sim_eval import footprint_observation as footprint
from tools.sim_eval import summarize_dynamic

SCENARIO = """\
scenario: footprint_test
actors:
  - name: X1
    kind: box
    size: [0.20, 0.20]
    height: 0.40
    waypoints: [[0.50, 0.0], [0.0, 0.0]]
    speed: 0.15
    start: {type: at_start}
"""


def keys(value):
    if isinstance(value, dict):
        return set(value).union(*(keys(v) for v in value.values()), set())
    if isinstance(value, list):
        return set().union(*(keys(v) for v in value), set())
    return set()


class Geometry(unittest.TestCase):
    def test_rotated_rectangle_separation_and_touch(self):
        a = footprint._rectangle((0.0, 0.0), 0.0, (0.2, 0.2))
        b = footprint._rectangle((0.4, 0.0), 0.0, (0.2, 0.2))
        self.assertAlmostEqual(footprint.rectangle_separation(a, b), 0.2)
        touching = footprint._rectangle((0.2, 0.0), 0.0, (0.2, 0.2))
        self.assertEqual(footprint.rectangle_separation(a, touching), 0.0)
        rotated = footprint._rectangle(
            (0.1 + math.sqrt(0.02) + 0.05, 0.0), math.pi / 4,
            (0.2, 0.2))
        self.assertAlmostEqual(
            footprint.rectangle_separation(a, rotated), 0.05)

    def test_wheel_circle_can_be_closest_component(self):
        # The chassis half width is 0.075 m; the left wheel sphere
        # reaches y=0.0979565 m, so a box above it sees the wheel.
        component, separation = footprint.ego_actor_separation(
            (0.0, 0.0, 0.0), (0.0, 0.2479565, 0.0), (0.2, 0.2))
        self.assertEqual(component, "left_wheel")
        self.assertAlmostEqual(separation, 0.05)

    def test_narrow_rectangle_preserves_positive_gap(self):
        a = footprint._rectangle((0.0, 0.0), 0.0, (0.2, 0.15))
        b = footprint._rectangle((0.2 + 5e-12, 0.0), 0.0, (0.2, 0.01))
        self.assertAlmostEqual(footprint.rectangle_separation(a, b),
                               5e-12, delta=1e-16)

    def test_wheel_touch_has_zero_separation(self):
        actor = {"name": "X", "kind": "box", "size": [0.2, 0.2]}
        result = footprint.actor_observation(
            actor, [(0.0, 0.0, 0.0, 0.0)],
            [(0.0, 0.0, math.nextafter(0.1979565, math.inf), 0.0)])
        self.assertEqual(result["ego_component"], "left_wheel")
        self.assertEqual(result["overlap_or_touch_sample_count"], 1)
        self.assertEqual(result["min_separation_m"], 0.0)

    def test_pose_interpolation_uses_shortest_yaw_arc(self):
        pose = footprint.interpolated_pose(
            [(0.0, 0.0, 0.0, math.pi - 0.1),
             (2.0, 2.0, 4.0, -math.pi + 0.1)], 1.0)
        self.assertEqual(pose[:2], (1.0, 2.0))
        self.assertAlmostEqual(abs(pose[2]), math.pi)


class Observation(unittest.TestCase):
    def write_run(self, directory):
        run = Path(directory)
        (run / "scenario.yaml").write_text(SCENARIO, encoding="utf-8")
        (run / "truth.csv").write_text(
            "sec,nanosec,x,y,yaw\n0,0,0,0,0\n2,0,0,0,0\n",
            encoding="utf-8")
        (run / "actor_X1.csv").write_text(
            "sec,nanosec,x,y,yaw\n"
            "0,0,0.5,0,0\n1,0,0.2,0,0\n3,0,0,0,0\n",
            encoding="utf-8")
        return run

    def test_sampled_observation_has_no_verdict(self):
        with TemporaryDirectory() as directory:
            result = footprint.observe(self.write_run(directory))
        actor = result["actors"]["X1"]
        self.assertEqual(actor["compared_sample_count"], 2)
        self.assertEqual(actor["overlap_or_touch_sample_count"], 1)
        self.assertEqual(actor["min_separation_m"], 0.0)
        self.assertEqual(actor["sim_time"], 1.0)
        self.assertEqual(result["vehicle_geometry"]["selection"],
                         "sim-default")
        self.assertFalse(keys(result) & {
            "status", "pass", "fail", "passed", "verdict", "criteria",
            "contact", "threshold", "overall_pass"})

    def test_existing_dynamic_summary_is_unchanged(self):
        with TemporaryDirectory() as directory:
            run = self.write_run(directory)
            before = summarize_dynamic.summarize(run)
            self.assertEqual(footprint.main([
                str(run), "--vehicle-geometry", "sim-default"]), 0)
            after = summarize_dynamic.summarize(run)
            written = json.loads(
                (run / "footprint_observation.json").read_text())
        self.assertEqual(before, after)
        self.assertNotIn("actors", before["ego_actor_center_distances"])
        self.assertEqual(written["actors"]["X1"]["compared_sample_count"], 2)

    def test_geometry_selection_is_required(self):
        with self.assertRaises(SystemExit):
            footprint.main(["run"])

    def test_explicit_output_protects_results(self):
        with TemporaryDirectory() as directory:
            run = self.write_run(directory)
            args = [str(run), "--vehicle-geometry", "sim-default", "--out"]
            for name in ("dynamic_result.json", "result_summary.json"):
                with self.subTest(name=name):
                    result = run / name
                    result.write_text("original")
                    alias = run / f"alias_{name}"
                    alias.symlink_to(result)
                    self.assertEqual(footprint.main(args + [str(result)]), 2)
                    self.assertEqual(footprint.main(args + [str(alias)]), 2)
                    alias.unlink()
                    alias.hardlink_to(result)
                    self.assertEqual(footprint.main(args + [str(alias)]), 2)
                    self.assertEqual(result.read_text(), "original")
                    alias.unlink()
                    result.rename(alias)
                    result.symlink_to(alias)
                    self.assertEqual(footprint.main(args + [str(alias)]), 2)
                    self.assertEqual(alias.read_text(), "original")
            self.assertEqual(footprint.main(args + [str(run / "custom.json")]), 0)

    def test_geometry_provenance_in_run_and_parent(self):
        with TemporaryDirectory() as directory:
            parent = Path(directory)
            run = parent / "arrival_dynamic"
            run.mkdir()
            self.write_run(run)
            truth = parent / "arrival_probe_truth.csv"
            truth.write_text("trial,sec,nanosec,x,y,yaw\n0,0,0,0,0,0\n"
                             "0,2,0,0,0,0\n")
            result = footprint.observe(run, truth)
            self.assertEqual(result["actors"]["X1"]["compared_sample_count"], 2)
            for location in (run, parent):
                with self.subTest(location=location):
                    profile = location / "params" / "profile.yaml"
                    profile.parent.mkdir()
                    profile.touch()
                    with self.assertRaisesRegex(ValueError, "profile.yaml"):
                        footprint.observe(run)
                    profile.unlink()
                    manifest = location / "run_manifest.json"
                    for wheel in ("wheel_diameter_m", "wheel_separation_m"):
                        key = f"profile.vehicle.{wheel}"
                        manifest.write_text(json.dumps(
                            {"sweep": {"parameters": {key: 0.2}}}))
                        with self.assertRaisesRegex(ValueError, wheel):
                            footprint.observe(run)
                        parameters = {key: footprint.SIM_DEFAULT[wheel]}
                        manifest.write_text(json.dumps(
                            {"sweep": {"parameters": parameters}}))
                        self.assertEqual(footprint.observe(run)["scenario"],
                                         "footprint_test")

    def test_rejects_nonfinite_truth(self):
        with TemporaryDirectory() as directory:
            run = self.write_run(directory)
            for name, row in (("truth.csv", "1,0,0,inf,0"),
                              ("actor_X1.csv", "3,0,0,0,nan")):
                with self.subTest(name=name):
                    self.write_run(run)
                    (run / name).write_text(f"sec,nanosec,x,y,yaw\n{row}\n")
                    with self.assertRaisesRegex(ValueError, name):
                        footprint.observe(run)

    def test_rejects_nonfinite_actor_size_even_without_recording(self):
        with TemporaryDirectory() as directory:
            run = self.write_run(directory)
            (run / "actor_X1.csv").unlink()
            for value in (".nan", ".inf", "-.inf"):
                with self.subTest(value=value):
                    (run / "scenario.yaml").write_text(
                        SCENARIO.replace("0.20, 0.20", f"0.20, {value}"))
                    with self.assertRaisesRegex(ValueError, "size"):
                        footprint.observe(run)

    def test_actor_observation_rejects_nonfinite_size(self):
        for value in (math.nan, math.inf, -math.inf):
            with self.subTest(value=value):
                with self.assertRaisesRegex(ValueError, "size"):
                    footprint.actor_observation(
                        {"name": "X", "kind": "box", "size": [0.2, value]},
                        [], [])

    def test_undeclared_shape_is_not_guessed(self):
        with self.assertRaises(ValueError):
            footprint.actor_observation(
                {"name": "X", "kind": "cylinder", "size": [0.2, 0.2]},
                [(0.0, 0.0, 0.0, 0.0)], [(0.0, 0.0, 0.0, 0.0)])


if __name__ == "__main__":
    unittest.main()
