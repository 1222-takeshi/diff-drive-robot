import subprocess
import tempfile
import unittest
from pathlib import Path

import yaml

from tools.sim_eval import sweep_params as sp

PROFILE_BASE = {"/**": {"ros__parameters": {
    "profile": {"robot": "diffdrive", "unit": "default",
                "schema_version": 1},
    "vehicle": {"wheel_diameter_m": 0.067183,
                "wheel_separation_m": 0.12873},
    "wheels": {"left": {"motor": {"gain": 1.0}}},
}}}
GO_TO_GOAL_BASE = {"/go_to_goal": {"ros__parameters": {
    "max_linear_speed": 0.20, "linear_gain": 1.0}}}
RTABMAP_BASE = {"/rtabmap/rtabmap": {"ros__parameters": {
    "Rtabmap/DetectionRate": 1.0, "Kp/MaxFeatures": 500}}}


class ParseParameter(unittest.TestCase):
    def test_profile_name_splits_into_path_segments(self):
        kind, key = sp.parse_parameter("profile.vehicle.wheel_diameter_m")
        self.assertEqual("profile", kind)
        self.assertEqual(("vehicle", "wheel_diameter_m"), key)

    def test_profile_nested_path(self):
        kind, key = sp.parse_parameter("profile.wheels.left.motor.gain")
        self.assertEqual(("wheels", "left", "motor", "gain"), key)

    def test_params_name_keeps_the_flat_key(self):
        kind, key = sp.parse_parameter("go_to_goal.max_linear_speed")
        self.assertEqual(("go_to_goal", "max_linear_speed"),
                         (kind, key))

    def test_params_key_may_contain_a_slash(self):
        kind, key = sp.parse_parameter("rtabmap.Rtabmap/DetectionRate")
        self.assertEqual(("rtabmap", "Rtabmap/DetectionRate"),
                         (kind, key))

    def test_unknown_kind_is_refused(self):
        with self.assertRaises(sp.SweepError):
            sp.parse_parameter("sonar.range_max_m")

    def test_malformed_names_are_refused(self):
        for bad in ("profile", "profile.", ".vehicle.x",
                    "profile.vehicle..x", 42, None):
            with self.assertRaises(sp.SweepError):
                sp.parse_parameter(bad)


class ExpandPoints(unittest.TestCase):
    def test_product_in_declaration_order(self):
        points = sp.expand_points({"parameters": {
            "profile.vehicle.wheel_diameter_m": [0.067183, 0.063824],
            "go_to_goal.max_linear_speed": [0.20, 0.12]}})
        self.assertEqual(
            [{"point": "g1", "parameters": {
                "profile.vehicle.wheel_diameter_m": 0.067183,
                "go_to_goal.max_linear_speed": 0.20}},
             {"point": "g2", "parameters": {
                 "profile.vehicle.wheel_diameter_m": 0.067183,
                 "go_to_goal.max_linear_speed": 0.12}},
             {"point": "g3", "parameters": {
                 "profile.vehicle.wheel_diameter_m": 0.063824,
                 "go_to_goal.max_linear_speed": 0.20}},
             {"point": "g4", "parameters": {
                 "profile.vehicle.wheel_diameter_m": 0.063824,
                 "go_to_goal.max_linear_speed": 0.12}}],
            points)

    def test_combinations_are_appended_after_the_product(self):
        points = sp.expand_points({
            "parameters": {"base_driver.wheel_radius": [0.0335915]},
            "combinations": [
                {"profile.vehicle.wheel_diameter_m": 0.063824,
                 "base_driver.wheel_radius": 0.031912}]})
        self.assertEqual(["g1", "g2"], [p["point"] for p in points])
        self.assertEqual(
            {"profile.vehicle.wheel_diameter_m": 0.063824,
             "base_driver.wheel_radius": 0.031912},
            points[1]["parameters"])

    def test_combinations_only(self):
        points = sp.expand_points({"combinations": [
            {"go_to_goal.max_linear_speed": 0.12}]})
        self.assertEqual(
            [{"point": "g1",
              "parameters": {"go_to_goal.max_linear_speed": 0.12}}],
            points)

    def test_empty_grid_is_refused(self):
        for bad in ({}, {"parameters": {}}, {"combinations": []},
                    {"parameters": {"go_to_goal.max_linear_speed": []}},
                    {"combinations": [{}]}, "not-a-mapping"):
            with self.assertRaises(sp.SweepError):
                sp.expand_points(bad)

    def test_unknown_items_and_bad_values_are_refused(self):
        with self.assertRaises(sp.SweepError):
            sp.expand_points({"params": {}})
        with self.assertRaises(sp.SweepError):
            sp.expand_points({"parameters": {
                "go_to_goal.max_linear_speed": [[0.2]]}})
        with self.assertRaises(sp.SweepError):
            sp.expand_points({"parameters": {"lidar.beam_count": [360]}})

    def test_sweep_id_defaults_to_the_suite_id(self):
        self.assertEqual("i293-suite-x",
                         sp.sweep_id_of({}, "i293-suite-x"))
        self.assertEqual("i293-sweep-x",
                         sp.sweep_id_of({"id": "i293-sweep-x"},
                                        "i293-suite-x"))
        with self.assertRaises(sp.SweepError):
            sp.sweep_id_of({"id": "  "}, "i293-suite-x")


class VariantData(unittest.TestCase):
    def test_profile_value_is_applied_at_the_path(self):
        variant = sp.variant_data("profile", PROFILE_BASE, {
            "profile.vehicle.wheel_diameter_m": 0.063824})
        params = variant["/**"]["ros__parameters"]
        self.assertEqual(0.063824, params["vehicle"]["wheel_diameter_m"])
        self.assertEqual(0.12873, params["vehicle"]["wheel_separation_m"])

    def test_profile_nested_value_is_applied(self):
        variant = sp.variant_data("profile", PROFILE_BASE, {
            "profile.wheels.left.motor.gain": 1.1})
        params = variant["/**"]["ros__parameters"]
        self.assertEqual(1.1, params["wheels"]["left"]["motor"]["gain"])

    def test_params_value_is_applied_flat(self):
        variant = sp.variant_data("go_to_goal", GO_TO_GOAL_BASE, {
            "go_to_goal.max_linear_speed": 0.12})
        params = variant["/go_to_goal"]["ros__parameters"]
        self.assertEqual(0.12, params["max_linear_speed"])
        self.assertEqual(1.0, params["linear_gain"])

    def test_slash_key_is_applied(self):
        variant = sp.variant_data("rtabmap", RTABMAP_BASE, {
            "rtabmap.Rtabmap/DetectionRate": 0.5})
        params = variant["/rtabmap/rtabmap"]["ros__parameters"]
        self.assertEqual(0.5, params["Rtabmap/DetectionRate"])

    def test_assignments_of_other_kinds_are_skipped(self):
        variant = sp.variant_data("go_to_goal", GO_TO_GOAL_BASE, {
            "profile.vehicle.wheel_diameter_m": 0.063824,
            "go_to_goal.max_linear_speed": 0.12})
        params = variant["/go_to_goal"]["ros__parameters"]
        self.assertEqual(0.12, params["max_linear_speed"])

    def test_missing_keys_are_refused(self):
        with self.assertRaises(sp.SweepError):
            sp.variant_data("profile", PROFILE_BASE, {
                "profile.vehicle.weight_kg": 1.0})
        with self.assertRaises(sp.SweepError):
            sp.variant_data("go_to_goal", GO_TO_GOAL_BASE, {
                "go_to_goal.no_such_key": 1.0})

    def test_the_base_is_not_modified(self):
        sp.variant_data("go_to_goal", GO_TO_GOAL_BASE, {
            "go_to_goal.max_linear_speed": 0.12})
        params = GO_TO_GOAL_BASE["/go_to_goal"]["ros__parameters"]
        self.assertEqual(0.20, params["max_linear_speed"])

    def test_kinds_of_a_point(self):
        self.assertEqual(
            ["profile", "base_driver", "go_to_goal"],
            sp.kinds_of({"go_to_goal.max_linear_speed": 0.12,
                         "profile.vehicle.wheel_diameter_m": 0.06,
                         "base_driver.wheel_radius": 0.03}))


class ReadBase(unittest.TestCase):
    def make_repo(self, directory):
        repo = Path(directory) / "repo"
        repo.mkdir()
        profile = repo / "profiles" / "diffdrive" / "default.yaml"
        profile.parent.mkdir(parents=True)
        profile.write_text(yaml.safe_dump(PROFILE_BASE),
                           encoding="utf-8")
        params = repo / sp.PARAMS_REPO_PATHS["go_to_goal"]
        params.parent.mkdir(parents=True)
        params.write_text(yaml.safe_dump(GO_TO_GOAL_BASE),
                          encoding="utf-8")

        def git(*args):
            subprocess.run(["git", "-C", str(repo)] + list(args),
                           check=True, capture_output=True, text=True)

        git("init", "-q")
        git("add", "-A")
        git("-c", "user.email=test@example.invalid", "-c",
            "user.name=test", "commit", "-q", "-m", "base")
        out = subprocess.run(
            ["git", "-C", str(repo), "rev-parse", "HEAD"],
            check=True, capture_output=True, text=True)
        return repo, out.stdout.strip()

    def test_reads_the_profile_and_params_at_the_commit(self):
        with tempfile.TemporaryDirectory() as directory:
            repo, commit = self.make_repo(directory)
            profile = sp.read_base("profile", repo, commit, repo, commit)
            self.assertEqual(PROFILE_BASE, profile)
            params = sp.read_base("go_to_goal", repo, commit, repo, commit)
            self.assertEqual(GO_TO_GOAL_BASE, params)

    def test_a_missing_commit_is_an_error(self):
        with tempfile.TemporaryDirectory() as directory:
            repo, _commit = self.make_repo(directory)
            with self.assertRaises(sp.SweepError):
                sp.read_base("profile", repo, "0" * 40, repo, "0" * 40)


class DumpVariant(unittest.TestCase):
    def test_round_trip(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "nested" / "go_to_goal.yaml"
            sp.dump_variant(GO_TO_GOAL_BASE, path)
            loaded = yaml.safe_load(path.read_text(encoding="utf-8"))
            self.assertEqual(GO_TO_GOAL_BASE, loaded)


if __name__ == "__main__":
    unittest.main()
