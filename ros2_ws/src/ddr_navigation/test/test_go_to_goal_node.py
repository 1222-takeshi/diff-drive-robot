import importlib.util
import math
import os
import sys
import types
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
_PKG_DIR = os.path.join(_HERE, os.pardir, "ddr_navigation")


def _load_node_module():
    # go_to_goal_node uses a relative import of go_to_goal_core, so
    # load it inside a minimal package context.
    if "ddr_navigation" not in sys.modules:
        pkg = types.ModuleType("ddr_navigation")
        pkg.__path__ = [_PKG_DIR]
        sys.modules["ddr_navigation"] = pkg
    spec = importlib.util.spec_from_file_location(
        "ddr_navigation.go_to_goal_node",
        os.path.join(_PKG_DIR, "go_to_goal_node.py"),
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


ggn = _load_node_module()


class TestYawFromQuaternion(unittest.TestCase):
    def test_identity(self):
        self.assertEqual(ggn.yaw_from_quaternion(0.0, 0.0, 0.0, 1.0),
                         0.0)

    def test_quarter_turn(self):
        s = math.sin(math.pi / 4)
        c = math.cos(math.pi / 4)
        self.assertAlmostEqual(
            ggn.yaw_from_quaternion(0.0, 0.0, s, c), math.pi / 2)

    def test_half_turn(self):
        self.assertAlmostEqual(
            ggn.yaw_from_quaternion(0.0, 0.0, 1.0, 0.0), math.pi)


class TestMinFiniteRange(unittest.TestCase):
    def test_empty(self):
        self.assertIsNone(ggn.min_finite_range([]))

    def test_all_non_finite(self):
        self.assertIsNone(
            ggn.min_finite_range([math.inf, math.nan, None]))

    def test_min_of_finite(self):
        self.assertEqual(
            ggn.min_finite_range([math.inf, 1.5, 0.7, math.nan]),
            0.7)


class TestFreshSonarInput(unittest.TestCase):
    def test_freshness_and_minimum(self):
        cases = (
            ({}, (None, False)),
            ({"front": None}, (None, False)),
            ({"front": (0.8, 1.5), "left": (0.4, 1.75)}, (0.4, True)),
            ({"front": (math.inf, 1.5), "left": (math.inf, 1.75)},
             (None, True)),
            ({"front": (math.inf, 1.5), "left": (0.4, 1.75)}, (0.4, True)),
            ({"front": (0.2, 0.75)}, (None, False)),
            ({"front": (0.2, 1.0)}, (0.2, True)),
            ({"front": (0.2, 0.75), "left": (0.4, 1.75)}, (0.4, False)),
            ({"front": None, "left": (0.4, 1.75)}, (0.4, False)),
        )
        for samples, expected in cases:
            with self.subTest(samples=samples):
                self.assertEqual(ggn.fresh_sonar_input(samples, 2.0, 1.0),
                                 expected)

    def test_nonpositive_timeout(self):
        for timeout in (0.0, -1.0):
            with self.subTest(timeout=timeout), self.assertRaises(ValueError):
                ggn.fresh_sonar_input({}, 2.0, timeout)


class TestComposePlanarPose(unittest.TestCase):
    def test_identity_outer(self):
        inner = (0.4, -0.2, 0.3)
        out = ggn.compose_planar_pose((0.0, 0.0, 0.0), inner)
        for got, want in zip(out, inner):
            self.assertAlmostEqual(got, want)

    def test_identity_inner(self):
        outer = (0.4, -0.2, 0.3)
        out = ggn.compose_planar_pose(outer, (0.0, 0.0, 0.0))
        for got, want in zip(out, outer):
            self.assertAlmostEqual(got, want)

    def test_rotated_outer_moves_inner_translation(self):
        # Outer rotated +90 deg: inner +x offset lands on +y.
        out = ggn.compose_planar_pose(
            (1.0, 2.0, math.pi / 2.0), (0.5, 0.0, 0.25))
        self.assertAlmostEqual(out[0], 1.0)
        self.assertAlmostEqual(out[1], 2.5)
        self.assertAlmostEqual(out[2], math.pi / 2.0 + 0.25)

    def test_yaw_wraps(self):
        out = ggn.compose_planar_pose(
            (0.0, 0.0, 3.0), (0.0, 0.0, 0.5))
        self.assertAlmostEqual(out[2], 3.5 - 2.0 * math.pi)

    def test_matches_manual_composition(self):
        outer = (0.3, -0.1, -0.7)
        inner = (0.2, 0.45, 1.1)
        out = ggn.compose_planar_pose(outer, inner)
        self.assertAlmostEqual(
            out[0], 0.3 + math.cos(-0.7) * 0.2 - math.sin(-0.7) * 0.45)
        self.assertAlmostEqual(
            out[1], -0.1 + math.sin(-0.7) * 0.2 + math.cos(-0.7) * 0.45)
        self.assertAlmostEqual(out[2], 0.4)


if __name__ == "__main__":
    unittest.main()
