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


if __name__ == "__main__":
    unittest.main()
