import importlib.util
import math
import os
import sys
import types
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
_PKG_DIR = os.path.join(_HERE, os.pardir, "ddr_navigation")


def _load_node_module():
    # synthetic_grid_node uses a relative import of grid_core, so
    # load it inside a minimal package context.
    if "ddr_navigation" not in sys.modules:
        pkg = types.ModuleType("ddr_navigation")
        pkg.__path__ = [_PKG_DIR]
        sys.modules["ddr_navigation"] = pkg
    spec = importlib.util.spec_from_file_location(
        "ddr_navigation.synthetic_grid_node",
        os.path.join(_PKG_DIR, "synthetic_grid_node.py"),
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


sgn = _load_node_module()

TILT_7DEG = math.radians(7.0)


class TestSonarPlacementRecord(unittest.TestCase):
    def test_counts_by_topic(self):
        record = sgn.SonarPlacementRecord()
        self.assertEqual((record.total_count, record.fallback_count), (0, 0))
        self.assertEqual(record.counts(), {})
        record.record("/sonar/front", 1.0, 2.0, False)
        record.record("/sonar/front", 1.5, None, True)
        record.record("/sonar/front_left", 2.0, 3.0, False)

        self.assertEqual(record.total_count, 3)
        self.assertEqual(record.fallback_count, 1)
        self.assertEqual(record.counts(), {
            "/sonar/front": (2, 1),
            "/sonar/front_left": (1, 0),
        })

    def test_csv_rows(self):
        self.assertEqual(sgn.SONAR_CSV_HEADER,
                         "topic,stamp_sec,range_m,tf_fallback")
        record = sgn.SonarPlacementRecord()
        for range_m, fallback, expected in (
            (1.25, False, "/sonar/front,2.123457,1.25,0"),
            (None, True, "/sonar/front,2.123457,,1"),
            (math.nan, False, "/sonar/front,2.123457,,0"),
            (math.inf, False, "/sonar/front,2.123457,inf,0"),
        ):
            with self.subTest(range_m=range_m):
                row = record.record("/sonar/front", 2.1234567, range_m, fallback)
                self.assertEqual(row, expected)
        self.assertEqual(record.entries, [
            ("/sonar/front", 2.1234567, 1.25, False),
            ("/sonar/front", 2.1234567, None, True),
            ("/sonar/front", 2.1234567, None, False),
            ("/sonar/front", 2.1234567, math.inf, False),
        ])


class TestSensorPose(unittest.TestCase):
    def test_no_offset_keeps_pose(self):
        self.assertEqual(
            sgn.sensor_pose((1.0, 2.0, 0.5), 0.0, 0.0, 0.0),
            (1.0, 2.0, 0.5),
        )

    def test_forward_offset_rotates_with_robot(self):
        sx, sy, syaw = sgn.sensor_pose((0.0, 0.0, math.pi / 2),
                                       0.10, 0.0, 0.0)
        self.assertAlmostEqual(sx, 0.0)
        self.assertAlmostEqual(sy, 0.10)
        self.assertAlmostEqual(syaw, math.pi / 2)


class TestProjectSonarRange(unittest.TestCase):
    def test_level_beam_is_identity(self):
        self.assertEqual(sgn.project_sonar_range(1.5, 4.0, 0.0),
                         (1.5, 4.0))

    def test_tilt_projects_slant_onto_ground(self):
        range_m, max_range_m = sgn.project_sonar_range(
            2.0, 4.0, TILT_7DEG)
        self.assertAlmostEqual(range_m, 2.0 * math.cos(TILT_7DEG))
        self.assertAlmostEqual(max_range_m, 4.0 * math.cos(TILT_7DEG))

    def test_none_passes_through(self):
        range_m, max_range_m = sgn.project_sonar_range(
            None, 4.0, TILT_7DEG)
        self.assertIsNone(range_m)
        self.assertAlmostEqual(max_range_m, 4.0 * math.cos(TILT_7DEG))

    def test_no_return_stays_infinite(self):
        range_m, _ = sgn.project_sonar_range(
            math.inf, 4.0, TILT_7DEG)
        self.assertTrue(math.isinf(range_m))


class TestSonarOffsetDefaults(unittest.TestCase):
    def test_offset_lists_are_parallel(self):
        n = len(sgn.DEFAULT_SONAR_TOPICS)
        self.assertEqual(len(sgn.DEFAULT_SONAR_OFFSET_X), n)
        self.assertEqual(len(sgn.DEFAULT_SONAR_OFFSET_Y), n)
        self.assertEqual(len(sgn.DEFAULT_SONAR_OFFSET_YAW), n)
        self.assertEqual(len(sgn.DEFAULT_SONAR_OFFSET_TILT), n)

    def test_default_tilt_is_level(self):
        # The sim placement supplies its tilt through the params
        # file; the node defaults stay level.
        self.assertTrue(
            all(t == 0.0 for t in sgn.DEFAULT_SONAR_OFFSET_TILT))


class TestPoseFromTransform(unittest.TestCase):
    def _transform(self, x, y, qz, qw):
        return types.SimpleNamespace(
            transform=types.SimpleNamespace(
                translation=types.SimpleNamespace(x=x, y=y, z=0.0),
                rotation=types.SimpleNamespace(x=0.0, y=0.0, z=qz, w=qw),
            )
        )

    def test_identity_rotation(self):
        pose = sgn.pose_from_transform(self._transform(1.0, 2.0, 0.0, 1.0))
        self.assertEqual(pose, (1.0, 2.0, 0.0))

    def test_yaw_from_quaternion(self):
        pose = sgn.pose_from_transform(
            self._transform(-0.5, 0.25, math.sin(0.25), math.cos(0.25)))
        self.assertEqual(pose[:2], (-0.5, 0.25))
        self.assertAlmostEqual(pose[2], 0.5)


class TestStampedPoseLookup(unittest.TestCase):
    def _transform(self, x, y):
        return types.SimpleNamespace(
            transform=types.SimpleNamespace(
                translation=types.SimpleNamespace(x=x, y=y, z=0.0),
                rotation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            )
        )

    def _lookup(self, results):
        # results maps "stamped request?" to the transform to
        # return (or None); every call is recorded.
        calls = []

        def lookup(stamp, timeout_sec):
            calls.append((stamp, timeout_sec))
            return results[stamp is not None]

        return lookup, calls

    def test_stamped_hit_uses_configured_wait(self):
        lookup, calls = self._lookup({True: self._transform(1.0, 2.0)})
        policy = sgn.StampedPoseLookup(lookup, 0.1)
        pose, used_fallback = policy.pose(123.0)
        self.assertEqual(pose, (1.0, 2.0, 0.0))
        self.assertFalse(used_fallback)
        self.assertEqual(calls, [(123.0, 0.1)])

    def test_stamped_miss_falls_back_to_latest(self):
        lookup, calls = self._lookup(
            {True: None, False: self._transform(3.0, 4.0)})
        policy = sgn.StampedPoseLookup(lookup, 0.1)
        pose, used_fallback = policy.pose(123.0)
        self.assertEqual(pose, (3.0, 4.0, 0.0))
        self.assertTrue(used_fallback)
        self.assertEqual(calls, [(123.0, 0.1), (None, 0.0)])

    def test_stamped_total_miss_reports_fallback(self):
        lookup, calls = self._lookup({True: None, False: None})
        policy = sgn.StampedPoseLookup(lookup, 0.1)
        pose, used_fallback = policy.pose(123.0)
        self.assertIsNone(pose)
        self.assertTrue(used_fallback)
        self.assertEqual(calls, [(123.0, 0.1), (None, 0.0)])

    def test_unstamped_never_waits_nor_falls_back(self):
        lookup, calls = self._lookup({False: self._transform(5.0, 6.0)})
        policy = sgn.StampedPoseLookup(lookup, 0.1)
        pose, used_fallback = policy.pose(None)
        self.assertEqual(pose, (5.0, 6.0, 0.0))
        self.assertFalse(used_fallback)
        self.assertEqual(calls, [(None, 0.0)])

    def test_unstamped_miss_is_not_a_fallback(self):
        lookup, calls = self._lookup({False: None})
        policy = sgn.StampedPoseLookup(lookup, 0.1)
        pose, used_fallback = policy.pose(None)
        self.assertIsNone(pose)
        self.assertFalse(used_fallback)
        self.assertEqual(calls, [(None, 0.0)])

    def test_zero_wait_keeps_previous_call_shape(self):
        # With the node default (0 s) the stamped lookup is
        # attempted without a wait, as before Issue #201.
        lookup, calls = self._lookup({True: self._transform(1.0, 2.0)})
        policy = sgn.StampedPoseLookup(lookup, 0.0)
        pose, used_fallback = policy.pose(123.0)
        self.assertEqual(pose, (1.0, 2.0, 0.0))
        self.assertFalse(used_fallback)
        self.assertEqual(calls, [(123.0, 0.0)])


if __name__ == "__main__":
    unittest.main()
