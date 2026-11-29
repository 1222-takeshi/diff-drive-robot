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

    def test_stamped_hit(self):
        lookup, calls = self._lookup({True: self._transform(1.0, 2.0)})
        policy = sgn.StampedPoseLookup(lookup)
        pose, used_fallback = policy.pose(123.0)
        self.assertEqual(pose, (1.0, 2.0, 0.0))
        self.assertFalse(used_fallback)
        self.assertEqual(calls, [(123.0, 0.0)])

    def test_stamped_miss_falls_back_to_latest(self):
        lookup, calls = self._lookup(
            {True: None, False: self._transform(3.0, 4.0)})
        policy = sgn.StampedPoseLookup(lookup)
        pose, used_fallback = policy.pose(123.0)
        self.assertEqual(pose, (3.0, 4.0, 0.0))
        self.assertTrue(used_fallback)
        self.assertEqual(calls, [(123.0, 0.0), (None, 0.0)])

    def test_stamped_total_miss_reports_fallback(self):
        lookup, calls = self._lookup({True: None, False: None})
        policy = sgn.StampedPoseLookup(lookup)
        pose, used_fallback = policy.pose(123.0)
        self.assertIsNone(pose)
        self.assertTrue(used_fallback)
        self.assertEqual(calls, [(123.0, 0.0), (None, 0.0)])

    def test_unstamped_uses_latest_without_fallback(self):
        lookup, calls = self._lookup({False: self._transform(5.0, 6.0)})
        policy = sgn.StampedPoseLookup(lookup)
        pose, used_fallback = policy.pose(None)
        self.assertEqual(pose, (5.0, 6.0, 0.0))
        self.assertFalse(used_fallback)
        self.assertEqual(calls, [(None, 0.0)])

    def test_unstamped_miss_is_not_a_fallback(self):
        lookup, calls = self._lookup({False: None})
        policy = sgn.StampedPoseLookup(lookup)
        pose, used_fallback = policy.pose(None)
        self.assertIsNone(pose)
        self.assertFalse(used_fallback)
        self.assertEqual(calls, [(None, 0.0)])

    def test_stamped_and_latest_primitives(self):
        lookup, _ = self._lookup(
            {True: self._transform(1.0, 2.0),
             False: self._transform(3.0, 4.0)})
        policy = sgn.StampedPoseLookup(lookup)
        self.assertEqual(policy.stamped(123.0), (1.0, 2.0, 0.0))
        self.assertEqual(policy.latest(), (3.0, 4.0, 0.0))
        lookup, _ = self._lookup({True: None, False: None})
        policy = sgn.StampedPoseLookup(lookup)
        self.assertIsNone(policy.stamped(123.0))
        self.assertIsNone(policy.latest())

    def test_no_lookup_ever_waits(self):
        # The Issue #208 guarantee at the policy seam: whatever
        # the outcome, every TF lookup is issued with a zero
        # timeout, so a callback can never block on the buffer.
        for results in ({True: self._transform(1.0, 2.0)},
                        {True: None, False: self._transform(3.0, 4.0)},
                        {True: None, False: None},
                        {False: self._transform(5.0, 6.0)},
                        {False: None}):
            with self.subTest(results=results):
                calls = []

                def lookup(stamp, timeout_sec):
                    calls.append((stamp, timeout_sec))
                    return results.get(stamp is not None)

                policy = sgn.StampedPoseLookup(lookup)
                policy.pose(123.0)
                policy.pose(None)
                policy.stamped(123.0)
                policy.latest()
                self.assertTrue(calls)
                self.assertTrue(
                    all(timeout == 0.0 for _, timeout in calls))


class TestSonarPlacementScheduler(unittest.TestCase):
    POSE = (1.0, 2.0, 0.0)

    def _run(self, scheduler, now_sec, covered, latest=POSE):
        placed = []
        scheduler.drain(
            now_sec,
            lambda item: self.POSE if covered(item) else None,
            lambda: latest,
            lambda item, pose, fb: placed.append((item, pose, fb)))
        return placed

    def test_immediate_stamped_placement(self):
        scheduler = sgn.SonarPlacementScheduler(1.5, 300)
        scheduler.offer(10.0, "a")
        placed = self._run(scheduler, 10.0, lambda item: True)
        self.assertEqual(placed, [("a", self.POSE, False)])
        self.assertEqual(len(scheduler), 0)

    def test_waits_until_covered_then_stamped(self):
        scheduler = sgn.SonarPlacementScheduler(1.5, 300)
        scheduler.offer(10.0, "a")
        # Coverage arrives 0.6 s after the stamp (the mapping
        # stack's next processing cycle).
        covered = lambda item: self._now >= 10.6
        self._now = 10.2
        self.assertEqual(self._run(scheduler, 10.2, covered), [])
        self.assertEqual(len(scheduler), 1)
        self._now = 10.7
        placed = self._run(scheduler, 10.7, covered)
        self.assertEqual(placed, [("a", self.POSE, False)])
        self.assertEqual(len(scheduler), 0)

    def test_deadline_fallback_uses_latest_pose(self):
        scheduler = sgn.SonarPlacementScheduler(1.5, 300)
        scheduler.offer(10.0, "a")
        never = lambda item: False
        self.assertEqual(self._run(scheduler, 11.4, never), [])
        placed = self._run(scheduler, 11.5, never)
        self.assertEqual(placed, [("a", self.POSE, True)])
        self.assertEqual(len(scheduler), 0)

    def test_deadline_without_any_pose_drops_unrecorded(self):
        scheduler = sgn.SonarPlacementScheduler(1.5, 300)
        scheduler.offer(10.0, "a")
        placed = self._run(scheduler, 12.0, lambda item: False,
                           latest=None)
        self.assertEqual(placed, [])
        self.assertEqual(len(scheduler), 0)

    def test_zero_deadline_places_on_first_drain(self):
        # Deadline 0 is the pre-queue behaviour: stamped when
        # covered, newest pose (fallback) otherwise, at once.
        scheduler = sgn.SonarPlacementScheduler(0.0, 300)
        scheduler.offer(10.0, "a")
        scheduler.offer(10.0, "b")
        placed = self._run(scheduler, 10.0,
                           lambda item: item == "a")
        self.assertEqual(placed, [("a", self.POSE, False),
                                  ("b", self.POSE, True)])
        self.assertEqual(len(scheduler), 0)

    def test_queue_bound_drops_oldest(self):
        scheduler = sgn.SonarPlacementScheduler(1.5, 3)
        for i in range(5):
            scheduler.offer(10.0 + i, i)
        self.assertEqual(scheduler.dropped_count, 2)
        self.assertEqual(len(scheduler), 3)
        placed = self._run(scheduler, 20.0, lambda item: True)
        self.assertEqual([item for item, _, _ in placed], [2, 3, 4])

    def test_full_input_rate_without_loss(self):
        # 30 readings/s for 10 s, coverage lagging each stamp by
        # 0.5 s, deadline 1.5 s: every reading is placed, every
        # placement is stamped, nothing is dropped. This is the
        # input rate the in-callback wait of PR #203 reduced to
        # about 10 placements/s with most readings lost.
        scheduler = sgn.SonarPlacementScheduler(1.5, 300)
        placed = []
        state = {"now": 0.0}

        def stamped_pose(item):
            if state["now"] >= item + 0.5:
                return self.POSE
            return None

        def drain(now):
            state["now"] = now
            scheduler.drain(
                now, stamped_pose, lambda: self.POSE,
                lambda item, pose, fb: placed.append((item, fb)))

        stamps = [i / 30.0 for i in range(300)]
        offered = 0
        now = 0.0
        while now <= 11.0:
            while offered < 300 and stamps[offered] <= now:
                scheduler.offer(stamps[offered], stamps[offered])
                offered += 1
            drain(now)
            now += 0.1
        self.assertEqual(offered, 300)
        self.assertEqual(len(placed), 300)
        self.assertTrue(all(not fb for _, fb in placed))
        self.assertEqual(scheduler.dropped_count, 0)
        self.assertEqual(len(scheduler), 0)


if __name__ == "__main__":
    unittest.main()
