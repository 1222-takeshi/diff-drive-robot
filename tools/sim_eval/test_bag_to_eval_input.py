import csv
import json
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

from tools.sim_eval import (bag_to_eval_input as conv, record_odom,
                            record_rtabmap_info, record_tf, record_truth)


def stamp(sec, nanosec=0):
    return NS(sec=sec, nanosec=nanosec)


def pose_msg(sec, x, y, yaw=0.0, nanosec=0):
    half = yaw / 2.0
    return NS(header=NS(stamp=stamp(sec, nanosec)),
              pose=NS(position=NS(x=x, y=y, z=0.0),
                      orientation=NS(x=0.0, y=0.0,
                                     z=math.sin(half),
                                     w=math.cos(half))))


def odom_msg(sec, x, y, yaw=0.0, nanosec=0):
    msg = pose_msg(sec, x, y, yaw, nanosec)
    return NS(header=msg.header, pose=NS(pose=msg.pose))


def info_msg(sec, ref_id, loop_id, stats=None):
    stats = stats or {}
    return NS(header=NS(stamp=stamp(sec)),
              ref_id=ref_id, loop_closure_id=loop_id,
              stats_keys=list(stats.keys()),
              stats_values=list(stats.values()))


def transform(parent, child, x=0.0, y=0.0, yaw=0.0, sec=0, nanosec=0):
    half = yaw / 2.0
    return NS(header=NS(frame_id=parent, stamp=stamp(sec, nanosec)),
              child_frame_id=child,
              transform=NS(
                  translation=NS(x=x, y=y, z=0.0),
                  rotation=NS(x=0.0, y=0.0, z=math.sin(half),
                              w=math.cos(half))))


def tf_msg(*transforms):
    return NS(transforms=list(transforms))


def clock_msg(sec, nanosec=0):
    return NS(clock=stamp(sec, nanosec))


def read_csv(path):
    with open(path, encoding="utf-8", newline="") as f:
        return list(csv.reader(f))


class Extraction(unittest.TestCase):
    def test_odom_and_truth_samples(self):
        self.assertEqual(
            (3, 7, 1.0, 2.0, 0.0, 0.0, 0.0, 1.0),
            conv.odom_sample(odom_msg(3, 1.0, 2.0, nanosec=7)))
        self.assertEqual(
            (4, 0, -1.0, 0.5, 0.0, 0.0, 0.0, 1.0),
            conv.truth_sample(pose_msg(4, -1.0, 0.5)))

    def test_info_sample_and_stats(self):
        msg = info_msg(5, 12, 9, {"Processing time": 0.25})
        self.assertEqual((5, 0, 12, 9), conv.info_sample(msg))
        self.assertEqual({"Processing time": 0.25}, conv.info_stats(msg))


class ComposeTransforms(unittest.TestCase):
    def test_translation_only(self):
        outer = (1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        inner = (0.5, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        self.assertEqual((1.5, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0),
                         conv.compose_transforms(outer, inner))

    def test_rotation_rotates_the_inner_translation(self):
        # Outer yaw +90 deg: the inner +x step lands on +y.
        half = math.pi / 4.0
        outer = (0.0, 0.0, 0.0, 0.0, 0.0, math.sin(half), math.cos(half))
        inner = (1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        x, y, _z, _qx, _qy, qz, qw = conv.compose_transforms(outer, inner)
        self.assertAlmostEqual(0.0, x)
        self.assertAlmostEqual(1.0, y)
        self.assertAlmostEqual(math.sin(half), qz)
        self.assertAlmostEqual(math.cos(half), qw)


class Conversion(unittest.TestCase):
    def setUp(self):
        self.converter = conv.BagConverter()

    def test_files_match_the_live_recorders(self):
        c = self.converter
        c.feed("/odom", odom_msg(1, 0.1, 0.0))
        c.feed("/odom", odom_msg(2, 0.2, 0.0))
        c.feed("/sim/truth", pose_msg(1, 0.1, 0.01))
        c.feed("/rtabmap/info", info_msg(2, 7, 0, {"k": 1.5}))
        c.feed("/tf", tf_msg(transform("odom", "base_link", sec=1)))

        with tempfile.TemporaryDirectory() as tmp:
            written = c.save_all(tmp)
            out = Path(tmp)
            self.assertEqual(2, written["odom.csv"])
            self.assertEqual(1, written["truth.csv"])
            self.assertEqual(1, written["info.csv"])
            self.assertEqual(1, written["tf_samples.json"])

            # The same samples through the live recorders give the
            # same files: the conversion reuses their code, and
            # this pins that wiring.
            live_odom = record_odom.SampleRecorder()
            live_odom.record_odom(conv.odom_sample(odom_msg(1, 0.1, 0.0)))
            live_odom.record_odom(conv.odom_sample(odom_msg(2, 0.2, 0.0)))
            live_path = out / "live_odom.csv"
            live_odom.save(live_path)
            self.assertEqual(read_csv(live_path),
                             read_csv(out / "odom.csv"))

            live_truth = record_truth.SampleRecorder()
            live_truth.record_truth(
                conv.truth_sample(pose_msg(1, 0.1, 0.01)))
            live_truth.save(out / "live_truth.csv")
            self.assertEqual(read_csv(out / "live_truth.csv"),
                             read_csv(out / "truth.csv"))

            live_info = record_rtabmap_info.InfoRecorder()
            live_info.record_info((2, 0, 7, 0), {"k": 1.5})
            live_info.save(str(out / "live_info"))
            self.assertEqual(read_csv(out / "live_info.csv"),
                             read_csv(out / "info.csv"))
            with open(out / "info_stats.json", encoding="utf-8") as f:
                self.assertEqual([{"k": 1.5}], json.load(f))

            payload = record_tf.SampleRecorder()
            payload.record_tf([("odom", "base_link", 1, 0)])
            payload.record_odom((1, 0))
            payload.record_odom((2, 0))
            with open(out / "tf_samples.json", encoding="utf-8") as f:
                self.assertEqual(payload.payload(), json.load(f))

    def test_topic_counts(self):
        c = self.converter
        c.feed("/odom", odom_msg(1, 0.0, 0.0))
        c.feed("/scan", NS())
        c.feed("/scan", NS())
        self.assertEqual({"/odom": 1, "/scan": 2}, c.topic_counts)


class MapPoseSampling(unittest.TestCase):
    def setUp(self):
        self.converter = conv.BagConverter()

    def feed_chain(self, sec=0):
        self.converter.feed("/tf", tf_msg(
            transform("map", "odom", x=1.0, y=0.0, sec=sec),
            transform("odom", "base_link", x=0.5, y=0.0, sec=sec)))

    def test_no_sample_before_the_chain_exists(self):
        self.converter.feed("/clock", clock_msg(0))
        self.converter.feed("/clock", clock_msg(1))
        self.assertEqual([], self.converter.map_pose.samples)

    def test_samples_compose_through_odom_at_10_hz(self):
        c = self.converter
        self.feed_chain()
        c.feed("/clock", clock_msg(0, 0))
        c.feed("/clock", clock_msg(0, 50_000_000))   # +0.05 s: no tick
        c.feed("/clock", clock_msg(0, 120_000_000))  # +0.12 s: tick
        samples = c.map_pose.samples
        self.assertEqual(2, len(samples))
        sec, nanosec, opt, corr = samples[0]
        self.assertEqual((0, 0), (sec, nanosec))
        # map -> base_link composed through map -> odom: 1.0 + 0.5.
        self.assertAlmostEqual(1.5, opt[0])
        self.assertAlmostEqual(0.0, opt[1])
        # corr is map -> odom itself.
        self.assertAlmostEqual(1.0, corr[0])
        self.assertEqual((0, 120_000_000),
                         (samples[1][0], samples[1][1]))

    def test_direct_transform_wins_over_composition(self):
        c = self.converter
        self.feed_chain()
        c.feed("/tf", tf_msg(
            transform("map", "base_link", x=9.0, y=0.0, sec=0)))
        c.feed("/clock", clock_msg(0))
        opt = c.map_pose.samples[0][2]
        self.assertAlmostEqual(9.0, opt[0])

    def test_static_transforms_feed_the_chain(self):
        c = self.converter
        c.feed("/tf_static", tf_msg(
            transform("map", "odom", x=2.0, y=0.0)))
        c.feed("/tf", tf_msg(transform("odom", "base_link", x=0.25)))
        c.feed("/clock", clock_msg(0))
        opt = c.map_pose.samples[0][2]
        self.assertAlmostEqual(2.25, opt[0])
        # /tf_static does not enter tf_samples.json (the live
        # record_tf subscribes to /tf only).
        self.assertEqual(1, len(c.tf.tf_transforms))


class Main(unittest.TestCase):
    def test_usage_error(self):
        self.assertEqual(2, conv.main([]))
        self.assertEqual(2, conv.main(["only-one"]))

    def test_missing_bag_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            missing = str(Path(tmp) / "no-bag")
            self.assertEqual(2, conv.main([missing, tmp]))


if __name__ == "__main__":
    unittest.main()
