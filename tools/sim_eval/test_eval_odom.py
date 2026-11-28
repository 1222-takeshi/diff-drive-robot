import contextlib
import io
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from eval_odom import (  # noqa: E402
    compute_anchor_offset, evaluate, load_odom_csv, load_truth_csv, main,
    match_samples, parse_interval, rtf_exclusion_intervals, unwrap_angles,
    wrap_angle)


def odom_series(duration=10.0, step=0.1, pose=(0.0, 0.0, 0.0)):
    """A stationary odom series: (t, x, y, yaw) rows."""
    return [(i * step, pose[0], pose[1], pose[2])
            for i in range(int(duration / step) + 1)]


class WrapAndUnwrap(unittest.TestCase):
    def test_wrap(self):
        self.assertEqual(math.pi, wrap_angle(-math.pi))
        self.assertAlmostEqual(0.2, wrap_angle(0.2))
        self.assertAlmostEqual(-0.2, wrap_angle(2 * math.pi - 0.2))

    def test_unwrap_crossing_pi(self):
        yaws = [3.10, 3.13, -3.13, -3.10]
        unwrapped = unwrap_angles(yaws)
        self.assertAlmostEqual(3.10, unwrapped[0])
        self.assertAlmostEqual(3.13, unwrapped[1])
        self.assertAlmostEqual(2 * math.pi - 3.13, unwrapped[2])
        self.assertAlmostEqual(2 * math.pi - 3.10, unwrapped[3])

    def test_unwrap_keeps_smooth_series(self):
        yaws = [0.0, 0.1, 0.2, 0.3]
        self.assertEqual(yaws, unwrap_angles(yaws))


class Loaders(unittest.TestCase):
    def write_csv(self, directory, name, text):
        path = os.path.join(directory, name)
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)
        return path

    def test_load_odom_sorts_and_converts_stamps(self):
        with tempfile.TemporaryDirectory() as directory:
            path = self.write_csv(
                directory, "odom.csv",
                "sec,nanosec,x,y,yaw\n"
                "2,0,3.0,4.0,0.5\n"
                "1,500000000,1.0,2.0,0.25\n")
            series = load_odom_csv(path)
        self.assertEqual([(1.5, 1.0, 2.0, 0.25), (2.0, 3.0, 4.0, 0.5)],
                         series)

    def test_load_odom_rejects_bad_header(self):
        with tempfile.TemporaryDirectory() as directory:
            path = self.write_csv(directory, "odom.csv", "a,b,c\n1,2,3\n")
            with self.assertRaises(ValueError):
                load_odom_csv(path)

    def test_load_truth_record_format_has_no_mono(self):
        with tempfile.TemporaryDirectory() as directory:
            path = self.write_csv(
                directory, "truth.csv",
                "sec,nanosec,x,y,yaw\n"
                "1,0,1.0,2.0,0.5\n")
            series, mono = load_truth_csv(path)
        self.assertEqual([(1.0, 1.0, 2.0, 0.5)], series)
        self.assertIsNone(mono)

    def test_load_truth_mock_format_uses_t_virt(self):
        with tempfile.TemporaryDirectory() as directory:
            path = self.write_csv(
                directory, "truth.csv",
                "t_mono,t_virt,x,y,yaw_unwrapped,omega_l,omega_r,"
                "rampL,rampR\n"
                "100.02,0.02,1.0,2.0,3.5,0.0,0.0,0.0,0.0\n"
                "100.00,0.00,0.5,1.5,3.4,0.0,0.0,0.0,0.0\n")
            series, mono = load_truth_csv(path)
        self.assertEqual([(0.0, 0.5, 1.5, 3.4), (0.02, 1.0, 2.0, 3.5)],
                         series)
        self.assertEqual([(0.0, 100.0), (0.02, 100.02)], mono)

    def test_load_truth_rejects_unknown_header(self):
        with tempfile.TemporaryDirectory() as directory:
            path = self.write_csv(directory, "truth.csv", "a,b,c\n1,2,3\n")
            with self.assertRaises(ValueError):
                load_truth_csv(path)


class Matching(unittest.TestCase):
    def test_matches_nearest_within_tolerance(self):
        odom = [(1.02, 0.0, 0.0, 0.0), (2.00, 0.0, 0.0, 0.0)]
        truth = [(0.98, 1.0, 0.0, 0.0), (1.03, 2.0, 0.0, 0.0),
                 (3.00, 3.0, 0.0, 0.0)]
        matched = match_samples(odom, truth, tolerance=0.05)
        self.assertEqual(1, len(matched))
        t, odom_pose, truth_pose = matched[0]
        self.assertEqual(1.02, t)
        self.assertEqual((2.0, 0.0, 0.0), truth_pose)

    def test_no_match_beyond_tolerance(self):
        odom = [(1.0, 0.0, 0.0, 0.0)]
        truth = [(1.2, 0.0, 0.0, 0.0)]
        self.assertEqual([], match_samples(odom, truth, tolerance=0.05))


class Anchor(unittest.TestCase):
    def test_recovers_constant_offset(self):
        truth = odom_series(duration=5.0)
        odom = [(t, x + 0.3, y - 0.2, yaw + 0.1)
                for (t, x, y, yaw) in truth]
        matched = match_samples(odom, truth, tolerance=0.05)
        dx, dy, dyaw, count = compute_anchor_offset(matched, 0.0, 1.0)
        self.assertAlmostEqual(0.3, dx)
        self.assertAlmostEqual(-0.2, dy)
        self.assertAlmostEqual(0.1, dyaw)
        self.assertEqual(11, count)

    def test_empty_window_raises(self):
        matched = match_samples(odom_series(duration=5.0),
                                odom_series(duration=5.0), tolerance=0.05)
        with self.assertRaises(ValueError):
            compute_anchor_offset(matched, 100.0, 101.0)


class RtfExclusions(unittest.TestCase):
    def mono_pairs(self):
        pairs = []
        for i in range(501):
            virt = i * 0.02
            if virt < 5.0:
                mono = virt
            elif virt < 8.0:
                mono = 5.0 + (virt - 5.0) * 2.0
            else:
                mono = 11.0 + (virt - 8.0)
            pairs.append((virt, mono))
        return pairs

    def test_flags_the_slow_stretch(self):
        intervals = rtf_exclusion_intervals(self.mono_pairs(), 0.1)
        self.assertEqual([(5.0, 8.0)], intervals)

    def test_steady_rtf_flags_nothing(self):
        pairs = [(i * 0.02, 100.0 + i * 0.02) for i in range(501)]
        self.assertEqual([], rtf_exclusion_intervals(pairs, 0.1))

    def test_parse_interval(self):
        self.assertEqual((1.5, 2.5), parse_interval("1.5:2.5"))
        with self.assertRaises(ValueError):
            parse_interval("2.5:1.5")
        with self.assertRaises(ValueError):
            parse_interval("abc")


class Evaluate(unittest.TestCase):
    def test_pure_offset_gives_zero_errors(self):
        truth = odom_series(duration=5.0)
        odom = [(t, x + 0.3, y - 0.2, yaw + 0.1)
                for (t, x, y, yaw) in truth]
        result = evaluate(odom, truth)
        self.assertAlmostEqual(0.0, result["errors"]["pos_max"])
        self.assertAlmostEqual(0.0, result["errors"]["yaw_max"])
        self.assertEqual({}, result["checks"])
        self.assertIsNone(result["overall_pass"])

    def test_drift_grows_the_final_error(self):
        truth = odom_series(duration=10.0)
        odom = [(t, x + 0.01 * t, y, yaw) for (t, x, y, yaw) in truth]
        result = evaluate(odom, truth)
        # The anchor window [0, 1] absorbs the mean drift over that
        # window (0.005 m), so the final error is 0.10 - 0.005.
        self.assertAlmostEqual(0.095, result["errors"]["final_pos"],
                               places=6)
        self.assertAlmostEqual(0.095, result["errors"]["pos_max"],
                               places=6)

    def test_yaw_wrap_does_not_spike_the_error(self):
        times = [i * 0.1 for i in range(41)]
        truth = [(t, 0.0, 0.0, wrap_angle(3.0 + 0.05 * t)) for t in times]
        odom = [(t, 0.0, 0.0, wrap_angle(yaw + 0.05))
                for (t, _x, _y, yaw) in truth]
        result = evaluate(odom, truth)
        self.assertAlmostEqual(0.0, result["errors"]["yaw_max"], places=6)

    def test_thresholds_produce_checks(self):
        truth = odom_series(duration=10.0)
        odom = [(t, x + 0.01 * t, y, yaw) for (t, x, y, yaw) in truth]
        failing = evaluate(odom, truth, thresholds={"max_pos_error": 0.05})
        self.assertFalse(failing["checks"]["max_pos_error"]["pass"])
        self.assertFalse(failing["overall_pass"])
        passing = evaluate(odom, truth, thresholds={"max_pos_error": 0.20})
        self.assertTrue(passing["checks"]["max_pos_error"]["pass"])
        self.assertTrue(passing["overall_pass"])

    def test_excluded_interval_is_not_aggregated(self):
        truth = odom_series(duration=10.0)
        odom = [(t, x + (1.0 if 4.0 <= t <= 6.0 else 0.0), y, yaw)
                for (t, x, y, yaw) in truth]
        result = evaluate(odom, truth, exclude_intervals=[(4.0, 6.0)])
        self.assertAlmostEqual(0.0, result["errors"]["pos_max"])
        self.assertEqual(21, result["counts"]["excluded"])
        self.assertEqual(
            21, result["exclusions"]["excluded_samples"])

    def test_no_matches_raise(self):
        with self.assertRaises(ValueError):
            evaluate(odom_series(duration=1.0),
                     [(100.0, 0.0, 0.0, 0.0)])


class Main(unittest.TestCase):
    def write_inputs(self, directory):
        odom_path = os.path.join(directory, "odom.csv")
        truth_path = os.path.join(directory, "truth.csv")
        with open(odom_path, "w", encoding="utf-8") as f:
            f.write("sec,nanosec,x,y,yaw\n")
            for i in range(101):
                f.write(f"{i // 10},{(i % 10) * 100000000},"
                        f"{0.001 * i},0.0,0.0\n")
        with open(truth_path, "w", encoding="utf-8") as f:
            f.write("sec,nanosec,x,y,yaw\n")
            for i in range(101):
                f.write(f"{i // 10},{(i % 10) * 100000000},0.0,0.0,0.0\n")
        return odom_path, truth_path

    def run_main(self, argv):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = main(argv)
        return code, out.getvalue()

    def test_aggregation_only_exits_zero(self):
        with tempfile.TemporaryDirectory() as directory:
            odom_path, truth_path = self.write_inputs(directory)
            code, text = self.run_main(
                ["--odom", odom_path, "--truth", truth_path])
        self.assertEqual(0, code)
        self.assertIn("NOT JUDGED", text)

    def test_failing_threshold_exits_one(self):
        with tempfile.TemporaryDirectory() as directory:
            odom_path, truth_path = self.write_inputs(directory)
            code, text = self.run_main(
                ["--odom", odom_path, "--truth", truth_path,
                 "--max-pos-error", "0.01"])
        self.assertEqual(1, code)
        self.assertIn("OVERALL: FAIL", text)

    def test_missing_file_exits_two(self):
        code, _text = self.run_main(
            ["--odom", "/nonexistent/odom.csv",
             "--truth", "/nonexistent/truth.csv"])
        self.assertEqual(2, code)

    def test_rtf_tolerance_needs_mono_pairs(self):
        with tempfile.TemporaryDirectory() as directory:
            odom_path, truth_path = self.write_inputs(directory)
            code, _text = self.run_main(
                ["--odom", odom_path, "--truth", truth_path,
                 "--rtf-tolerance", "0.1"])
        self.assertEqual(2, code)


if __name__ == "__main__":
    unittest.main()
