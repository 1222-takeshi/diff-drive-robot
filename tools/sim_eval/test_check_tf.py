import io
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from check_tf import Stamp, TfSample, check_tf, main  # noqa: E402


def tf(stamp, parent="odom", child="base_link"):
    return TfSample(parent, child, stamp)


def stamps(*secs):
    return [Stamp(sec, 0) for sec in secs]


class CheckTf(unittest.TestCase):
    """AC-B-5: odom -> base_link TF carries the /odom stamp, exactly once."""

    def test_pass_when_stamps_match(self):
        odom = stamps(1, 2, 3)
        result = check_tf([tf(s) for s in odom], odom)
        self.assertTrue(result.ok, result.reasons)
        self.assertEqual([], result.reasons)

    def test_other_frames_are_ignored(self):
        odom = stamps(1, 2)
        samples = [tf(odom[0]), tf(Stamp(9, 0), "map", "odom"), tf(odom[1])]
        self.assertTrue(check_tf(samples, odom).ok)

    def test_fail_when_no_tf(self):
        result = check_tf([], stamps(1))
        self.assertFalse(result.ok)
        self.assertIn("no TF samples", result.reasons[0])

    def test_fail_when_only_other_frames(self):
        result = check_tf([tf(Stamp(1, 0), "map", "odom")], stamps(1))
        self.assertFalse(result.ok)
        self.assertIn("no TF samples", result.reasons[0])

    def test_fail_on_stamp_mismatch(self):
        odom = stamps(1, 2, 3)
        samples = [tf(odom[0]), tf(Stamp(2, 500)), tf(odom[2])]
        result = check_tf(samples, odom)
        self.assertFalse(result.ok)
        self.assertTrue(any("mismatch" in r for r in result.reasons))

    def test_fail_on_missing_tf_sample(self):
        odom = stamps(1, 2, 3)
        result = check_tf([tf(odom[0]), tf(odom[2])], odom)
        self.assertFalse(result.ok)
        self.assertTrue(any("count" in r for r in result.reasons))

    def test_pass_when_odom_repeats_a_held_stamp(self):
        # While the clock guard holds a stamp, /odom repeats it but the
        # TF is sent only once for it (see the #97 regression).
        odom = [Stamp(10, 0), Stamp(10, 0), Stamp(10, 0), Stamp(11, 0)]
        samples = [tf(Stamp(10, 0)), tf(Stamp(11, 0))]
        result = check_tf(samples, odom)
        self.assertTrue(result.ok, result.reasons)
        self.assertEqual([], result.reasons)

    def test_fail_on_duplicate_stamp(self):
        odom = stamps(1, 2, 3)
        samples = [tf(odom[0]), tf(odom[1]), tf(odom[1]), tf(odom[2])]
        result = check_tf(samples, odom)
        self.assertFalse(result.ok)
        self.assertTrue(any("duplicate" in r for r in result.reasons))


class Cli(unittest.TestCase):
    def run_cli(self, payload):
        with tempfile.NamedTemporaryFile(
                "w", suffix=".json", delete=False) as f:
            json.dump(payload, f)
            path = f.name
        try:
            out = io.StringIO()
            with redirect_stdout(out):
                code = main([path])
            return code, out.getvalue()
        finally:
            os.unlink(path)

    def test_cli_pass(self):
        code, out = self.run_cli({
            "tf": [["odom", "base_link", 1, 0], ["odom", "base_link", 2, 0]],
            "odom": [[1, 0], [2, 0]],
        })
        self.assertEqual(0, code)
        self.assertIn("PASS", out)

    def test_cli_pass_when_odom_repeats_a_held_stamp(self):
        code, out = self.run_cli({
            "tf": [["odom", "base_link", 10, 0],
                   ["odom", "base_link", 11, 0]],
            "odom": [[10, 0], [10, 0], [10, 0], [11, 0]],
        })
        self.assertEqual(0, code)
        self.assertIn("PASS", out)

    def test_cli_fail(self):
        code, out = self.run_cli({
            "tf": [["odom", "base_link", 1, 0]],
            "odom": [[1, 0], [2, 0]],
        })
        self.assertEqual(1, code)
        self.assertIn("FAIL", out)

    def test_cli_usage_error(self):
        err = io.StringIO()
        with redirect_stderr(err):
            code = main([])
        self.assertEqual(2, code)


if __name__ == "__main__":
    unittest.main()
