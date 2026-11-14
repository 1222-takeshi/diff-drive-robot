import io
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stderr

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import check_tf  # noqa: E402
from record_tf import (  # noqa: E402
    SampleRecorder,
    build_payload,
    dump_samples,
    main,
    odom_row,
    tf_row,
)


def tf(sec, nanosec=0, parent="odom", child="base_link"):
    return (parent, child, sec, nanosec)


class TfRow(unittest.TestCase):
    def test_extracts_frame_ids_and_stamp(self):
        self.assertEqual(
            ["odom", "base_link", 1700000000, 120000000],
            tf_row(("odom", "base_link", 1700000000, 120000000)))

    def test_coerces_stamp_fields_to_int(self):
        # The row builder keeps the JSON shape stable: stamp fields are
        # always written as ints.
        self.assertEqual(["odom", "base_link", 3, 4], tf_row(tf(3.0, 4.0)))


class OdomRow(unittest.TestCase):
    def test_extracts_stamp(self):
        self.assertEqual([1700000000, 120000000],
                         odom_row((1700000000, 120000000)))


class BuildPayload(unittest.TestCase):
    def test_keeps_receipt_order_and_all_frames(self):
        # All transforms are recorded, not only odom -> base_link;
        # filtering by frame pair is check_tf's job.
        payload = build_payload(
            [tf(1), tf(9, parent="map", child="odom"), tf(2)],
            [(1, 0), (2, 0)])
        self.assertEqual(
            [["odom", "base_link", 1, 0],
             ["map", "odom", 9, 0],
             ["odom", "base_link", 2, 0]],
            payload["tf"])
        self.assertEqual([[1, 0], [2, 0]], payload["odom"])

    def test_empty_input(self):
        self.assertEqual({"tf": [], "odom": []}, build_payload([], []))

    def test_dump_samples_writes_the_payload_as_json(self):
        with tempfile.NamedTemporaryFile(
                "w", suffix=".json", delete=False) as f:
            path = f.name
        try:
            payload = dump_samples(path, [tf(1)], [(1, 0)])
            with open(path, encoding="utf-8") as f:
                self.assertEqual(payload, json.load(f))
        finally:
            os.unlink(path)


class Recorder(unittest.TestCase):
    def test_starts_empty(self):
        self.assertEqual({"tf": [], "odom": []}, SampleRecorder().payload())

    def test_accumulates_across_messages_in_order(self):
        recorder = SampleRecorder()
        recorder.record_tf([tf(1), tf(2)])
        recorder.record_odom((1, 0))
        recorder.record_tf([tf(3)])
        recorder.record_odom((2, 0))
        recorder.record_odom((3, 0))
        payload = recorder.payload()
        self.assertEqual(
            [["odom", "base_link", 1, 0],
             ["odom", "base_link", 2, 0],
             ["odom", "base_link", 3, 0]],
            payload["tf"])
        self.assertEqual([[1, 0], [2, 0], [3, 0]], payload["odom"])


class RoundTrip(unittest.TestCase):
    """A recording written by record_tf is judged by check_tf as-is."""

    def write_and_load(self, recorder):
        with tempfile.NamedTemporaryFile(
                "w", suffix=".json", delete=False) as f:
            path = f.name
        try:
            recorder.save(path)
            return check_tf.load_samples(path)
        finally:
            os.unlink(path)

    def test_saved_json_matches_check_tf_input_shape(self):
        recorder = SampleRecorder()
        recorder.record_tf([tf(1), tf(2)])
        recorder.record_odom((1, 0))
        recorder.record_odom((2, 0))
        tf_samples, odom_stamps = self.write_and_load(recorder)
        self.assertEqual(
            [check_tf.TfSample("odom", "base_link", check_tf.Stamp(1, 0)),
             check_tf.TfSample("odom", "base_link", check_tf.Stamp(2, 0))],
            tf_samples)
        self.assertEqual(
            [check_tf.Stamp(1, 0), check_tf.Stamp(2, 0)], odom_stamps)

    def test_recorded_run_passes_check_tf(self):
        recorder = SampleRecorder()
        for sec in (1, 2, 3):
            recorder.record_tf([tf(sec)])
            recorder.record_odom((sec, 0))
        tf_samples, odom_stamps = self.write_and_load(recorder)
        result = check_tf.check_tf(tf_samples, odom_stamps)
        self.assertTrue(result.ok, result.reasons)

    def test_recorded_run_with_held_stamp_passes_check_tf(self):
        # While the clock guard holds a stamp, /odom repeats it but the
        # TF is sent only once for it. The recording keeps the repeats,
        # so check_tf sees the run as it happened and passes it.
        recorder = SampleRecorder()
        recorder.record_tf([tf(10)])
        for _ in range(3):
            recorder.record_odom((10, 0))
        recorder.record_tf([tf(11)])
        recorder.record_odom((11, 0))
        tf_samples, odom_stamps = self.write_and_load(recorder)
        result = check_tf.check_tf(tf_samples, odom_stamps)
        self.assertTrue(result.ok, result.reasons)


class Cli(unittest.TestCase):
    def test_usage_error(self):
        err = io.StringIO()
        with redirect_stderr(err):
            code = main([])
        self.assertEqual(2, code)


if __name__ == "__main__":
    unittest.main()
