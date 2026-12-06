import json
import tempfile
import unittest
from pathlib import Path

from tools.sim_eval.sim_occupancy import (
    FORMAT_VERSION,
    OccupiedError,
    acquire,
    build_record,
    describe,
    is_stale,
    load_record,
    main,
    release,
    update_expected_end,
)

START = "2026-12-06T13:00:00+09:00"
END = "2026-12-06T13:40:00+09:00"
LATER_END = "2026-12-06T14:20:00+09:00"
RELEASED_AT = "2026-12-06T13:35:00+09:00"


def record_path(directory):
    return Path(directory) / "sim-occupancy.json"


def acquire_one(path, run_id="i145-run-20261206"):
    return acquire(path, "diff-drive-robot runner", "plain", run_id,
                   END, started_at=START)


class BuildRecord(unittest.TestCase):
    def test_fields(self):
        record = build_record("holder", "house", None, START, END)
        self.assertEqual({
            "holder": "holder",
            "scenario": "house",
            "run_id": None,
            "started_at": START,
            "expected_end_at": END,
            "state": "occupied",
            "released_at": None,
            "note": None,
        }, record)


class Acquire(unittest.TestCase):
    def test_acquire_creates_document(self):
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            document = acquire_one(path)
            self.assertEqual(FORMAT_VERSION, document["format_version"])
            self.assertEqual("occupied", document["state"])
            self.assertEqual([], document["history"])
            self.assertEqual(document,
                             json.loads(path.read_text(encoding="utf-8")))

    def test_second_acquire_is_refused_and_shows_occupancy(self):
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            acquire_one(path)
            with self.assertRaises(OccupiedError) as caught:
                acquire(path, "other", "house", "x", END,
                        started_at=START)
            self.assertEqual("plain",
                             caught.exception.document["scenario"])
            # The file still holds the first occupancy, untouched.
            self.assertEqual("diff-drive-robot runner",
                             load_record(path)["holder"])

    def test_stale_occupancy_is_still_refused(self):
        # A stale candidate is never taken over automatically.
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            acquire_one(path)
            self.assertTrue(is_stale(load_record(path),
                                     at="2026-12-06T13:40:01+09:00"))
            with self.assertRaises(OccupiedError):
                acquire(path, "other", "house", "x", LATER_END,
                        started_at="2026-12-06T13:41:00+09:00")

    def test_acquire_after_release_moves_released_record_to_history(self):
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            acquire_one(path)
            release(path, released_at=RELEASED_AT)
            document = acquire(path, "diff-drive-robot runner", "house",
                               "i188-run-20261206", LATER_END,
                               started_at="2026-12-06T14:00:00+09:00")
            self.assertEqual("house", document["scenario"])
            self.assertEqual(1, len(document["history"]))
            past = document["history"][0]
            self.assertEqual("released", past["state"])
            self.assertEqual(RELEASED_AT, past["released_at"])
            self.assertNotIn("history", past)
            self.assertNotIn("format_version", past)


class Update(unittest.TestCase):
    def test_update_extends_expected_end(self):
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            acquire_one(path)
            document = update_expected_end(path, LATER_END)
            self.assertEqual(LATER_END, document["expected_end_at"])
            self.assertFalse(is_stale(document,
                                       at="2026-12-06T13:50:00+09:00"))

    def test_update_without_occupancy_is_refused(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError):
                update_expected_end(record_path(directory), LATER_END)


class Release(unittest.TestCase):
    def test_release_keeps_record_with_released_state(self):
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            acquire_one(path)
            document = release(path, released_at=RELEASED_AT)
            self.assertEqual("released", document["state"])
            self.assertEqual(RELEASED_AT, document["released_at"])
            self.assertTrue(path.exists())
            self.assertEqual(document, load_record(path))

    def test_release_with_matching_run_id(self):
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            acquire_one(path)
            document = release(path, released_at=RELEASED_AT,
                               run_id="i145-run-20261206")
            self.assertEqual("released", document["state"])

    def test_release_with_other_run_id_is_refused(self):
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            acquire_one(path)
            with self.assertRaises(ValueError):
                release(path, run_id="someone-elses-run")
            self.assertEqual("occupied", load_record(path)["state"])

    def test_release_records_note(self):
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            acquire_one(path)
            document = release(path, released_at=RELEASED_AT,
                               note="takeover confirmed with the holder")
            self.assertEqual("takeover confirmed with the holder",
                             document["note"])

    def test_release_without_occupancy_is_refused(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError):
                release(record_path(directory))


class LoadAndDescribe(unittest.TestCase):
    def test_missing_file_is_none_and_not_occupied(self):
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            self.assertIsNone(load_record(path))
            shown = describe(None)
            self.assertFalse(shown["occupied"])
            self.assertFalse(shown["stale"])

    def test_describe_flags(self):
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            acquire_one(path)
            shown = describe(load_record(path))
            self.assertTrue(shown["occupied"])
            # Staleness depends on the wall clock; only the shape
            # is asserted here (covered deterministically via
            # is_stale's `at` in the acquire tests).
            self.assertIn("stale", shown)

    def test_unknown_format_version_is_an_error(self):
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            path.write_text(json.dumps({"format_version": 99}),
                            encoding="utf-8")
            with self.assertRaises(ValueError):
                load_record(path)

    def test_corrupt_file_is_an_error_not_free(self):
        with tempfile.TemporaryDirectory() as directory:
            path = record_path(directory)
            path.write_text("not json", encoding="utf-8")
            with self.assertRaises(ValueError):
                load_record(path)
            with self.assertRaises(ValueError):
                acquire_one(path)


class Main(unittest.TestCase):
    def run_main(self, directory, *argv):
        return main(["--file", str(record_path(directory)), *argv])

    def test_acquire_status_release_cycle(self):
        with tempfile.TemporaryDirectory() as directory:
            self.assertEqual(0, self.run_main(
                directory, "acquire", "--holder", "h", "--scenario",
                "plain", "--run-id", "r1", "--expected-end", END))
            self.assertEqual(1, self.run_main(
                directory, "acquire", "--holder", "other",
                "--scenario", "house", "--expected-end", END))
            self.assertEqual(0, self.run_main(directory, "status"))
            self.assertEqual(0, self.run_main(
                directory, "update", "--expected-end", LATER_END))
            self.assertEqual(1, self.run_main(
                directory, "release", "--run-id", "other-run"))
            self.assertEqual(0, self.run_main(
                directory, "release", "--run-id", "r1"))
            self.assertEqual(1, self.run_main(directory, "release"))

    def test_acquire_with_expected_minutes(self):
        with tempfile.TemporaryDirectory() as directory:
            self.assertEqual(0, self.run_main(
                directory, "acquire", "--holder", "h", "--scenario",
                "plain", "--expected-minutes", "30"))
            document = load_record(record_path(directory))
            self.assertEqual("occupied", document["state"])
            self.assertIsNotNone(document["expected_end_at"])

    def test_acquire_requires_an_expected_end(self):
        with tempfile.TemporaryDirectory() as directory:
            self.assertEqual(2, self.run_main(
                directory, "acquire", "--holder", "h",
                "--scenario", "plain"))

    def test_status_without_file_is_zero(self):
        with tempfile.TemporaryDirectory() as directory:
            self.assertEqual(0, self.run_main(directory, "status"))


if __name__ == "__main__":
    unittest.main()
