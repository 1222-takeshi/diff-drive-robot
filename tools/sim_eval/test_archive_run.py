import json
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from tools.sim_eval import archive_run
from tools.sim_eval.archive_run import ArchiveError

RUN_ID = "i145-run-20261206"
ARRIVAL = json.dumps(
    {"overall": {"ok": True, "invalid": 0},
     "setup": {"scenario": "plain"}})


class FakeRunner:
    """Emulates `docker cp container:/tmp/<run_id>/. <dest>`.

    `files` maps names to file contents; a value of None creates a
    directory of that name instead. With a nonzero returncode the
    copy fails and nothing is created.
    """

    def __init__(self, files=None, returncode=0, stderr=""):
        self.files = files or {}
        self.returncode = returncode
        self.stderr = stderr
        self.calls = []

    def run(self, argv):
        self.calls.append(argv)
        if self.returncode != 0:
            return subprocess.CompletedProcess(
                argv, self.returncode, "", self.stderr)
        dest = Path(argv[-1])
        for name, content in self.files.items():
            path = dest / name
            if content is None:
                path.mkdir(parents=True, exist_ok=True)
            else:
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(content, encoding="utf-8")
        return subprocess.CompletedProcess(argv, 0, "", "")


def make_root(directory):
    root = Path(directory) / "ddr-wt"
    root.mkdir()
    return root


class ArchiveRun(unittest.TestCase):
    def test_archives_records_and_summary(self):
        with tempfile.TemporaryDirectory() as directory:
            root = make_root(directory)
            runner = FakeRunner(files={"arrival_result.json": ARRIVAL,
                                       "notes.txt": "run notes"})
            record = archive_run.archive_run(
                RUN_ID, archive_root=root, runner=runner)
            dest = root / RUN_ID
            self.assertEqual(str(dest), record["destination"])
            self.assertEqual(1, record["summary_entries"])
            self.assertEqual(3, record["files"])
            self.assertEqual(ARRIVAL, (dest / "arrival_result.json")
                             .read_text(encoding="utf-8"))
            self.assertEqual("run notes", (dest / "notes.txt")
                             .read_text(encoding="utf-8"))
            summary = json.loads((dest / "result_summary.json")
                                 .read_text(encoding="utf-8"))
            self.assertEqual(1, len(summary["entries"]))
            entry = summary["entries"][0]
            self.assertEqual("arrival", entry["evaluation"]["kind"])
            self.assertEqual("pass", entry["verdict"]["status"])
            # The summary is generated on the staging copy, but its
            # run block must record the final archive destination.
            self.assertEqual(str(dest), entry["run"]["path"])
            # The staging directory is renamed into place, not left.
            self.assertEqual([dest], list(root.iterdir()))
            argv = runner.calls[0]
            self.assertEqual(["docker", "cp"], argv[:2])
            self.assertEqual(
                f"rus-ros-jazzy:/tmp/{RUN_ID}/.", argv[2])

    def test_summary_never_mentions_the_staging_path(self):
        run_id = "a.b_c-1"
        with tempfile.TemporaryDirectory() as directory:
            root = make_root(directory)
            runner = FakeRunner(files={"arrival_result.json": ARRIVAL})
            archive_run.archive_run(
                run_id, archive_root=root, runner=runner)
            dest = root / run_id
            text = (dest / "result_summary.json").read_text(
                encoding="utf-8")
            self.assertNotIn("archive-partial", text)
            summary = json.loads(text)
            self.assertEqual(1, len(summary["entries"]))
            run = summary["entries"][0]["run"]
            self.assertEqual(str(dest), run["path"])
            self.assertEqual(run_id, run["run_id"])

    def test_invalid_run_ids_have_no_side_effects(self):
        for run_id in ("abc\n", "../escape", "a/b", "/tmp/abc", "",
                       "a..b", ".abc", 7, None, ["abc"], 0, False):
            with self.subTest(run_id=run_id), \
                    tempfile.TemporaryDirectory() as directory:
                root = make_root(directory)
                staging = root / ".abc\n.archive-partial"
                staging.mkdir()
                # The old code would replace staging for the newline ID
                # and archive beside the outside marker for "../escape".
                markers = (staging / "marker.txt", root / "marker.txt",
                           root.parent / "marker.txt")
                for marker in markers:
                    marker.write_text("keep", encoding="utf-8")
                before = set(root.parent.rglob("*"))
                # Prevent a regression from publishing to an absolute path.
                runner = FakeRunner(files={"arrival_result.json": ARRIVAL},
                                    returncode=int(run_id == "/tmp/abc"))
                with self.assertRaisesRegex(
                        ArchiveError, "^run_id: invalid run identifier"):
                    archive_run.archive_run(
                        run_id, archive_root=root, runner=runner)
                self.assertEqual([], runner.calls)
                self.assertEqual(before, set(root.parent.rglob("*")))
                for marker in markers:
                    self.assertEqual("keep", marker.read_text(
                        encoding="utf-8"))

    def test_refuses_existing_destination(self):
        with tempfile.TemporaryDirectory() as directory:
            root = make_root(directory)
            dest = root / RUN_ID
            dest.mkdir()
            (dest / "marker.txt").write_text("earlier archive")
            runner = FakeRunner(files={"arrival_result.json": ARRIVAL})
            with self.assertRaises(ArchiveError):
                archive_run.archive_run(
                    RUN_ID, archive_root=root, runner=runner)
            self.assertEqual("earlier archive", (dest / "marker.txt")
                             .read_text(encoding="utf-8"))
            self.assertEqual([], runner.calls)

    def test_copy_failure_leaves_nothing(self):
        with tempfile.TemporaryDirectory() as directory:
            root = make_root(directory)
            runner = FakeRunner(returncode=1, stderr="no such directory")
            with self.assertRaises(ArchiveError) as caught:
                archive_run.archive_run(
                    RUN_ID, archive_root=root, runner=runner)
            self.assertIn("no such directory", str(caught.exception))
            self.assertEqual([], list(root.iterdir()))

    def test_empty_copy_is_an_error(self):
        with tempfile.TemporaryDirectory() as directory:
            root = make_root(directory)
            runner = FakeRunner(files={})
            with self.assertRaises(ArchiveError):
                archive_run.archive_run(
                    RUN_ID, archive_root=root, runner=runner)
            self.assertEqual([], list(root.iterdir()))

    def test_summary_failure_leaves_nothing(self):
        with tempfile.TemporaryDirectory() as directory:
            root = make_root(directory)
            # A directory named result_summary.json blocks the
            # summary write, so the summary cannot be generated.
            runner = FakeRunner(files={"arrival_result.json": ARRIVAL,
                                       "result_summary.json": None})
            with self.assertRaises(ArchiveError):
                archive_run.archive_run(
                    RUN_ID, archive_root=root, runner=runner)
            self.assertEqual([], list(root.iterdir()))

    def test_stale_staging_is_replaced(self):
        with tempfile.TemporaryDirectory() as directory:
            root = make_root(directory)
            staging = root / f".{RUN_ID}.archive-partial"
            staging.mkdir()
            (staging / "junk.txt").write_text("stale partial")
            runner = FakeRunner(files={"arrival_result.json": ARRIVAL})
            archive_run.archive_run(
                RUN_ID, archive_root=root, runner=runner)
            dest = root / RUN_ID
            self.assertFalse((dest / "junk.txt").exists())
            self.assertTrue((dest / "result_summary.json").is_file())
            self.assertEqual([dest], list(root.iterdir()))


class Main(unittest.TestCase):
    def test_main_refuses_invalid_run_id(self):
        with tempfile.TemporaryDirectory() as directory:
            runner = FakeRunner(files={"arrival_result.json": ARRIVAL})
            with mock.patch.object(archive_run, "SubprocessRunner",
                                   return_value=runner):
                self.assertEqual(2, archive_run.main(
                    ["abc\n", "--archive-root", directory]))
            self.assertEqual([], runner.calls)
            self.assertEqual([], list(Path(directory).iterdir()))

    def test_main_success(self):
        record = {"run_id": RUN_ID, "summary_entries": 1}
        with mock.patch.object(archive_run, "archive_run",
                               return_value=record):
            self.assertEqual(0, archive_run.main([RUN_ID]))

    def test_main_failure(self):
        with mock.patch.object(archive_run, "archive_run",
                               side_effect=ArchiveError("already archived")):
            self.assertEqual(2, archive_run.main([RUN_ID]))


if __name__ == "__main__":
    unittest.main()
