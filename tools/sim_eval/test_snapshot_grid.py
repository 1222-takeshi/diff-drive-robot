import tempfile
import unittest
from pathlib import Path
from unittest import mock

from tools.sim_eval.snapshot_grid import main, snapshot_grid

PGM = "synthetic_grid.pgm"
YAML = "synthetic_grid.yaml"


def make_grid_dir(directory, files=(PGM, YAML)):
    grid_dir = Path(directory) / "synthetic_grid"
    grid_dir.mkdir()
    for name in files:
        (grid_dir / name).write_bytes(b"content of " + name.encode())
    return grid_dir


def make_run_dir(directory):
    run_dir = Path(directory) / "i145-run-20261206"
    run_dir.mkdir()
    return run_dir


class SnapshotGrid(unittest.TestCase):
    def test_copies_pgm_and_yaml(self):
        with tempfile.TemporaryDirectory() as directory:
            grid_dir = make_grid_dir(directory)
            run_dir = make_run_dir(directory)
            copied = snapshot_grid(grid_dir, run_dir)
            self.assertEqual([PGM, YAML], copied)
            for name in copied:
                self.assertEqual(b"content of " + name.encode(),
                                 (run_dir / name).read_bytes())

    def test_copies_only_what_exists(self):
        with tempfile.TemporaryDirectory() as directory:
            grid_dir = make_grid_dir(directory, files=(PGM,))
            run_dir = make_run_dir(directory)
            copied = snapshot_grid(grid_dir, run_dir)
            self.assertEqual([PGM], copied)
            self.assertFalse((run_dir / YAML).exists())

    def test_no_files_is_not_an_error(self):
        with tempfile.TemporaryDirectory() as directory:
            grid_dir = make_grid_dir(directory, files=())
            run_dir = make_run_dir(directory)
            self.assertEqual([], snapshot_grid(grid_dir, run_dir))
            self.assertEqual([], list(run_dir.iterdir()))

    def test_custom_map_name(self):
        with tempfile.TemporaryDirectory() as directory:
            grid_dir = make_grid_dir(directory,
                                     files=("other.pgm", "other.yaml"))
            run_dir = make_run_dir(directory)
            copied = snapshot_grid(grid_dir, run_dir, map_name="other")
            self.assertEqual(["other.pgm", "other.yaml"], copied)


class Main(unittest.TestCase):
    def test_main_copies_and_returns_zero(self):
        with tempfile.TemporaryDirectory() as directory:
            grid_dir = make_grid_dir(directory)
            run_dir = make_run_dir(directory)
            rc = main([str(run_dir), "--grid-dir", str(grid_dir)])
            self.assertEqual(0, rc)
            self.assertTrue((run_dir / PGM).is_file())
            self.assertTrue((run_dir / YAML).is_file())

    def test_main_missing_grid_dir_returns_zero(self):
        with tempfile.TemporaryDirectory() as directory:
            run_dir = make_run_dir(directory)
            rc = main([str(run_dir), "--grid-dir",
                       str(Path(directory) / "no-such-dir")])
            self.assertEqual(0, rc)
            self.assertEqual([], list(run_dir.iterdir()))

    def test_main_copy_failure_returns_two(self):
        with tempfile.TemporaryDirectory() as directory:
            grid_dir = make_grid_dir(directory)
            run_dir = make_run_dir(directory)
            with mock.patch("tools.sim_eval.snapshot_grid.shutil.copyfile",
                            side_effect=OSError("disk full")):
                rc = main([str(run_dir), "--grid-dir", str(grid_dir)])
            self.assertEqual(2, rc)


if __name__ == "__main__":
    unittest.main()
