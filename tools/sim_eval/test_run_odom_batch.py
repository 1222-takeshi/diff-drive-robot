import contextlib
import csv
import io
import json
import tempfile
import unittest
from pathlib import Path

from tools.sim_eval import drive_scenario, eval_odom
from tools.sim_eval import run_odom_batch as rob


def _write_csv(path, offset):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["sec", "nanosec", "x", "y", "yaw"])
        for i in range(30):
            w.writerow([i, 0, min(1.0, max(0, i - 10) * 0.1) + offset, 0, 0])


class FakeRunner:
    """Stands in for ROS: writes fixture CSVs, runs the real eval_odom."""

    def __init__(self, drive_rc=None):
        self.drive_rc = drive_rc or {}  # trial index (1-based) -> rc
        self.calls = []
        self.drives = 0
        self.slept = []
        self.argvs = []

    def start(self, argv):
        self.calls.append(argv[2].rsplit(".", 1)[-1])
        self.argvs.append(argv)
        return argv[-1]

    def stop(self, path):
        self.calls.append("stop")
        _write_csv(path, 0.01 if path.endswith("odom.csv") else 0.0)

    def run(self, argv):
        if argv[0] in ("true", "false"):  # a --reset-cmd, run as given
            return 0 if argv[0] == "true" else 1
        name = argv[2].rsplit(".", 1)[-1]
        self.calls.append(name)
        self.argvs.append(argv)
        if name == "drive_scenario":
            self.drives += 1
            return self.drive_rc.get(self.drives, 0)
        if name == "eval_odom":
            with contextlib.redirect_stdout(io.StringIO()):
                return eval_odom.main(argv[3:])
        return 0

    def sleep(self, seconds):
        self.slept.append(seconds)


class RunTrial(unittest.TestCase):
    def test_trial_sequence_and_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            runner = FakeRunner()
            status = rob.run_trial(runner, tmp, "S03", "cw", "same", 0.15,
                                   1.5, reset_cmd="true")
            self.assertEqual("evaluated", status)
            self.assertEqual(["record_odom", "record_truth",
                              "drive_scenario", "stop", "stop",
                              "eval_odom"], runner.calls)
            self.assertEqual([1.5, 1.5], runner.slept)
            self.assertEqual("S03\n", (Path(tmp) / "scenario.txt").read_text())
            result = json.loads((Path(tmp) / "odom_result.json").read_text())
            self.assertIsNone(result["overall_pass"])

    def test_drive_argv_is_accepted_by_drive_scenario(self):
        for scenario in ("S01", "S03"):
            with tempfile.TemporaryDirectory() as tmp:
                runner = FakeRunner()
                rob.run_trial(runner, tmp, scenario, "cw", "same", 0.15, 0)
                drive = [a for a in runner.argvs
                         if a[2].endswith("drive_scenario")][0]
                parsed = drive_scenario._parse_argv(drive[3:])
                self.assertEqual(
                    (str(Path(tmp) / "scenario_record.json"), scenario, "cw",
                     "same" if scenario == "S03" else "return", 0.15), parsed)

    def test_both_recorders_stop_even_if_one_stop_fails(self):
        class Broken(FakeRunner):
            def stop(self, path):
                super().stop(path)
                if path.endswith("odom.csv"):
                    raise RuntimeError("stop failed")

        with tempfile.TemporaryDirectory() as tmp:
            runner = Broken()
            with self.assertRaises(RuntimeError):
                rob.run_trial(runner, tmp, "S01", "ccw", "return", 0.15, 0)
            self.assertEqual(2, runner.calls.count("stop"))

    def test_reset_failure_runs_nothing_else(self):
        with tempfile.TemporaryDirectory() as tmp:
            runner = FakeRunner()
            self.assertEqual("reset_failed", rob.run_trial(
                runner, tmp, "S01", "ccw", "return", 0.15, 0, "false"))
            self.assertEqual([], runner.calls)

    def test_drive_failure_is_not_evaluated(self):
        with tempfile.TemporaryDirectory() as tmp:
            runner = FakeRunner({1: 1})
            self.assertEqual("drive_failed", rob.run_trial(
                runner, tmp, "S01", "ccw", "return", 0.15, 0))
            self.assertNotIn("eval_odom", runner.calls)
            self.assertFalse((Path(tmp) / "scenario.txt").exists())


class Batch(unittest.TestCase):
    def test_batch_and_aggregate_stay_unjudged(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                rc = rob.main(["--out-root", tmp, "--trials", "2",
                               "--rest-sec", "0"], runner=FakeRunner())
            self.assertEqual(0, rc)
            tables = json.loads((Path(tmp) / rob.TABLES_NAME).read_text())
            self.assertEqual(8, len(tables["runs"]))
            self.assertEqual(
                ["S01", "S01", "S02", "S02", "S03", "S03", "S04", "S04"],
                [r["scenario"] for r in tables["runs"]])
            total = tables["counts"]["total"]
            self.assertEqual((8, 0, 0, 8), (total["runs"], total["pass"],
                                            total["fail"], total["unjudged"]))
            self.assertIn("| s01-t01 | S01 |", out.getvalue())

    def test_failed_trial_is_listed_but_not_aggregated(self):
        with tempfile.TemporaryDirectory() as tmp:
            with contextlib.redirect_stdout(io.StringIO()):
                rc = rob.main(["--out-root", tmp, "--scenarios", "S01",
                               "--trials", "2", "--rest-sec", "0"],
                              runner=FakeRunner({2: 1}))
            self.assertEqual(1, rc)
            tables = json.loads((Path(tmp) / rob.TABLES_NAME).read_text())
            self.assertEqual(["s01-t01"], [r["run_id"] for r in tables["runs"]])

    def test_existing_trial_directory_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "s01-t01").mkdir()
            runner = FakeRunner()
            self.assertEqual(2, rob.main(
                ["--out-root", tmp, "--scenarios", "S01", "--trials", "1"],
                runner=runner))
            self.assertEqual([], runner.calls)

    def test_repeated_scenario_is_run_once(self):
        with tempfile.TemporaryDirectory() as tmp:
            runner = FakeRunner()
            with contextlib.redirect_stdout(io.StringIO()):
                rc = rob.main(["--out-root", tmp, "--scenarios", "S01", "S01",
                               "--trials", "1", "--rest-sec", "0"],
                              runner=runner)
            self.assertEqual(0, rc)
            self.assertEqual(1, runner.drives)

    def test_ledger_keeps_every_planned_trial(self):
        with tempfile.TemporaryDirectory() as tmp:
            with contextlib.redirect_stdout(io.StringIO()):
                rc = rob.main(["--out-root", tmp, "--scenarios", "S01",
                               "--trials", "3", "--rest-sec", "0"],
                              runner=FakeRunner({2: 1}))
            self.assertEqual(1, rc)
            ledger = json.loads((Path(tmp) / rob.RESULTS_NAME).read_text())
            self.assertEqual(
                ["evaluated", "drive_failed", "evaluated"],
                [t["status"] for t in ledger["trials"]])

    def test_raising_trial_is_aborted_and_earlier_trials_aggregate(self):
        class StuckStop(FakeRunner):
            def stop(self, path):
                super().stop(path)
                if self.drives == 2 and path.endswith("truth.csv"):
                    raise RuntimeError("recorder did not exit")

        with tempfile.TemporaryDirectory() as tmp:
            runner = StuckStop()
            with contextlib.redirect_stdout(io.StringIO()):
                rc = rob.main(["--out-root", tmp, "--scenarios", "S01",
                               "S02", "--trials", "2", "--rest-sec", "0"],
                              runner=runner)
            self.assertEqual(1, rc)
            self.assertEqual(2, runner.drives)
            trials = json.loads(
                (Path(tmp) / rob.RESULTS_NAME).read_text())["trials"]
            self.assertEqual(["evaluated", "aborted", "not_run", "not_run"],
                             [t["status"] for t in trials])
            self.assertIn("recorder did not exit", trials[1]["error"])
            tables = json.loads((Path(tmp) / rob.TABLES_NAME).read_text())
            self.assertEqual(["s01-t01"], [r["run_id"] for r in tables["runs"]])
            total = tables["counts"]["total"]
            self.assertEqual((0, 0, 1), (total["pass"], total["fail"],
                                         total["unjudged"]))

    def test_interrupt_is_not_swallowed(self):
        class CtrlC(FakeRunner):
            def run(self, argv):
                if argv[0] not in ("true", "false") \
                        and argv[2].endswith("drive_scenario"):
                    raise KeyboardInterrupt
                return super().run(argv)

        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(KeyboardInterrupt):
                rob.main(["--out-root", tmp, "--scenarios", "S01",
                          "--trials", "1", "--rest-sec", "0"],
                         runner=CtrlC())

    def test_existing_batch_output_is_refused(self):
        for name in (rob.RESULTS_NAME, rob.TABLES_NAME):
            with tempfile.TemporaryDirectory() as tmp:
                (Path(tmp) / name).write_text("{}")
                runner = FakeRunner()
                self.assertEqual(2, rob.main(
                    ["--out-root", tmp, "--scenarios", "S01",
                     "--trials", "1"], runner=runner))
                self.assertEqual([], runner.calls)
                self.assertEqual("{}", (Path(tmp) / name).read_text())

    def test_dry_run_runs_nothing(self):
        with tempfile.TemporaryDirectory() as tmp:
            runner = FakeRunner()
            with contextlib.redirect_stdout(io.StringIO()) as out:
                rc = rob.main(["--out-root", tmp, "--dry-run", "--trials",
                               "1"], runner=runner)
            self.assertEqual(0, rc)
            self.assertEqual([], runner.calls)
            self.assertEqual(4, len(out.getvalue().splitlines()))
            self.assertEqual([], list(Path(tmp).iterdir()))


if __name__ == "__main__":
    unittest.main()
