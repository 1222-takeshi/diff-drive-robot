"""Arrival odom recording and coverage (#368, #376): wiring, invariance.

Both are observation only. These tests pin where run_arrival.sh
starts and stops the existing record_odom tool, that its stop
path and the coverage file written after cleanup can never
change the phase result, the CSV shape, and that the result
summary converter ignores both files. They do not show live
coverage (discovery, drops, the last trial's tail); no sim run
is made here.
"""

import csv
import json
import os
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import convert_result_summary  # noqa: E402
import record_inventory  # noqa: E402
from record_odom import SampleRecorder  # noqa: E402

HERE = Path(__file__).resolve().parent
SCRIPT = (HERE / "run_arrival.sh").read_text(encoding="utf-8")
RECORDER = ("python3 -m tools.sim_eval.record_odom "
            "$RUN/arrival_odom.csv > $RUN/record_odom_arrival.log")


def script_function(name):
    start = SCRIPT.index(f"{name}() {{")
    return SCRIPT[start:SCRIPT.index("\n}\n", start) + 3]


def stop_function():
    return script_function("stop_odom_recording")


def arrival_payload():
    return {
        "criteria": {"min_successes": 8, "pos_tolerance_m": 0.15},
        "setup": {"phase": "arrival", "scenario": "obstacles"},
        "trials": [{"index": 1, "success": True, "valid": True,
                    "constraint": False,
                    "constraint_established": None,
                    "timing": {"start_stamp_s": 100.0,
                               "end_stamp_s": 100.3}}],
        "overall": {"ok": True, "successes": 9, "trials": 9,
                    "contacts": 0, "min_successes": 8,
                    "invalid": 0, "reasons": []},
    }


def write_stamps(path, nanosecs, trial=False):
    head = "sec,nanosec,x,y,yaw" + (",trial" if trial else "")
    rows = [f"100,{n},1.0,-0.5,0.0" + (",1" if trial else "")
            for n in nanosecs]
    path.write_text("\n".join([head, *rows]) + "\n", encoding="utf-8")


def run_coverage(run, truth="arrival_truth.csv",
                 result="arrival_result.json"):
    # The script calls plain python3, as in the container; a
    # shim keeps the test on the interpreter running it.
    shim = run.parent / "bin"
    shim.mkdir(exist_ok=True)
    if not (shim / "python3").exists():
        (shim / "python3").symlink_to(sys.executable)
    code = (f'RUN="{run}"\nDRIVER_TRUTH_FILE={truth}\n'
            f"DRIVER_RESULT_FILE={result}\n"
            f"{script_function('write_odom_coverage')}\n"
            "write_odom_coverage; echo rc=$?")
    env = dict(os.environ,
               PATH=str(shim) + os.pathsep + os.environ["PATH"])
    return subprocess.run(["bash", "-c", code], capture_output=True,
                          text=True, timeout=30, env=env,
                          cwd=HERE.parents[1])


class Wiring(unittest.TestCase):
    def test_recorder_covers_the_whole_phase(self):
        # A leftover recorder is refused like record_dynamic, so
        # no second record_odom node is started over the mapping
        # phase's.
        self.assertIn("tools.sim_eval.record_dynamic|"
                      "tools.sim_eval.record_odom", SCRIPT)
        self.assertIn(RECORDER, SCRIPT)
        self.assertIn("PID_ODOM=$!", SCRIPT)
        # Started after preflight and before go_to_goal and both
        # drivers, for every scenario and mode: the start is not
        # inside the dynamic or probe branches.
        self.assertLess(SCRIPT.index('echo "preflight clean"'),
                        SCRIPT.index(RECORDER))
        self.assertLess(SCRIPT.index(RECORDER),
                        SCRIPT.index('if [ "$DYNAMIC_RECORDING" = "1" ]'))
        self.assertLess(SCRIPT.index(RECORDER),
                        SCRIPT.index("ros2 launch ddr_navigation "
                                     "go_to_goal_sim.launch.py"))
        # Stopped on both preflight-failure exits after the start
        # and once after the driver, before the phase record.
        self.assertEqual(SCRIPT.count("\n  stop_odom_recording\n")
                         + SCRIPT.count("\n    stop_odom_recording\n")
                         + SCRIPT.count("\nstop_odom_recording\n"), 3)
        self.assertLess(SCRIPT.rindex("stop_odom_recording"),
                        SCRIPT.index("record_phase_result"))
        self.assertLess(SCRIPT.index('RESULT=$?'),
                        SCRIPT.rindex("stop_odom_recording"))
        # The mapping phase's file is never the output.
        self.assertNotIn("record_odom $RUN/odom.csv", SCRIPT)

    def test_recording_never_touches_the_result(self):
        function = stop_function()
        self.assertNotIn("RESULT", function)
        self.assertIn("return 0", function)
        self.assertIn("kill -INT $PID_ODOM", function)
        self.assertIn("kill -9 $PID_ODOM", function)
        self.assertTrue(SCRIPT.rstrip().endswith("exit $RESULT"))

    def test_coverage_wiring(self):
        function = script_function("write_odom_coverage")
        call = SCRIPT.index("\nwrite_odom_coverage\n")
        self.assertEqual(SCRIPT.count("\nwrite_odom_coverage\n"), 1)
        # After the phase record, the manifest and the cleanup,
        # before the listing: no input can still change, and the
        # observation cannot feed back into either record.
        for earlier in ("record_phase_result", "write_run_manifest",
                        'pkill -9 -f "ros2 launch', "\nsleep 2\n"):
            self.assertLess(SCRIPT.index(earlier), call)
        self.assertLess(call, SCRIPT.index("ls -la $RUN"))
        # Never phase-recorded (the converter takes a phase's
        # recorded file as canonical), never touches the result,
        # and not a record-inventory presence name either.
        self.assertEqual(SCRIPT.count("record_phase_result"), 1)
        self.assertNotIn("record_phase_result", function)
        self.assertIsNone(re.search(r"\bRESULT\b", function))
        self.assertIn("return 0", function)
        self.assertFalse(any("coverage" in name for name in
                             record_inventory.PRESENCE_NAMES))
        self.assertIn("DRIVER_TRUTH_FILE=arrival_truth.csv", SCRIPT)
        self.assertIn("DRIVER_TRUTH_FILE=arrival_probe_truth.csv",
                      SCRIPT)


class StopPath(unittest.TestCase):
    def run_stop(self, setup):
        code = (f"RUN=/tmp/unused\n{stop_function()}\n{setup}\n"
                "stop_odom_recording; echo rc=$?")
        return subprocess.run(["bash", "-c", code], capture_output=True,
                              text=True, timeout=30)

    def test_no_recorder_is_a_no_op(self):
        done = self.run_stop('PID_ODOM=""')
        self.assertEqual(done.stdout.strip(), "rc=0")

    def test_failing_recorder_only_warns(self):
        # A recorder that exits non-zero on INT (the way a broken
        # recording would) leaves a warning and a zero return.
        child = ("import signal,sys,time; "
                 "signal.signal(signal.SIGINT, lambda *a: sys.exit(3)); "
                 "time.sleep(30)")
        done = self.run_stop(
            f"{sys.executable} -c '{child}' &\nPID_ODOM=$!\nsleep 0.5")
        self.assertIn("warning: odom recording exited 3", done.stdout)
        self.assertTrue(done.stdout.rstrip().endswith("rc=0"))


class RecordAndSummary(unittest.TestCase):
    def test_csv_shape_and_converter_invariance(self):
        payload = arrival_payload()
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)
            (run / "arrival_result.json").write_text(
                json.dumps(payload), encoding="utf-8")
            before = convert_result_summary.build_summary(
                [str(run)], generated_at="2026-12-11T00:00:00+09:00")
            recorder = SampleRecorder()
            # A repeated ENC stamp, then a stamp 0.3 s later: the
            # shape the mapping gap reading works on, unaltered.
            for nanosec in (0, 0, 300_000_000):
                recorder.record_odom((100, nanosec, 1.0, -0.5,
                                      0, 0, 0, 1))
            recorder.save(run / "arrival_odom.csv")
            with (run / "arrival_odom.csv").open(
                    encoding="utf-8", newline="") as f:
                rows = list(csv.reader(f))
            after = convert_result_summary.build_summary(
                [str(run)], generated_at="2026-12-11T00:00:00+09:00")
        self.assertEqual(rows[0], ["sec", "nanosec", "x", "y", "yaw"])
        self.assertEqual([row[:2] for row in rows[1:]],
                         [["100", "0"], ["100", "0"],
                          ["100", "300000000"]])
        self.assertEqual(len(before["entries"]), 1)
        self.assertEqual(before, after)


class CoverageFile(unittest.TestCase):
    def make_run(self, directory, truth="arrival_truth.csv",
                 result="arrival_result.json"):
        run = Path(directory) / "run"
        run.mkdir()
        write_stamps(run / "arrival_odom.csv",
                     (0, 100_000_000, 200_000_000, 300_000_000))
        write_stamps(run / truth, (0, 300_000_000), trial=True)
        (run / result).write_text(json.dumps(arrival_payload()),
                                  encoding="utf-8")
        return run

    def test_scored_and_probe(self):
        cases = (("arrival_truth.csv", "arrival_result.json"),
                 ("arrival_probe_truth.csv",
                  "arrival_probe_result.json"))
        for truth, result in cases:
            with self.subTest(result=result), \
                    tempfile.TemporaryDirectory() as directory:
                run = self.make_run(directory, truth, result)
                done = run_coverage(run, truth, result)
                report = json.loads((run / "arrival_odom_coverage.json")
                                    .read_text(encoding="utf-8"))
                self.assertTrue(done.stdout.rstrip().endswith("rc=0"))
                self.assertTrue(report["odom"]["present"])
                self.assertTrue(report["truth"]["present"])
                self.assertEqual(
                    report["trials"][0]["odom_rows_within"], 4)
                self.assertNotIn("overall", report)
                self.assertNotIn("overall_pass", report)

    def test_missing_inputs_are_reported_absent(self):
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory) / "run"
            run.mkdir()
            done = run_coverage(run)
            report = json.loads((run / "arrival_odom_coverage.json")
                                .read_text(encoding="utf-8"))
        self.assertTrue(done.stdout.rstrip().endswith("rc=0"))
        self.assertFalse(report["odom"]["present"])
        self.assertFalse(report["truth"]["present"])

    def test_failure_only_warns_and_drops_stale(self):
        # An invalid CSV exits 2 and a directory where the CSV
        # belongs raises an uncaught OSError; both are warnings.
        for case in ("invalid", "directory"):
            with self.subTest(case=case), \
                    tempfile.TemporaryDirectory() as directory:
                run = Path(directory) / "run"
                run.mkdir()
                if case == "invalid":
                    (run / "arrival_odom.csv").write_text(
                        "sec,nanosec\n100,0\n", encoding="utf-8")
                else:
                    (run / "arrival_odom.csv").mkdir()
                (run / "arrival_odom_coverage.json").write_text(
                    "{}", encoding="utf-8")
                done = run_coverage(run)
                self.assertIn("warning: odom coverage failed",
                              done.stdout)
                self.assertTrue(done.stdout.rstrip().endswith("rc=0"))
                self.assertFalse(
                    (run / "arrival_odom_coverage.json").exists())
                self.assertFalse(
                    (run / ".arrival_odom_coverage.json.tmp").exists())
                self.assertTrue((run / "arrival_odom_coverage.log")
                                .read_text(encoding="utf-8").strip())

    def test_converter_and_records_unchanged(self):
        phase = [{"phase": "arrival", "exit_code": 0,
                  "result_file": "arrival_result.json"}]
        records = {"phase_results.json": phase,
                   "run_manifest.json": {
                       "scenario": {"name": "obstacles"},
                       "phase_results": phase}}
        with tempfile.TemporaryDirectory() as directory:
            run = self.make_run(directory)
            for name, data in records.items():
                (run / name).write_text(json.dumps(data),
                                        encoding="utf-8")
            kept = {name: (run / name).read_bytes() for name in records}
            at = "2026-12-11T00:00:00+09:00"
            before = convert_result_summary.build_summary(
                [str(run)], generated_at=at)
            run_coverage(run)
            after = convert_result_summary.build_summary(
                [str(run)], generated_at=at)
            self.assertTrue((run / "arrival_odom_coverage.json")
                            .is_file())
            self.assertEqual(kept, {name: (run / name).read_bytes()
                                    for name in records})
        self.assertEqual(len(before["entries"]), 1)
        self.assertEqual(before, after)


if __name__ == "__main__":
    unittest.main()
