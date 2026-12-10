"""Arrival-phase odom recording (Issue #368): wiring and invariance.

The recording is observation only. These tests pin where
run_arrival.sh starts and stops the existing record_odom tool,
that its stop path can never change the phase result, the CSV
shape it writes, and that the result summary converter ignores
the file. They do not show live coverage (discovery, drops,
the last trial's tail); no sim run is made here.
"""

import csv
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import convert_result_summary  # noqa: E402
from record_odom import SampleRecorder  # noqa: E402

HERE = Path(__file__).resolve().parent
SCRIPT = (HERE / "run_arrival.sh").read_text(encoding="utf-8")
RECORDER = ("python3 -m tools.sim_eval.record_odom "
            "$RUN/arrival_odom.csv > $RUN/record_odom_arrival.log")


def stop_function():
    start = SCRIPT.index("stop_odom_recording() {")
    return SCRIPT[start:SCRIPT.index("\n}\n", start) + 3]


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
        payload = {
            "criteria": {"min_successes": 8, "pos_tolerance_m": 0.15},
            "setup": {"phase": "arrival", "scenario": "obstacles"},
            "trials": [{"index": 1, "success": True, "valid": True,
                        "constraint": False,
                        "constraint_established": None}],
            "overall": {"ok": True, "successes": 9, "trials": 9,
                        "contacts": 0, "min_successes": 8,
                        "invalid": 0, "reasons": []},
        }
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


if __name__ == "__main__":
    unittest.main()
