import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from check_rtabmap_started import main, rtabmap_started  # noqa: E402

STARTED = (
    "[rtabmap-1] [INFO] [1.0] [rtabmap.rtabmap]: Setup callbacks\n"
    "[rtabmap-1] [INFO] [2.0] [rtabmap.rtabmap]: rtabmap (1): "
    "Rate=1.00s, Limit=0.000s\n")
NO_DATA = (
    "[rtabmap-1] [INFO] [1.0] [rtabmap.rtabmap]: Setup callbacks\n"
    "[rtabmap-1] [WARN] [16.0] [rtabmap.rtabmap]: rtabmap: "
    "Did not receive data since 5 seconds!\n")


class CheckRtabmapStartedTest(unittest.TestCase):
    def test_processed_input_line(self):
        self.assertTrue(rtabmap_started(STARTED))

    def test_no_data_is_not_started(self):
        # Issue #337 r2: callbacks were set up, but no synchronized
        # odom/camera input was ever processed during mapping.
        self.assertFalse(rtabmap_started(NO_DATA))
        self.assertFalse(rtabmap_started(""))

    def test_cli_exit_codes(self):
        with tempfile.TemporaryDirectory() as tmp:
            started = Path(tmp) / "started.log"
            started.write_text(STARTED)
            no_data = Path(tmp) / "no_data.log"
            no_data.write_text(NO_DATA)
            self.assertEqual(main([str(started)]), 0)
            self.assertEqual(main([str(no_data)]), 1)
            self.assertEqual(main([str(Path(tmp) / "missing.log")]), 2)
            self.assertEqual(main([]), 2)

    def test_run_mapping_gates_the_drive_on_it(self):
        script = (Path(__file__).resolve().parent
                  / "run_mapping.sh").read_text()
        gate = script.index("check_rtabmap_started")
        drive = script.index('echo "=== starting drive"')
        self.assertLess(gate, drive)
        self.assertIn("rtabmap_startup_diagnostics.txt", script)
        self.assertIn("/camera/image_raw /camera/camera_info /odom",
                      script)
        self.assertIn("topic echo --once --field header", script)

    def test_run_mapping_records_a_gate_stop(self):
        script = (Path(__file__).resolve().parent
                  / "run_mapping.sh").read_text()
        self.assertIn("check_rtabmap_started $RUN/rtabmap_launch.log\n"
                      "GATE_EXIT=$?\n"
                      "if [ $GATE_EXIT -ne 0 ]; then\n", script)
        start = script.index("if [ $GATE_EXIT -ne 0 ]")
        end = script.index('echo "=== starting drive"')
        block = script[start:end].replace("\\\n", " ")
        commands = [" ".join(line.split()) for line in block.splitlines()]
        record = next(c for c in commands if c.startswith(
            "python3 -m tools.sim_eval.record_phase_result "))
        manifest = next(c for c in commands if c.startswith(
            "python3 -m tools.sim_eval.write_run_manifest "))
        self.assertIn("--phase rtabmap_startup_gate "
                      "--tool tools.sim_eval.check_rtabmap_started ", record)
        self.assertIn("--exit-code $GATE_EXIT "
                      "--result-file rtabmap_startup_diagnostics.txt ", record)
        self.assertTrue(record.endswith(
            '|| echo "warning: phase result recording failed"'))
        self.assertIn("--scenario $SCENARIO --phase rtabmap_startup_gate "
                      '--started-at "$RUN_STARTED_AT" ', manifest)
        self.assertTrue(manifest.endswith(
            '|| echo "warning: run manifest writing failed"'))
        # Diagnostics, then cleanup, then the records, then exit 1.
        order = [block.index(text) for text in (
            "> $RUN/rtabmap_startup_diagnostics.txt", "cleanup_nodes\n",
            "tools.sim_eval.record_phase_result",
            "tools.sim_eval.write_run_manifest", "exit 1\n")]
        self.assertEqual(order, sorted(order))
        # The drive path keeps its own phase record.
        self.assertIn("--phase drive --tool tools.sim_eval.drive_mapping",
                      script[end:])
        self.assertIn("--scenario $SCENARIO --phase drive", script[end:])


if __name__ == "__main__":
    unittest.main()
