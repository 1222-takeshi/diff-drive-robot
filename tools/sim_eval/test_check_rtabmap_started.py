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


if __name__ == "__main__":
    unittest.main()
