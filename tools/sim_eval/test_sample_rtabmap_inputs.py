import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from sample_rtabmap_inputs import TOPICS, main, summarize  # noqa: E402


class SampleRtabmapInputsTest(unittest.TestCase):
    def test_empty_topic_is_count_zero(self):
        self.assertEqual(summarize([]), {"count": 0})

    def test_summary_keeps_stamps_frames_and_receipt(self):
        result = summarize([
            (0.5, 10_000_000_000, "camera_frame"),
            (0.6, 10_000_000_000, "camera_frame"),
            (0.7, 9_500_000_000, "camera_frame"),
            (7.5, 17_000_000_000, ""),
        ])
        self.assertEqual(result["count"], 4)
        self.assertEqual(result["distinct_stamps"], 3)
        self.assertEqual(result["non_monotonic_stamps"], 1)
        self.assertEqual(result["first_stamp_sec"], 10.0)
        self.assertEqual(result["last_stamp_sec"], 17.0)
        self.assertEqual(result["stamp_span_sec"], 7.0)
        self.assertEqual(result["frame_ids"], ["camera_frame"])
        self.assertEqual(result["first_receipt_offset_sec"], 0.5)
        self.assertEqual(result["last_receipt_offset_sec"], 7.5)

    def test_topics_are_the_sync_inputs_plus_clock(self):
        self.assertEqual(TOPICS, ("/camera/image_raw",
                                  "/camera/camera_info",
                                  "/odom", "/clock"))

    def test_usage_errors(self):
        self.assertEqual(main(["nope"]), 2)
        self.assertEqual(main(["0"]), 2)
        self.assertEqual(main(["61"]), 2)
        self.assertEqual(main(["nan"]), 2)
        self.assertEqual(main(["inf"]), 2)
        self.assertEqual(main(["8", "extra"]), 2)

    def test_failing_sampler_keeps_diagnostics_and_exit_one(self):
        # Run run_mapping.sh's gate-failure block with stubbed commands.
        script = (Path(__file__).resolve().parent
                  / "run_mapping.sh").read_text()
        gate = script.index("tools.sim_eval.check_rtabmap_started $RUN")
        start = script.rindex("\n", 0, gate) + 1
        block = script[start:script.index("\nfi\n", start) + 4]
        stubs = """
            python3() {
              case "$*" in *sample_rtabmap_inputs*) return 3 ;; esac
              return 1
            }
            ros2() { echo "ros2 $*"; }
            timeout() { [ "$1" = -k ] && shift 2; shift; "$@"; }
            sleep() { :; }
            kill() { :; }
            cleanup_nodes() { echo cleaned; }
        """
        with tempfile.TemporaryDirectory() as tmp:
            done = subprocess.run(
                ["bash", "-c", f"{stubs}\n{block}\necho DROVE"],
                env={"RUN": tmp, "PATH": "/usr/bin:/bin"},
                capture_output=True, text=True, timeout=30)
            log = (Path(tmp) / "rtabmap_startup_diagnostics.txt").read_text()
        self.assertEqual(done.returncode, 1, done.stderr)
        self.assertIn("cleaned", done.stdout)
        self.assertNotIn("DROVE", done.stdout)
        # The existing display comes first and survives the failure.
        sample = log.index("=== concurrent input sample")
        self.assertIn("ros2 topic info -v /tf", log[:sample])
        self.assertIn("ros2 topic echo --once --field header /odom",
                      log[:sample])
        self.assertIn("(input sampling failed: exit 3)", log[sample:])


if __name__ == "__main__":
    unittest.main()
