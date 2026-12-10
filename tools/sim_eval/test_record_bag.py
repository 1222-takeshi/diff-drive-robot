import signal
import unittest

from tools.sim_eval import record_bag


class Topics(unittest.TestCase):
    def test_spec_topics_are_recorded(self):
        # Recording spec section 4.1 (common) and section 4.3
        # (two-wheel vehicle), robots-unity-sim
        # docs/sim2real/recording_spec.md.
        for topic in ("/tf", "/tf_static", "/eval/event", "/clock",
                      "/cmd_vel", "/odom", "/imu", "/scan",
                      "/joint_states"):
            self.assertIn(topic, record_bag.RECORD_TOPICS)

    def test_clock_is_recorded(self):
        # Spec v1 agreement: the recording side keeps /clock; only
        # the replay side does not republish it.
        self.assertIn("/clock", record_bag.RECORD_TOPICS)

    def test_truth_and_rtabmap_info_are_recorded(self):
        # /sim/truth is the sim ground truth of record and
        # /rtabmap/info is the mapping evaluation's input; the bag
        # carries both so it can regenerate the evaluation inputs.
        self.assertIn("/sim/truth", record_bag.RECORD_TOPICS)
        self.assertIn("/rtabmap/info", record_bag.RECORD_TOPICS)

    def test_no_duplicate_topics(self):
        self.assertEqual(len(record_bag.RECORD_TOPICS),
                         len(set(record_bag.RECORD_TOPICS)))


class BuildCommand(unittest.TestCase):
    def test_mcap_storage_and_output(self):
        command = record_bag.build_record_command("/tmp/run/bag")
        self.assertEqual(["ros2", "bag", "record"], command[:3])
        self.assertEqual("mcap", command[command.index("--storage") + 1])
        self.assertEqual("/tmp/run/bag",
                         command[command.index("--output") + 1])

    def test_all_topics_follow_the_options(self):
        command = record_bag.build_record_command("/tmp/run/bag")
        self.assertEqual(list(record_bag.RECORD_TOPICS), command[-len(record_bag.RECORD_TOPICS):])


class FakeProc:
    """A Popen stand-in: wait() returns rc, or raises
    KeyboardInterrupt until a signal has been sent."""

    def __init__(self, rc=0, interrupt=False):
        self.rc = rc
        self.interrupt = interrupt
        self.signals = []

    def wait(self):
        if self.interrupt and not self.signals:
            raise KeyboardInterrupt
        return self.rc

    def send_signal(self, sig):
        self.signals.append(sig)


class RunRecorder(unittest.TestCase):
    def test_exit_code_passes_through(self):
        proc = FakeProc(rc=3)
        seen = []

        def popen(command):
            seen.append(command)
            return proc

        command = record_bag.build_record_command("/tmp/run/bag")
        self.assertEqual(3, record_bag.run_recorder(command, popen=popen))
        self.assertEqual([command], seen)
        self.assertEqual([], proc.signals)

    def test_sigint_is_forwarded_and_counts_as_clean_stop(self):
        proc = FakeProc(rc=1, interrupt=True)
        rc = record_bag.run_recorder(["ros2"], popen=lambda cmd: proc)
        self.assertEqual(0, rc)
        self.assertEqual([signal.SIGINT], proc.signals)


class Main(unittest.TestCase):
    def test_usage_error(self):
        self.assertEqual(2, record_bag.main([]))
        self.assertEqual(2, record_bag.main(["a", "b"]))


if __name__ == "__main__":
    unittest.main()
