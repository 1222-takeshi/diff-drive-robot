import os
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
    """A Popen stand-in.

    wait() returns rc. With signal_self set, the first wait()
    delivers that signal to this process (as the run scripts'
    kill would deliver it to the wrapper), then returns rc once
    the wrapper has stopped the "recorder".
    """

    def __init__(self, rc=0, signal_self=None):
        self.rc = rc
        self.signal_self = signal_self
        self.signals = []

    def wait(self):
        if self.signal_self is not None and not self.signals:
            os.kill(os.getpid(), self.signal_self)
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

    def test_sigint_stops_the_recorder_with_sigterm(self):
        # The run scripts stop the recorders with SIGINT; the
        # wrapper must answer by stopping the recorder with
        # SIGTERM (the signal the recorder finalizes on) and
        # report a clean stop.
        proc = FakeProc(rc=1, signal_self=signal.SIGINT)
        rc = record_bag.run_recorder(["ros2"], popen=lambda cmd: proc)
        self.assertEqual(0, rc)
        self.assertEqual([signal.SIGTERM], proc.signals)

    def test_sigterm_stops_the_recorder_with_sigterm(self):
        proc = FakeProc(rc=1, signal_self=signal.SIGTERM)
        rc = record_bag.run_recorder(["ros2"], popen=lambda cmd: proc)
        self.assertEqual(0, rc)
        self.assertEqual([signal.SIGTERM], proc.signals)


class Main(unittest.TestCase):
    def test_usage_error(self):
        self.assertEqual(2, record_bag.main([]))
        self.assertEqual(2, record_bag.main(["a", "b"]))


if __name__ == "__main__":
    unittest.main()
