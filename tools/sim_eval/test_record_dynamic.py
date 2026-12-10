import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from tools.sim_eval.record_dynamic import DynamicRecorder
from tools.sim_eval.record_truth import SampleRecorder


class RecordDynamic(unittest.TestCase):
    def test_save(self):
        recorder = DynamicRecorder(["M1", "idle"])
        reference = SampleRecorder()
        for sample in ((3, 10, 1, 2, 0, 0, 0, 1), (4, 20, 3, 4, 0, 0, 1, 0)):
            recorder.record_actor("M1", sample)
            reference.record_truth(sample)
        recorder.record_event('{"event":"second"}')
        recorder.record_event('{"event":"first"}')
        with TemporaryDirectory() as temp:
            out = Path(temp) / "run"
            self.assertEqual(recorder.save(out), ({"M1": 2, "idle": 0}, 2))
            reference_path = Path(temp) / "truth.csv"
            reference.save(reference_path)
            self.assertEqual((out / "actor_M1.csv").read_bytes(),
                             reference_path.read_bytes())
            self.assertEqual((out / "actor_idle.csv").read_text(),
                             "sec,nanosec,x,y,yaw\n")
            self.assertEqual((out / "events.jsonl").read_text(),
                             '{"event":"second"}\n{"event":"first"}\n')
