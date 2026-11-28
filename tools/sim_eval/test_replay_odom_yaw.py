import csv
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from replay_odom_yaw import load_truth, run_replay, summarize, synthesize  # noqa: E402


def write_spin_truth(path, omega=0.5, seconds=10.0, rate=20.0):
    """truth.csv of an in-place spin: x = y = 0, yaw = omega * t (wrapped)."""
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['sec', 'nanosec', 'x', 'y', 'yaw'])
        for i in range(int(seconds * rate) + 1):
            t = i / rate
            sec = 100 + int(t)
            nanosec = round((t - int(t)) * 1e9)
            yaw = math.atan2(math.sin(omega * t), math.cos(omega * t))
            w.writerow([sec, nanosec, 0.0, 0.0, yaw])


class ReplayOdomYaw(unittest.TestCase):
    def test_raw_pairing_lags_one_period_and_advanced_does_not(self):
        with tempfile.TemporaryDirectory() as d:
            csv_path = Path(d) / 'truth.csv'
            write_spin_truth(csv_path)
            stream = synthesize(*load_truth(csv_path))
            raw = summarize(run_replay(stream, 0.0))
            advanced = summarize(run_replay(stream, 0.25))
        self.assertGreater(raw['turning'], 50)
        # the raw pairing pairs each cycle with the previous cycle's yaw
        self.assertAlmostEqual(raw['implied_lag_ms'], 100.0, delta=10.0)
        self.assertGreater(raw['yaw_rms_deg'], 2.0)
        # advancing the sample by gz over its age removes the lag
        self.assertAlmostEqual(advanced['implied_lag_ms'], 0.0, delta=15.0)
        self.assertLess(advanced['yaw_rms_deg'], 0.3)


if __name__ == '__main__':
    unittest.main()
