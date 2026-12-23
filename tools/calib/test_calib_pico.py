import io
import json
import math
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from tools.calib import calib_pico  # noqa: E402

try:
    import yaml
except ImportError:  # PyYAML is optional for the tool itself
    yaml = None


PARAMS = {
    "wheel_radius": 0.04,
    "wheel_separation": 0.14,
    "encoder_slits": 30,
    "firmware_encoder_slits": 24,
}


def straight_trial(r_true=0.04, params=None, distance_m=0.2, name=None):
    params = dict(PARAMS if params is None else params)
    firmware_revs = (
        distance_m / (2.0 * math.pi * r_true)
        * params["encoder_slits"] / params["firmware_encoder_slits"])
    enc = firmware_revs * 60.0
    trial = {
        "schema": 1,
        "kind": "straight",
        "source": "test",
        "params": params,
        "command": {"left": 60, "right": 60, "duration_s": 2.0},
        "encoder_period_sec": 0.1,
        "enc_left_rpm_sec": enc,
        "enc_right_rpm_sec": enc,
        "yaw_delta_rad": 0.0,
        "measured_distance_m": distance_m,
        "firmware": {"target_rpm_max": 50.0, "ramp_rpm_per_step": 5.0,
                     "control_period_s": 0.1},
    }
    if name:
        trial["_file"] = name
    return trial


def turn_trial(yaw_delta_rad=1.0, params=None, name=None):
    params = dict(PARAMS if params is None else params)
    r_ref = params["wheel_radius"]
    b_ref = params["wheel_separation"]
    p_ref = params["encoder_slits"]
    f = params["firmware_encoder_slits"]
    diff = (
        b_ref * yaw_delta_rad * 60.0
        / (r_ref * 2.0 * math.pi * (f / p_ref)))
    trial = {
        "schema": 1,
        "kind": "turn",
        "source": "test",
        "params": params,
        "command": {"left": 60, "right": -60, "duration_s": 2.0},
        "encoder_period_sec": 0.1,
        "enc_left_rpm_sec": -diff / 2.0,
        "enc_right_rpm_sec": diff / 2.0,
        "yaw_delta_rad": yaw_delta_rad,
        "measured_distance_m": None,
        "firmware": {"target_rpm_max": 50.0, "ramp_rpm_per_step": 5.0,
                     "control_period_s": 0.1},
    }
    if name:
        trial["_file"] = name
    return trial


class SummarizeTest(unittest.TestCase):
    def test_pass_session_recovers_candidates_and_statistics(self):
        trials = [straight_trial() for _ in range(3)] + [turn_trial() for _ in range(3)]
        report = calib_pico.summarize_trials(trials)

        self.assertEqual(report["verdict"]["overall"], "PASS")
        self.assertAlmostEqual(report["candidates"]["wheel_radius"], 0.04)
        self.assertAlmostEqual(report["candidates"]["wheel_separation"], 0.14)
        self.assertEqual(report["candidates"]["encoder_slits"], 30)
        self.assertEqual(report["candidates"]["firmware_encoder_slits"], 24)
        expected_speed = 50.0 * 2.0 * math.pi * 0.04 / 60.0 * 24.0 / 30.0
        self.assertAlmostEqual(report["candidates"]["max_linear_speed"], expected_speed)

        stats = report["statistics"]["wheel_radius"]
        self.assertEqual(stats["n"], 3)
        self.assertAlmostEqual(stats["mean"], 0.04)
        self.assertAlmostEqual(stats["stdev"], 0.0)
        self.assertAlmostEqual(stats["min"], 0.04)
        self.assertAlmostEqual(stats["max"], 0.04)
        self.assertAlmostEqual(stats["relative_stdev"], 0.0)
        self.assertEqual(report["invalid_trials"], [])

    def test_spread_over_limit_fails(self):
        trials = [straight_trial(r_true=r) for r in (0.030, 0.034, 0.038)]
        trials += [turn_trial() for _ in range(3)]
        report = calib_pico.summarize_trials(trials)

        self.assertGreater(report["statistics"]["wheel_radius"]["relative_stdev"], 0.05)
        self.assertEqual(report["verdict"]["wheel_radius"], "FAIL")
        self.assertEqual(report["verdict"]["overall"], "FAIL")

    def test_too_few_trials_is_incomplete(self):
        trials = [straight_trial() for _ in range(2)]
        trials += [turn_trial() for _ in range(3)]
        report = calib_pico.summarize_trials(trials)

        self.assertEqual(report["verdict"]["wheel_radius"], "INCOMPLETE")
        self.assertEqual(report["verdict"]["wheel_separation"], "PASS")
        self.assertEqual(report["verdict"]["overall"], "INCOMPLETE")

    def test_straight_without_distance_is_invalid(self):
        bad = straight_trial()
        bad["measured_distance_m"] = None
        report = calib_pico.summarize_trials([bad])

        self.assertEqual(len(report["invalid_trials"]), 1)
        self.assertIn("measured_distance_m", report["invalid_trials"][0]["reason"])
        self.assertEqual(report["verdict"]["overall"], "INCOMPLETE")

    def test_opposite_turn_sign_is_invalid(self):
        bad = turn_trial()
        bad["yaw_delta_rad"] = -bad["yaw_delta_rad"]
        report = calib_pico.summarize_trials([bad])

        self.assertEqual(len(report["invalid_trials"]), 1)
        self.assertIn("sign", report["invalid_trials"][0]["reason"])

    def test_mismatched_reference_params_are_invalid(self):
        other = dict(PARAMS)
        other["encoder_slits"] = 29
        report = calib_pico.summarize_trials([straight_trial(), straight_trial(params=other)])

        self.assertEqual(len(report["invalid_trials"]), 1)
        self.assertIn("reference params", report["invalid_trials"][0]["reason"])

    def test_yaml_output_has_params_shape_statistics_and_verdict(self):
        trials = [straight_trial() for _ in range(3)] + [turn_trial() for _ in range(3)]
        report = calib_pico.summarize_trials(trials)
        text = calib_pico.format_result_yaml(report)

        self.assertIn("base_driver:\n  ros__parameters:\n", text)
        self.assertIn("    wheel_radius:", text)
        self.assertIn("    wheel_separation:", text)
        self.assertIn("    encoder_slits:", text)
        self.assertIn("    firmware_encoder_slits:", text)
        self.assertIn("    max_linear_speed:", text)
        self.assertIn("statistics:\n", text)
        self.assertIn("verdict:\n", text)
        self.assertIn("  overall: PASS\n", text)
        if yaml is not None:
            parsed = yaml.safe_load(text)
            self.assertEqual(parsed["verdict"]["overall"], "PASS")
            self.assertAlmostEqual(
                parsed["base_driver"]["ros__parameters"]["wheel_radius"], 0.04)
            self.assertEqual(parsed["statistics"]["wheel_radius"]["n"], 3)


class ReviewRegressionTest(unittest.TestCase):
    def test_encoder_slits_is_the_reference_not_a_turn_estimate(self):
        params = dict(PARAMS, wheel_separation=0.16)
        turn = turn_trial(params=params)
        turn["enc_left_rpm_sec"] *= 0.14 / 0.16  # true separation is 0.14
        turn["enc_right_rpm_sec"] *= 0.14 / 0.16
        report = calib_pico.summarize_trials(
            [straight_trial(params=params), turn], min_trials=1)

        self.assertEqual(report["candidates"]["encoder_slits"], 30)
        self.assertAlmostEqual(report["candidates"]["wheel_separation"], 0.14)

    def test_separation_uses_the_estimated_radius(self):
        turn = turn_trial()
        report = calib_pico.summarize_trials(
            [straight_trial(r_true=0.038), turn], min_trials=1)

        self.assertAlmostEqual(
            report["candidates"]["wheel_separation"], 0.14 * 0.038 / 0.04)

    def test_one_silent_encoder_is_invalid(self):
        bad = straight_trial()
        bad["enc_right_rpm_sec"] = 0.0
        report = calib_pico.summarize_trials([bad], min_trials=1)

        self.assertEqual(len(report["invalid_trials"]), 1)
        self.assertIsNone(report["candidates"]["wheel_radius"])

    def test_no_tail_correction_without_enc_rows(self):
        link = FakeLink()
        trial = calib_pico.run_serial_trial(
            link, "turn", duration_s=0.05)

        self.assertEqual(trial["enc_left_rpm_sec"], 0.0)
        self.assertEqual(trial["enc_right_rpm_sec"], 0.0)
        self.assertEqual(link.events[0], "discard")

    def test_serial_session_waits_for_confirmation_and_stops_on_abort(self):
        link = FakeLink()
        with tempfile.TemporaryDirectory() as directory:
            with mock.patch.object(calib_pico, "SerialLink", return_value=link), \
                    mock.patch("builtins.input", return_value="q"):
                with self.assertRaises(ValueError):
                    calib_pico.run_serial_session(directory, "fake")
        self.assertEqual(link.events, [b"VEL 0 0\n", "close"])


class OperatorInputTest(unittest.TestCase):
    def test_keys_typed_before_the_confirmation_are_discarded(self):
        events = []
        with mock.patch.object(calib_pico.sys, "stdin") as stdin, \
                mock.patch("termios.tcflush",
                           side_effect=lambda *a: events.append("flush")), \
                mock.patch("builtins.input",
                           side_effect=lambda *a: events.append("input") or ""):
            stdin.isatty.return_value = True
            calib_pico._confirm_start("trial")
        self.assertEqual(events, ["flush", "input"])

    def test_discard_input_drains_late_lines(self):
        link = calib_pico.SerialLink.__new__(calib_pico.SerialLink)
        link._serial = mock.Mock()
        link._serial.read.return_value = b"IMU 1.0\n"
        with mock.patch.object(calib_pico.time, "monotonic",
                               side_effect=[0.0, 0.1, 0.3, 0.6]):
            link.discard_input()
        self.assertEqual(link._serial.read.call_count, 2)
        link._serial.readline.assert_called_once_with()


class FakeLink:
    """Serial link that never answers."""

    def __init__(self):
        self.events = []

    def discard_input(self):
        self.events.append("discard")

    def write(self, data):
        self.events.append(data)

    def read_available(self):
        return b""

    def close(self):
        self.events.append("close")


class MockEndToEndTest(unittest.TestCase):
    def test_mock_run_and_summarize(self):
        with tempfile.TemporaryDirectory() as directory:
            with redirect_stdout(io.StringIO()):
                self.assertEqual(calib_pico.main([
                    "run", "--mock", "--out-dir", directory, "--trials", "3"]), 0)
            files = sorted(name for name in os.listdir(directory)
                           if name.startswith("trial_") and name.endswith(".json"))
            self.assertEqual(len(files), 6)

            out = os.path.join(directory, "calib_result.yaml")
            with redirect_stdout(io.StringIO()):
                self.assertEqual(calib_pico.main([
                    "summarize", directory, "--out", out]), 0)
            with open(out, encoding="utf-8") as f:
                text = f.read()
            self.assertIn("  overall: PASS\n", text)
            if yaml is not None:
                result = yaml.safe_load(text)
                candidates = result["base_driver"]["ros__parameters"]
                self.assertAlmostEqual(
                    candidates["wheel_radius"], 0.0335915, delta=0.0335915 * 0.01)
                self.assertAlmostEqual(
                    candidates["wheel_separation"], 0.12873, delta=0.12873 * 0.01)
                self.assertEqual(candidates["encoder_slits"], 20)

    def test_run_refuses_a_directory_that_already_has_trials(self):
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "trial_000_straight.json")
            with open(path, "w", encoding="utf-8") as f:
                json.dump(straight_trial(), f)
            with redirect_stdout(io.StringIO()):
                code = calib_pico.main([
                    "run", "--mock", "--out-dir", directory, "--trials", "1"])
            self.assertEqual(code, 2)


class SummarizeCliTest(unittest.TestCase):
    def test_missing_session_directory_is_usage_error(self):
        missing = os.path.join(tempfile.gettempdir(), "ddr-calib-missing-session")
        with redirect_stdout(io.StringIO()):
            code = calib_pico.main(["summarize", missing])
        self.assertEqual(code, 2)


if __name__ == "__main__":
    unittest.main()
