import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analyze_motor import (  # noqa: E402
    analyze_session,
    analyze_stall,
    analyze_sweep,
    estimate_deadband,
    estimate_gains,
    fit_first_order,
    fit_line,
    main,
    parse_stall,
    parse_step,
    parse_summary,
    parse_sweep,
    profile_snippet,
    rpm_to_rad_per_s,
)

SWEEP_VOLTAGES = [1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 4.8]


def sweep_rows(wheel, slope, dead_voltage, current_at_full=0.18):
    """Synthetic sweep: rpm = slope * (V - dead), 0 below the dead voltage."""
    rows = []
    for voltage in SWEEP_VOLTAGES:
        rpm = max(0.0, slope * (voltage - dead_voltage))
        rows.append({
            "wheel": wheel,
            "voltage_v": str(voltage),
            "current_a": str(current_at_full * voltage / 4.8),
            "rotations_10s": "",
            "rpm": str(rpm),
            "note": "",
        })
    return rows


class SweepParsing(unittest.TestCase):
    def test_rpm_falls_back_to_rotations_times_six(self):
        rows = [{"wheel": "left", "voltage_v": "3.0", "current_a": "0.10",
                 "rotations_10s": "25", "rpm": "", "note": ""}]
        by_wheel, skipped = parse_sweep(rows)
        self.assertEqual(0, skipped)
        self.assertEqual(150.0, by_wheel["left"][0]["rpm"])

    def test_incomplete_rows_are_skipped_and_counted(self):
        rows = [{"wheel": "left", "voltage_v": "3.0", "current_a": "",
                 "rotations_10s": "", "rpm": "", "note": ""},
                {"wheel": "up", "voltage_v": "3.0", "current_a": "",
                 "rotations_10s": "10", "rpm": "", "note": ""}]
        by_wheel, skipped = parse_sweep(rows)
        self.assertEqual(2, skipped)
        self.assertEqual([], by_wheel["left"])


class FitLine(unittest.TestCase):
    def test_recovers_exact_line(self):
        slope, intercept, r2 = fit_line([0, 1, 2, 3], [1, 3, 5, 7])
        self.assertAlmostEqual(2.0, slope)
        self.assertAlmostEqual(1.0, intercept)
        self.assertAlmostEqual(1.0, r2)


class SweepFit(unittest.TestCase):
    def test_recovers_slope_and_dead_voltage(self):
        by_wheel, _ = parse_sweep(sweep_rows("left", 55.0, 1.1))
        fit = analyze_sweep(by_wheel["left"])
        self.assertAlmostEqual(55.0, fit["slope_rpm_per_v"])
        self.assertAlmostEqual(1.1, fit["dead_voltage_v"])
        self.assertAlmostEqual(1.0, fit["r_squared"])
        self.assertAlmostEqual(55.0 * (4.8 - 1.1), fit["rpm_at_full_fit"])

    def test_no_load_current_comes_from_the_full_voltage_row(self):
        by_wheel, _ = parse_sweep(sweep_rows("left", 55.0, 1.1, 0.24))
        fit = analyze_sweep(by_wheel["left"])
        self.assertAlmostEqual(0.24, fit["no_load_current_a"])
        self.assertAlmostEqual(4.8, fit["no_load_voltage_v"])


class Gains(unittest.TestCase):
    def test_slope_ratio_normalized_to_mean_one(self):
        rows = sweep_rows("left", 55.0, 1.1) + sweep_rows("right", 50.0, 1.1)
        sweeps, _ = parse_sweep(rows)
        fits = {w: analyze_sweep(sweeps[w]) for w in ("left", "right")}
        gains, crosscheck = estimate_gains(sweeps, fits)
        self.assertAlmostEqual(55.0 / 52.5, gains["left"])
        self.assertAlmostEqual(50.0 / 52.5, gains["right"])
        self.assertAlmostEqual(1.0, (gains["left"] + gains["right"]) / 2)
        self.assertAlmostEqual(55.0 / 50.0, crosscheck["left_over_right"])
        self.assertAlmostEqual(gains["left"], crosscheck["gain_left"])


class Deadband(unittest.TestCase):
    def test_measured_start_voltage_is_the_primary_basis(self):
        fit = {"slope_rpm_per_v": 55.0, "dead_voltage_v": 1.1,
               "rpm_at_full_fit": 55.0 * (4.8 - 1.1)}
        result = estimate_deadband(fit, 1.3)
        expected = rpm_to_rad_per_s(55.0 * (4.8 - 1.1)) * 1.3 / 4.8
        self.assertAlmostEqual(expected, result["deadband_rad_per_s"])
        self.assertEqual("measured start voltage", result["basis"])

    def test_falls_back_to_fitted_dead_voltage(self):
        fit = {"slope_rpm_per_v": 55.0, "dead_voltage_v": 1.1,
               "rpm_at_full_fit": 55.0 * (4.8 - 1.1)}
        result = estimate_deadband(fit, None)
        expected = rpm_to_rad_per_s(55.0 * (4.8 - 1.1)) * 1.1 / 4.8
        self.assertAlmostEqual(expected, result["deadband_rad_per_s"])
        self.assertIn("fitted", result["basis"])


def step_samples(tau, steady, dt=1.0 / 30.0, duration=1.2, quantize=False):
    samples = []
    t = 0.0
    while t <= duration:
        rpm = steady * (1.0 - math.exp(-t / tau)) if t > 0 else 0.0
        if quantize:
            rpm = round(rpm)
        samples.append((t, rpm))
        t += dt
    return samples


class StepResponse(unittest.TestCase):
    def test_recovers_time_constant_from_exact_samples(self):
        fit = fit_first_order(step_samples(0.15, 240.0))
        self.assertAlmostEqual(0.15, fit["tau_s"], delta=0.15 * 0.05)
        self.assertAlmostEqual(240.0, fit["steady_rpm"], delta=1.0)
        self.assertAlmostEqual(0.15, fit["tau_63_s"], delta=0.15 * 0.2)

    def test_recovers_time_constant_from_quantized_samples(self):
        fit = fit_first_order(step_samples(0.08, 180.0, quantize=True))
        self.assertAlmostEqual(0.08, fit["tau_s"], delta=0.08 * 0.15)

    def test_parse_step_groups_trials(self):
        rows = []
        for trial in ("1", "2"):
            for t_s, rpm in step_samples(0.1, 200.0, duration=0.3):
                rows.append({"wheel": "right", "trial": trial,
                             "t_s": str(t_s), "rpm": str(rpm), "note": ""})
        by_wheel, skipped = parse_step(rows)
        self.assertEqual(0, skipped)
        self.assertEqual({"1", "2"}, set(by_wheel["right"]))


class Stall(unittest.TestCase):
    def _rows(self, entries):
        return [{"wheel": "left", "limit_a": str(limit),
                 "voltage_v": str(voltage), "current_a": str(current),
                 "note": ""} for limit, voltage, current in entries]

    def test_reached_voltage_gives_stall_current_and_ok(self):
        by_wheel, _ = parse_stall(self._rows(
            [(0.3, 1.2, 0.30), (0.5, 2.1, 0.50), (0.8, 3.0, 0.72)]))
        result = analyze_stall(by_wheel["left"])
        self.assertAlmostEqual(0.72, result["stall_current_a"])
        self.assertEqual("ok", result["oq09"])

    def test_reached_above_driver_limit_exceeds(self):
        by_wheel, _ = parse_stall(self._rows(
            [(0.3, 0.9, 0.30), (0.5, 1.6, 0.50), (0.8, 2.4, 0.80),
             (1.0, 3.0, 0.95)]))
        result = analyze_stall(by_wheel["left"])
        self.assertAlmostEqual(0.95, result["stall_current_a"])
        self.assertEqual("exceeds", result["oq09"])

    def test_never_reached_reports_lower_bound(self):
        by_wheel, _ = parse_stall(self._rows(
            [(0.3, 0.9, 0.30), (0.5, 1.6, 0.50), (0.8, 2.4, 0.80),
             (1.0, 2.7, 1.00)]))
        result = analyze_stall(by_wheel["left"])
        self.assertIsNone(result["stall_current_a"])
        self.assertAlmostEqual(1.00, result["lower_bound_a"])
        self.assertEqual("exceeds", result["oq09"])

    def test_never_reached_below_limit_is_indeterminate(self):
        by_wheel, _ = parse_stall(self._rows([(0.3, 1.1, 0.30)]))
        result = analyze_stall(by_wheel["left"])
        self.assertEqual("indeterminate", result["oq09"])


class SummaryParsing(unittest.TestCase):
    def test_reads_start_voltages(self):
        rows = [{"key": "start_voltage_left_v", "value": "1.3",
                 "unit": "V", "note": ""},
                {"key": "unrelated", "value": "", "unit": "", "note": ""}]
        values = parse_summary(rows)
        self.assertEqual({"start_voltage_left_v": 1.3}, values)


def write_session(root):
    def dump(name, header, rows):
        with open(os.path.join(root, name), "w", encoding="utf-8") as f:
            f.write(header + "\n")
            for row in rows:
                f.write(",".join(row) + "\n")

    sweep = []
    for wheel, slope in (("left", 55.0), ("right", 50.0)):
        for voltage in SWEEP_VOLTAGES:
            rpm = max(0.0, slope * (voltage - 1.1))
            sweep.append([wheel, str(voltage), "0.15", "", str(rpm), ""])
    dump("voltage_sweep.csv",
         "wheel,voltage_v,current_a,rotations_10s,rpm,note", sweep)
    dump("stall_current.csv", "wheel,limit_a,voltage_v,current_a,note",
         [["left", "0.3", "1.2", "0.30", ""], ["left", "0.8", "3.0", "0.72", ""],
          ["right", "0.3", "1.2", "0.30", ""], ["right", "0.8", "3.0", "0.70", ""]])
    step = []
    for wheel in ("left", "right"):
        for t_s, rpm in step_samples(0.12, 220.0, duration=0.8):
            step.append([wheel, "1", "%.4f" % t_s, "%.2f" % rpm, ""])
    dump("step_response.csv", "wheel,trial,t_s,rpm,note", step)
    dump("summary.csv", "key,value,unit,note",
         [["start_voltage_left_v", "1.3", "V", ""],
          ["start_voltage_right_v", "1.2", "V", ""]])


class SessionEndToEnd(unittest.TestCase):
    def test_analyze_session_and_profile_snippet(self):
        with tempfile.TemporaryDirectory() as root:
            write_session(root)
            report = analyze_session(root)
            left = report["wheels"]["left"]
            self.assertAlmostEqual(55.0 / 52.5, left["gain"])
            self.assertAlmostEqual(
                0.12, left["step_response"]["time_constant_s"], delta=0.01)
            self.assertEqual("ok", left["stall"]["oq09"])
            snippet = profile_snippet(report)
            self.assertIn("wheels:", snippet)
            self.assertIn("gain: 1.0476", snippet)
            self.assertIn("time_constant_s:", snippet)

    def test_cli_writes_outputs(self):
        with tempfile.TemporaryDirectory() as root:
            write_session(root)
            out_json = os.path.join(root, "result.json")
            out_yaml = os.path.join(root, "snippet.yaml")
            rc = main([root, "--out", out_json, "--profile-out", out_yaml])
            self.assertEqual(0, rc)
            self.assertTrue(os.path.exists(out_json))
            self.assertTrue(os.path.exists(out_yaml))


if __name__ == "__main__":
    unittest.main()
