import contextlib
import csv
import io
import json
import math
import os
import tempfile
import unittest

from tools.mock_pico.mock_pico import HEADERS, make_mock, resolve_args, build_parser
from tools.sim_eval.eval_mock_odom import (
    ODOM_HEADER, load_params, main, ramp_tail, tail_distance, tolerance_for)

# Reference parameters of requirements 3.6, and the current ones of the repo.
REFERENCE = {"r": 0.0336, "b": 0.1287}
CURRENT = {"r": 0.0335915, "b": 0.12873}
REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PARAMS_SIM = os.path.join(REPO, "ros2_ws/src/ddr_base_driver/config/params_sim.yaml")
MOCK_PARAMS = os.path.join(REPO, "tools/mock_pico/mock_params.yaml")
ODOM_DT_NS, TRUTH_DT = 50_000_000, 0.02  # 20 Hz /odom, 50 Hz truth.csv
# yaw_source each condition must run with (requirements), written independently
YAW_SOURCE = {
    "ac-b-2-quantize-off": "encoder", "ac-b-2-quantize-on": "encoder",
    "ac-b-3-encoder-quantize-off": "encoder",
    "ac-b-3-encoder-quantize-on": "encoder", "ac-b-3-imu": "imu",
    "ac-b-3-gyro": "gyro", "ac-b-4-quantize-off": "encoder",
}


def write(path, text):
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    return path


def write_rows(path, header, rows):
    with open(path, "w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)


def write_params(directory, driver=None, mock=None):
    """Driver (nested) and mock (flat) parameter files; None drops a key."""
    d = {"wheel_radius": CURRENT["r"], "wheel_separation": CURRENT["b"],
         "encoder_slits": 20, "firmware_encoder_slits": 24,
         "odom_source": "encoder", "yaw_source": "encoder"}
    m = {"wheel_radius": CURRENT["r"], "wheel_separation": CURRENT["b"],
         "true_encoder_slits": 20, "true_encoder_gear_ratio": 1.0,
         "encoder_edges_per_slit": 1, "firmware_encoder_slits": 24,
         "target_rpm_max_fw": 50.0, "ramp_rpm_per_step": 5.0,
         "ctrl_period": 0.1, "quantize": "false"}
    d.update(driver or {})
    m.update(mock or {})
    driver_path = write(
        os.path.join(directory, "driver.yaml"),
        "base_driver:\n  ros__parameters:\n" + "".join(
            f"    {k}: {v}  # comment\n" for k, v in d.items() if v is not None))
    mock_path = write(
        os.path.join(directory, "mock.yaml"),
        "# mock\n" + "".join(
            f"{k}: {v}\n" for k, v in m.items() if v is not None))
    return driver_path, mock_path


def make_trial(directory, vel=(120, 120), true=0.546, odom=0.546,
               turn=False, enc_after=None, ramp_last=None, watchdog=False,
               stop=True, odom_rest=(1.0, 1.0), truth_rest=(1.0, 1.0)):
    """Consistent records of one run.

    The robot moves from rest to rest: straight along x by `true` / `odom`
    metres, or (turn=True) in place by `true` / `odom` radians. `enc_after`
    overrides the number of ENC lines after the stop command. `odom_rest` and
    `truth_rest` are the seconds spanned by the samples at rest at the start
    and the end.
    """
    os.makedirs(directory)
    r_ss = [abs(v) * 50.0 / 255.0 for v in vel]
    steps = max(math.ceil(x / 5.0) - 1 for x in r_ss)
    r_last = ramp_last or [max(x - 5.0 * (math.ceil(x / 5.0) - 1), 0.0)
                           for x in r_ss]

    def pose(total, fraction):
        if not turn:
            return (total * fraction, 0.0, 0.0)
        return (0.0, 0.0, total * fraction)

    def rest(seconds, dt):
        return round(seconds / dt) + 1

    fractions = [i / 20 for i in range(1, 20)]
    truth = [(pose(true, 0.0), (0.0, 0.0))] * rest(truth_rest[0], TRUTH_DT)
    truth += [(pose(true, f), r_ss) for f in fractions]
    truth += [(pose(true, 0.99), r_last)]
    truth += [(pose(true, 1.0), (0.0, 0.0))] * rest(truth_rest[1], TRUTH_DT)
    write_rows(
        os.path.join(directory, "truth.csv"), HEADERS["truth.csv"],
        [(100 + i * TRUTH_DT, i * TRUTH_DT, *p, 0.0, 0.0,
          "%.4f" % ramp[0], "%.4f" % ramp[1])
         for i, (p, ramp) in enumerate(truth)])

    odom_dt = ODOM_DT_NS / 1e9
    poses = [pose(odom, 0.0)] * rest(odom_rest[0], odom_dt)
    poses += [pose(odom, f) for f in fractions]
    poses += [pose(odom, 1.0)] * rest(odom_rest[1], odom_dt)
    write_rows(
        os.path.join(directory, "odom.csv"), ODOM_HEADER,
        [(*divmod(5000 * 10**9 + i * ODOM_DT_NS, 10**9), x, y,
          math.atan2(math.sin(a), math.cos(a)))
         for i, (x, y, a) in enumerate(poses)])

    command = "VEL %d %d" % vel
    proto = [(1.0, "rx", "VEL 0 0"), (1.1, "rx", command),
             (1.2, "tx", "ENC 5.00 5.00"), (1.3, "rx", command),
             (1.4, "tx", "ENC 23.53 23.53")]
    if stop:
        proto.append((2.0, "rx", "VEL 0 0"))
    count = steps if enc_after is None else enc_after
    for i in range(count):
        proto += [(2.1 + i / 10, "tx", "ENC 1.00 1.00"),
                  (2.1 + i / 10, "tx", "IMU 0.00 0.00 0.00 0.00 0.00 0.00"),
                  (2.1 + i / 10, "rx", "VEL 0 0")]
    write_rows(os.path.join(directory, "proto.csv"), HEADERS["proto.csv"], proto)
    events = [(0.5, "connect", "127.0.0.1:1")]
    if watchdog:
        events.append((3.0, "watchdog", "idle"))
    write_rows(os.path.join(directory, "events.csv"), HEADERS["events.csv"],
               events)
    return directory


def tail_m(vel, p_true=20, r=CURRENT["r"]):
    """delta_tail of requirements 3.6, written independently of the tool."""
    r_ss = abs(vel) * 50 / 255
    r_last = r_ss - 5 * (math.ceil(r_ss / 5) - 1)
    return 2 * math.pi * r / 60 * r_last * 24 / p_true * 0.1


def tail_rad(vel, r=CURRENT["r"], b=CURRENT["b"]):
    return 2 * tail_m(vel, r=r) / b


class Case(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.dir = temp.name
        self.count = 0

    def trial(self, **kwargs):
        self.count += 1
        return make_trial(os.path.join(self.dir, f"t{self.count}"), **kwargs)

    def run_tool(self, condition, trials, driver=None, mock=None):
        """Returns (exit code, JSON result or None, stdout + stderr)."""
        quantize = "true" if condition.endswith("quantize-on") else "false"
        driver_path, mock_path = write_params(
            self.dir, {"yaw_source": YAW_SOURCE[condition], **(driver or {})},
            {"quantize": quantize, **(mock or {})})
        out = os.path.join(self.dir, "result.json")
        if os.path.exists(out):
            os.remove(out)
        text = io.StringIO()
        with contextlib.redirect_stdout(text), contextlib.redirect_stderr(text):
            code = main(["--condition", condition, "--driver-params",
                         driver_path, "--mock-params", mock_path,
                         "--out", out, *trials])
        result = None
        if os.path.exists(out):
            with open(out, encoding="utf-8") as f:
                result = json.load(f)
        return code, result, text.getvalue()

    def three(self, condition, params=None, **kwargs):
        return self.run_tool(condition, [self.trial(**kwargs) for _ in range(3)],
                             **(params or {}))


class ReferenceValues(Case):
    def values(self, vel, r):
        driver, mock = load_params(*write_params(
            self.dir, {"wheel_radius": r}, {"wheel_radius": r}))
        r_ss, r_last, count = ramp_tail(vel, mock)
        return r_ss, r_last, count, tail_distance(r_last, mock), driver, mock

    def test_straight_vel_120(self):
        r_ss, r_last, count, tail, driver, mock = self.values(120, REFERENCE["r"])
        self.assertAlmostEqual(23.53, r_ss, places=2)
        self.assertAlmostEqual(3.53, r_last, places=2)
        self.assertEqual(4, count)
        self.assertAlmostEqual(1.49, tail * 1000, places=2)
        tolerance = tolerance_for("ac-b-2-quantize-off", 0.546, driver, mock)
        self.assertAlmostEqual(1.09, tolerance * 1000, places=2)

    def test_turn_vel_38(self):
        r_ss, r_last, count, tail, driver, mock = self.values(38, REFERENCE["r"])
        self.assertAlmostEqual(7.45, r_ss, places=2)
        self.assertAlmostEqual(2.45, r_last, places=2)
        self.assertEqual(1, count)
        self.assertAlmostEqual(
            0.92, math.degrees(2 * tail / REFERENCE["b"]), places=2)
        # The requirements quote 0.73 deg for their reference run, which is
        # 0.2% of that run's actual |Delta_true|. 0.2% of exactly 2*pi is
        # 0.72 deg. The tolerance follows the given Delta_true; nothing is fixed.
        for delta_true in (2 * math.pi, math.radians(365.0), -math.pi):
            self.assertAlmostEqual(
                0.002 * abs(delta_true),
                tolerance_for("ac-b-3-encoder-quantize-off", delta_true,
                              driver, mock))
        self.assertAlmostEqual(
            0.72, math.degrees(tolerance_for(
                "ac-b-3-encoder-quantize-off", 2 * math.pi, driver, mock)))

    def test_current_parameters_follow_the_formulas(self):
        _, _, _, tail, driver, mock = self.values(120, CURRENT["r"])
        self.assertAlmostEqual(tail_m(120), tail, places=12)
        self.assertAlmostEqual(1.48985, tail * 1000, places=4)
        self.assertAlmostEqual(0.920984, math.degrees(tail_rad(38)), places=5)
        step = 2 * math.pi * 0.0335915 / 20
        self.assertAlmostEqual(
            step + 0.002 * 0.546,
            tolerance_for("ac-b-2-quantize-on", 0.546, driver, mock))
        self.assertAlmostEqual(
            2 * step / 0.12873 + 0.002 * 6.0,
            tolerance_for("ac-b-3-encoder-quantize-on", 6.0, driver, mock))

    def test_exact_multiple_of_ramp_step(self):
        _, mock = load_params(*write_params(self.dir))
        self.assertEqual((10.0, 5.0, 1), ramp_tail(51, mock))

    def test_matches_the_mock_ramp(self):
        for vel in (38, 51, 120, 255):
            args, _ = resolve_args(build_parser(), [])
            mock = make_mock(args, 0.0)
            mock.wheel.set_target(vel, vel, 0.0)
            for _ in range(20):
                mock.wheel.step()
            mock.wheel.set_target(0, 0, 0.0)
            ramps = []
            while mock.wheel.step():
                ramps.append(mock.wheel.ramp[0])
            _, params = load_params(PARAMS_SIM, MOCK_PARAMS)
            _, r_last, count = ramp_tail(vel, params)
            self.assertEqual(count, len(ramps))
            self.assertAlmostEqual(r_last, ramps[-1])

    def test_repo_parameter_files_load(self):
        driver, mock = load_params(PARAMS_SIM, MOCK_PARAMS)
        self.assertEqual(20, driver["P"])
        self.assertEqual("encoder", driver["odom_source"])
        self.assertEqual(0.1, driver["encoder_period_sec"])
        self.assertEqual(20, mock["P"])
        self.assertIs(False, mock["quantize"])

    def test_pulses_per_rev_overrides_the_product(self):
        driver, _ = load_params(*write_params(
            self.dir, {"encoder_pulses_per_rev": 40, "encoder_gear_ratio": 3}))
        self.assertEqual(40, driver["P"])


class StraightAcB2(Case):
    expected = 0.546 - tail_m(120)
    tolerance = 0.002 * 0.546

    def test_quantize_off_boundary(self):
        for sign in (1, -1):
            inside = self.expected + sign * (self.tolerance - 1e-6)
            outside = self.expected + sign * (self.tolerance + 1e-6)
            code, result, _ = self.three("ac-b-2-quantize-off", odom=inside)
            self.assertEqual((0, "PASS"), (code, result["verdict"]))
            code, result, _ = self.three("ac-b-2-quantize-off", odom=outside)
            self.assertEqual((1, "FAIL"), (code, result["verdict"]))

    def test_quantize_on_adds_one_pulse(self):
        allowance = 2 * math.pi * CURRENT["r"] / 20 + self.tolerance
        odom = self.expected - allowance + 1e-6
        self.assertEqual(0, self.three("ac-b-2-quantize-on", odom=odom)[0])
        self.assertEqual(1, self.three("ac-b-2-quantize-off", odom=odom)[0])
        self.assertEqual(
            1, self.three("ac-b-2-quantize-on", odom=odom - 2e-6)[0])

    def test_lateral_deviation_is_not_judged(self):
        trials = [self.trial(odom=self.expected) for _ in range(3)]
        for trial in trials:
            # same endpoint distance, rotated 90 degrees
            with open(os.path.join(trial, "odom.csv"), encoding="utf-8") as f:
                rows = list(csv.reader(f))[1:]
            write_rows(os.path.join(trial, "odom.csv"), ODOM_HEADER,
                       [(s, n, y, x, a) for s, n, x, y, a in rows])
        self.assertEqual(0, self.run_tool("ac-b-2-quantize-off", trials)[0])


class TurnAcB3(Case):
    true = 2 * math.pi
    vel = (-38, 38)

    def turn(self, condition, sign, odom_delta):
        vel = (-38 * sign, 38 * sign)
        return self.three(condition, turn=True, vel=vel, true=sign * self.true,
                          odom=odom_delta)

    def test_encoder_signed_error_both_directions(self):
        tolerance = 0.002 * self.true
        for sign in (1, -1):
            expected = sign * (self.true - tail_rad(38))
            for error in (tolerance - 1e-5, -tolerance + 1e-5):
                code, result, _ = self.turn(
                    "ac-b-3-encoder-quantize-off", sign, expected + sign * error)
                self.assertEqual(0, code)
                self.assertAlmostEqual(
                    math.degrees(error), result["trials"][0]["error"])
            code, result, _ = self.turn(
                "ac-b-3-encoder-quantize-off", sign,
                expected - sign * (tolerance + 1e-5))
            self.assertEqual(1, code)
            self.assertLess(result["trials"][0]["error"], 0)

    def test_encoder_quantize_on(self):
        allowance = (2 * 2 * math.pi * CURRENT["r"] / (20 * CURRENT["b"])
                     + 0.002 * self.true)
        expected = self.true - tail_rad(38)
        condition = "ac-b-3-encoder-quantize-on"
        self.assertEqual(0, self.turn(condition, 1, expected + allowance - 1e-5)[0])
        self.assertEqual(1, self.turn(condition, 1, expected + allowance + 1e-5)[0])

    def test_imu_and_gyro_limits(self):
        for condition, limit in (("ac-b-3-imu", 1.0), ("ac-b-3-gyro", 2.0)):
            for sign in (1, -1):
                for error in (limit - 0.001, -limit + 0.001):
                    odom = sign * self.true + math.radians(error)
                    self.assertEqual(0, self.turn(condition, sign, odom)[0])
                odom = sign * self.true + math.radians(limit + 0.001)
                self.assertEqual(1, self.turn(condition, sign, odom)[0])

    def test_imu_and_gyro_record_either_quantize(self):
        for condition in ("ac-b-3-imu", "ac-b-3-gyro"):
            for text, value in (("true", True), ("false", False)):
                code, result, _ = self.three(
                    condition, params={"mock": {"quantize": text}}, turn=True,
                    vel=self.vel, true=self.true, odom=self.true)
                self.assertEqual(0, code)
                self.assertIs(value, result["mock_params"]["quantize"])

    def test_odom_yaw_is_unwrapped_across_pi(self):
        # odom.csv holds wrapped yaw; a turn of more than one revolution
        delta = math.radians(400)
        code, result, _ = self.three("ac-b-3-imu", turn=True, vel=self.vel,
                                     true=delta, odom=delta)
        self.assertEqual(0, code)
        self.assertAlmostEqual(400.0, result["trials"][0]["measured"])

    def test_truth_yaw_is_used_as_recorded(self):
        # truth.csv yaw is already unwrapped: a step above pi must not be folded
        delta = math.radians(400)
        trial = self.trial(turn=True, vel=self.vel, true=delta, odom=delta)
        path = os.path.join(trial, "truth.csv")
        with open(path, encoding="utf-8") as f:
            rows = list(csv.reader(f))
        kept = [r for r in rows[1:]
                if float(r[4]) in (0.0, delta) or float(r[4]) == delta * 0.99]
        write_rows(path, rows[0], kept)
        _, result, _ = self.run_tool("ac-b-3-imu", [trial])
        self.assertAlmostEqual(400.0, result["trials"][0]["delta_true_deg"])


class ScaleAcB4(Case):
    params = {"mock": {"true_encoder_slits": 24}}

    def test_ratio(self):
        ratio = 24 / 20 * (1 - tail_m(120, p_true=24) / 0.546)
        for factor, code in ((1.0019, 0), (0.9981, 0), (1.0021, 1), (0.9979, 1)):
            got, result, _ = self.three("ac-b-4-quantize-off", params=self.params,
                                        odom=0.546 * ratio * factor)
            self.assertEqual(code, got, factor)
        self.assertAlmostEqual(ratio, result["trials"][0]["expected"])
        self.assertAlmostEqual(0.002 * ratio, result["trials"][0]["tolerance"])


class InvalidTrials(Case):
    good = 0.546 - tail_m(120)

    def reasons(self, **kwargs):
        kwargs.setdefault("odom", self.good)
        code, result, text = self.run_tool(
            "ac-b-2-quantize-off", [self.trial(**kwargs)])
        self.assertEqual((1, "INCOMPLETE"), (code, result["verdict"]))
        trial = result["trials"][0]
        self.assertFalse(trial["valid"])
        self.assertIsNone(trial["within_limit"])
        self.assertIn("INVALID", text)
        return " / ".join(trial["invalid_reasons"])

    def test_watchdog(self):
        self.assertIn("watchdog", self.reasons(watchdog=True))

    def test_enc_count_too_few_or_too_many(self):
        for count in (3, 5):
            self.assertIn("ENC", self.reasons(enc_after=count))

    def test_r_last_mismatch_per_wheel(self):
        r_last = 120 * 50 / 255 - 20
        for ramp in ([r_last + 0.02, r_last], [r_last, r_last - 0.02]):
            self.assertIn("R_last", self.reasons(ramp_last=ramp))

    def test_single_sample_at_an_end(self):
        for rest in ((0.0, 1.0), (1.0, 0.0)):
            self.assertIn("odom: not stationary", self.reasons(odom_rest=rest))
            self.assertIn("truth: not stationary", self.reasons(truth_rest=rest))

    def test_short_stationary_span(self):
        # several identical samples, but less than 0.5 s in the series' time
        for rest in ((0.45, 1.0), (1.0, 0.45)):
            self.assertIn("odom: not stationary", self.reasons(odom_rest=rest))
        for rest in ((0.48, 1.0), (1.0, 0.48)):
            self.assertIn("truth: not stationary", self.reasons(truth_rest=rest))

    def test_stationary_span_of_half_a_second_is_enough(self):
        trial = self.trial(odom=self.good, odom_rest=(0.5, 0.5),
                           truth_rest=(0.5, 0.5))
        _, result, _ = self.run_tool("ac-b-2-quantize-off", [trial])
        self.assertTrue(result["trials"][0]["valid"],
                        result["trials"][0]["invalid_reasons"])

    def end_stamps(self, offsets_ms):
        """A good trial whose final odom pose has these stamps after arrival."""
        trial = self.trial(odom=self.good, odom_rest=(1.0, 0.0))
        path = os.path.join(trial, "odom.csv")
        with open(path, encoding="utf-8") as f:
            rows = list(csv.reader(f))
        last = rows.pop()
        start = int(last[0]) * 10**9 + int(last[1])
        rows += [[*divmod(start + ms * 10**6, 10**9), *last[2:]]
                 for ms in offsets_ms]
        write_rows(path, rows[0], rows[1:])
        return self.run_tool("ac-b-2-quantize-off", [trial])[1]["trials"][0]

    def test_driver_stamps_after_the_stop(self):
        # FR-B-12: the last ENC stamp repeats until the encoder timeout, then
        # the stamp follows the clock
        normal = [0] * 6 + list(range(300, 1001, 50))
        self.assertTrue(self.end_stamps(normal)["valid"])
        # cropped before the timeout: many samples, no time span
        self.assertFalse(self.end_stamps([0] * 6)["valid"])

    def test_no_true_motion(self):
        self.assertIn("truth: pose is constant", self.reasons(true=0.0))

    def test_short_constant_odom_is_invalid(self):
        trial = self.trial(odom=self.good)
        path = os.path.join(trial, "odom.csv")
        with open(path, encoding="utf-8") as f:
            rows = list(csv.reader(f))
        write_rows(path, rows[0], rows[1:5])
        _, result, _ = self.run_tool("ac-b-2-quantize-off", [trial])
        self.assertFalse(result["trials"][0]["valid"])

    def test_truth_ramp_not_zero_at_end(self):
        trial = self.trial(odom=self.good)
        path = os.path.join(trial, "truth.csv")
        with open(path, encoding="utf-8") as f:
            rows = list(csv.reader(f))
        rows[-1][-1] = "1.0000"
        write_rows(path, rows[0], rows[1:])
        _, result, _ = self.run_tool("ac-b-2-quantize-off", [trial])
        self.assertIn("ramp", " ".join(result["trials"][0]["invalid_reasons"]))

    def test_no_stop_command(self):
        self.assertIn("stop", self.reasons(stop=False, enc_after=0))

    def test_wrong_vel_shape(self):
        self.assertIn("VEL", self.reasons(vel=(120, -120)))
        self.assertIn("VEL", self.reasons(vel=(120, 100)))
        _, result, _ = self.run_tool(
            "ac-b-3-imu", [self.trial(turn=True, vel=(38, 38), true=6, odom=6)])
        self.assertFalse(result["trials"][0]["valid"])

    def test_no_vel_command(self):
        self.assertIn("non-zero VEL", self.reasons(vel=(0, 0), ramp_last=[0, 0]))

    def reasons_with_proto(self, edit):
        """Reasons of a good trial after edit(rows) changed its proto.csv."""
        trial = self.trial(odom=self.good)
        path = os.path.join(trial, "proto.csv")
        with open(path, encoding="utf-8") as f:
            rows = list(csv.reader(f))
        edit(rows)
        write_rows(path, rows[0], rows[1:])
        _, result, _ = self.run_tool("ac-b-2-quantize-off", [trial])
        self.assertFalse(result["trials"][0]["valid"])
        return " / ".join(result["trials"][0]["invalid_reasons"])

    def test_different_non_zero_vel_values(self):
        def edit(rows):
            # an earlier, different command; the last one stays VEL 120 120
            rows.insert(2, ["1.05", "rx", "VEL 100 100"])

        self.assertIn("different non-zero VEL", self.reasons_with_proto(edit))

    def test_non_zero_vel_again_after_the_stop(self):
        def edit(rows):
            # same command again, then a second stop with the expected ENC lines
            stop = rows.index(["2.0", "rx", "VEL 0 0"])
            rows.extend([["3.0", "rx", "VEL 120 120"]] + rows[stop:])

        self.assertIn("again after the stop", self.reasons_with_proto(edit))

    def test_stop_boundary_is_decided_by_record_order(self):
        def run(move_enc_before_stop):
            trial = self.trial(odom=self.good)
            path = os.path.join(trial, "proto.csv")
            with open(path, encoding="utf-8") as f:
                rows = list(csv.reader(f))
            stop = rows.index(["2.0", "rx", "VEL 0 0"])
            rows[stop + 1][0] = rows[stop][0]  # same t_mono as the stop
            if move_enc_before_stop:
                rows[stop], rows[stop + 1] = rows[stop + 1], rows[stop]
            write_rows(path, rows[0], rows[1:])
            return self.run_tool("ac-b-2-quantize-off", [trial])[1]["trials"][0]

        after = run(False)
        self.assertEqual((True, 4), (after["valid"], after["enc_after_stop"]))
        before = run(True)
        self.assertEqual((False, 3), (before["valid"], before["enc_after_stop"]))


class Verdict(Case):
    good = 0.546 - tail_m(120)

    def run_mix(self, *kinds):
        options = {"good": {"odom": self.good}, "bad": {"odom": 0.5},
                   "invalid": {"odom": self.good, "watchdog": True}}
        return self.run_tool("ac-b-2-quantize-off",
                             [self.trial(**options[k]) for k in kinds])

    def test_two_valid_is_incomplete(self):
        code, result, text = self.run_mix("good", "good", "invalid")
        self.assertEqual((1, "INCOMPLETE"), (code, result["verdict"]))
        self.assertIn("2 valid", text)

    def test_three_valid_pass_keeps_the_invalid_one(self):
        code, result, _ = self.run_mix("good", "good", "invalid", "good")
        self.assertEqual((0, "PASS"), (code, result["verdict"]))
        self.assertEqual({"total": 4, "valid": 3, "invalid": 1, "failed": 0},
                         result["counts"])
        self.assertTrue(result["trials"][2]["invalid_reasons"])

    def test_one_failed_valid_trial_fails(self):
        self.assertEqual("FAIL", self.run_mix("good", "good", "good", "bad")[1]["verdict"])
        self.assertEqual("FAIL", self.run_mix("bad")[1]["verdict"])

    def test_frozen_odom_is_a_valid_failure(self):
        code, result, _ = self.run_tool(
            "ac-b-2-quantize-off", [self.trial(odom=0.0)])
        self.assertEqual((1, "FAIL"), (code, result["verdict"]))
        trial = result["trials"][0]
        self.assertEqual((True, False), (trial["valid"], trial["within_limit"]))
        self.assertEqual(0.0, trial["measured"])

    def test_three_good_and_one_frozen_fails(self):
        trials = [self.trial(odom=self.good) for _ in range(3)]
        trials.append(self.trial(odom=0.0))
        code, result, _ = self.run_tool("ac-b-2-quantize-off", trials)
        self.assertEqual((1, "FAIL"), (code, result["verdict"]))
        self.assertEqual({"total": 4, "valid": 4, "invalid": 0, "failed": 1},
                         result["counts"])

    def test_json_keeps_audit_numbers(self):
        _, result, _ = self.run_mix("good")
        self.assertIn("Mock-only", result["scope"])
        trial = result["trials"][0]
        self.assertEqual([120, 120], trial["vel"])
        for key in ("r_ss_rpm", "r_last_rpm_vel", "r_last_rpm_truth",
                    "delta_tail_m"):
            self.assertEqual(2, len(trial[key]), key)
        self.assertEqual(4, trial["enc_after_stop_expected"])
        self.assertEqual(4, trial["enc_after_stop"])
        self.assertAlmostEqual(0.546, trial["d_true_m"])
        self.assertAlmostEqual(self.good, trial["d_odom_m"])
        self.assertAlmostEqual(self.good, trial["expected"])
        self.assertAlmostEqual(0.001092, trial["tolerance"])
        self.assertAlmostEqual(0.0, trial["error"])
        self.assertEqual(20, result["driver_params"]["P"])


class InputErrors(Case):
    def assert_input_error(self, needle, condition="ac-b-2-quantize-off",
                           driver=None, mock=None):
        code, result, text = self.run_tool(
            condition, [self.trial()], driver=driver, mock=mock)
        self.assertEqual((2, None), (code, result), text)
        self.assertIn(needle, text)

    def test_parameter_mismatches(self):
        self.assert_input_error("firmware_encoder_slits",
                                driver={"firmware_encoder_slits": 20})
        self.assert_input_error("ctrl_period", driver={"encoder_period_sec": 0.2})
        self.assert_input_error("wheel_radius", driver={"wheel_radius": 0.034})
        self.assert_input_error("wheel_radius", driver={"wheel_radius_left": 0.034})
        self.assert_input_error("wheel_separation",
                                driver={"wheel_separation": 0.13})
        self.assert_input_error("P_true", mock={"true_encoder_slits": 24})

    def test_odom_source_command_is_rejected(self):
        self.assert_input_error("odom_source must be encoder",
                                driver={"odom_source": "command"})

    def test_odom_source_missing_is_rejected(self):
        self.assert_input_error("node default is command",
                                driver={"odom_source": None})

    def test_odom_source_may_be_quoted(self):
        driver, _ = load_params(*write_params(
            self.dir, {"odom_source": "'encoder'"}))
        self.assertEqual("encoder", driver["odom_source"])

    def test_yaw_source_must_match_the_condition(self):
        for condition, wanted in YAW_SOURCE.items():
            mock = ({"true_encoder_slits": 24} if "ac-b-4" in condition else None)
            for other in {"encoder", "imu", "gyro"} - {wanted}:
                self.assert_input_error(f"yaw_source: {wanted}", condition,
                                        driver={"yaw_source": other}, mock=mock)
            self.assert_input_error("yaw_source", condition,
                                    driver={"yaw_source": None}, mock=mock)

    def test_quantize_is_required(self):
        for condition in YAW_SOURCE:
            self.assert_input_error("missing parameter quantize", condition,
                                    mock={"quantize": None})

    def test_firmware_constants_are_fixed(self):
        # consistent between driver and mock, but not the firmware's value
        self.assert_input_error(
            "firmware_encoder_slits = 24",
            driver={"firmware_encoder_slits": 20},
            mock={"firmware_encoder_slits": 20})
        self.assert_input_error("target_rpm_max_fw = 50",
                                mock={"target_rpm_max_fw": 60})
        self.assert_input_error("ramp_rpm_per_step = 5",
                                mock={"ramp_rpm_per_step": 4})
        self.assert_input_error(
            "ctrl_period = 0.1", driver={"encoder_period_sec": 0.2},
            mock={"ctrl_period": 0.2})

    def test_out_must_not_be_an_input(self):
        trial = self.trial()
        driver, mock = write_params(self.dir)
        inputs = [driver, mock] + [
            os.path.join(trial, name) for name in
            ("odom.csv", "truth.csv", "proto.csv", "events.csv")]
        symlink = os.path.join(self.dir, "symlink.json")
        os.symlink(inputs[2], symlink)
        hardlink = os.path.join(self.dir, "hardlink.json")
        os.link(inputs[3], hardlink)
        dotted = os.path.join(trial, ".", "proto.csv")
        for out in inputs + [symlink, hardlink, dotted]:
            with open(out, "rb") as f:
                before = f.read()
            text = io.StringIO()
            with contextlib.redirect_stderr(text):
                code = main(["--condition", "ac-b-2-quantize-off",
                             "--driver-params", driver, "--mock-params", mock,
                             "--out", out, trial])
            self.assertEqual(2, code, out)
            self.assertIn("--out", text.getvalue())
            with open(out, "rb") as f:
                self.assertEqual(before, f.read(), out)

    def test_ac_b_4_needs_24_true_and_20_driver(self):
        self.assert_input_error("P_true", "ac-b-4-quantize-off")
        self.assert_input_error(
            "P_true", "ac-b-4-quantize-off", driver={"encoder_slits": 24},
            mock={"true_encoder_slits": 24})

    def test_quantize_must_agree(self):
        self.assert_input_error("quantize", mock={"quantize": "true"})
        self.assert_input_error("quantize", "ac-b-2-quantize-on",
                                mock={"quantize": "false"})

    def test_bad_parameter_files(self):
        self.assert_input_error("wheel_radius", mock={"wheel_radius": None})
        self.assert_input_error("wheel_radius", mock={"wheel_radius": "abc"})
        self.assert_input_error("ctrl_period", mock={"ctrl_period": 0})
        driver, mock = write_params(self.dir)
        with open(mock, "a", encoding="utf-8") as f:
            f.write("ctrl_period: 0.1\n")
        with self.assertRaisesRegex(ValueError, "more than once"):
            load_params(driver, mock)

    def check_files(self, trials):
        code, result, text = self.run_tool("ac-b-2-quantize-off", trials)
        self.assertEqual((2, None), (code, result), text)
        return text

    def test_record_truth_format_is_rejected(self):
        trial = self.trial()
        write(os.path.join(trial, "truth.csv"), "sec,nanosec,x,y,yaw\n1,0,0,0,0\n")
        self.assertIn("t_virt", self.check_files([trial]))

    def test_t_virt_must_not_decrease(self):
        trial = self.trial()
        with open(os.path.join(trial, "truth.csv"), "a", encoding="utf-8") as f:
            f.write("200,0.0,0.546,0,0,0,0,0,0\n")
        self.assertIn("t_virt", self.check_files([trial]))

    def test_missing_or_broken_file(self):
        trial = self.trial()
        with open(os.path.join(trial, "odom.csv"), "a", encoding="utf-8") as f:
            f.write("9999,0,nan,0,0\n")
        self.check_files([trial])
        os.remove(os.path.join(trial, "odom.csv"))
        self.check_files([trial])

    def test_same_trial_twice_is_rejected(self):
        trial = self.trial()
        self.assertIn("twice", self.check_files([trial, trial + "/", trial]))

    def test_usage_error(self):
        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit) as caught:
                main(["--condition", "ac-b-9"])
        self.assertEqual(2, caught.exception.code)


if __name__ == "__main__":
    unittest.main()
