"""Judge mock odometry trials against AC-B-2..4 (Issue #358).

SCOPE: Mock-only calculation check. Not to be reused for Unity S01-S04,
mapping/arrival, or real-robot criteria.

Source: requirements document v1.3.24 sections 1 and 3.6 (kept outside this
repository), adopted as one set. This path is separate from eval_odom.py:
it compares stationary endpoints instead of time-matched samples (mock truth
is on t_virt from 0, /odom is on ROS time, so the origins differ).

    python3 -m tools.sim_eval.eval_mock_odom --condition ac-b-2-quantize-off \\
        --driver-params params_sim.yaml --mock-params mock_params.yaml \\
        run1 run2 run3 [--out result.json]

Each trial directory holds odom.csv (record_odom.py) and the mock_pico run
logs truth.csv, proto.csv and events.csv. The two parameter files must be the
EFFECTIVE parameters of the runs: they are the only record of them. The driver
must have odom_source: encoder (a missing key is an input error, because the
node default is command) and the condition's yaw_source: encoder for AC-B-2,
AC-B-4 and ac-b-3-encoder-*, imu for ac-b-3-imu, gyro for ac-b-3-gyro. The
mock file must have quantize; for imu/gyro either value is accepted and
recorded. The firmware-derived constants (requirements section 1) are fixed:
firmware_encoder_slits 24, target_rpm_max_fw 50, ramp_rpm_per_step 5,
ctrl_period 0.1.

Endpoints: start = first sample, end = last sample. Both the leading and the
trailing run of identical poses (x, y, yaw as recorded, within 1e-12) need at
least 2 samples spanning at least 0.5 s in the series' own time (odom stamps,
truth t_virt), so record at least 1 s at rest at both ends. The driver stamps
keep advancing at rest (FR-B-12): the final pose first carries the last ENC
stamp and then, after the encoder timeout, the current time. The first and
last truth rampL/rampR must be 0. A constant truth series (no true motion) is
invalid. A constant odom series that spans at least 0.5 s is NOT invalid: a
frozen odometry is judged on its measured value and fails. d is the distance
between the start and end positions; Delta is the change of the yaw (odom yaw
is unwrapped here, truth yaw_unwrapped is used as recorded).

Tail: the mock never reports the last ramp-down period, so the odometry is
expected to fall short of the truth by it. From the last non-zero VEL sent:
    R_ss   = |VEL| * target_rpm_max_fw / 255
    R_last = R_ss - ramp_step * (ceil(R_ss / ramp_step) - 1)
    delta_tail       = 2*pi*r_true/60 * R_last * F/P_true * ctrl_period
    delta_theta_tail = (delta_tail_L + delta_tail_R) / b_true

Criteria (r, P, b below are the DRIVER parameters; AC-B-2 and AC-B-4 need
VEL left == right != 0, AC-B-3 needs left == -right != 0):
    ac-b-2: |d_odom - (d_true - delta_tail)| <= 0.2% d_true,
            plus 2*pi*r/P with quantize on. Lateral deviation is not judged.
    ac-b-3-encoder: e = sign(Delta_true) * (Delta_odom - Delta_exp), where
            Delta_exp = Delta_true - sign(Delta_true) * delta_theta_tail;
            |e| <= 0.2% |Delta_true|, plus 2 * 2*pi*r/(P*b) with quantize on.
    ac-b-3-imu / ac-b-3-gyro: |Delta_odom - Delta_true| <= 1 deg / 2 deg.
    ac-b-4 (true slits 24, driver 20, quantize off): d_odom / d_true within
            relative 0.2% of P_true/P * (1 - delta_tail / d_true).

Stop boundary: proto.csv has no control step, so the order of its rows
decides. The stop command is the first rx "VEL 0 0" after the last non-zero
VEL; ENC tx rows after it count as after-stop, rows before it do not (t_mono
is not compared). The mock logs an rx line when it applies the command, and
logs any ENC of a control cycle that reflected the stop after it. This matches
requirements v1.3.23: ENC in the same step as the stop counts as after-stop.
An ENC tx row is written once the line is sent, so if a blocked TCP send ever
moves an ENC row across the stop row, the count no longer matches, the trial
is INVALID and it is rerun. This is conservative, by design.

Command sequence: the received VEL lines must form one constant motion
segment (zeros, then one repeated identical non-zero VEL, then zeros), since
the tail and ENC count formulas assume that single command.

A trial is INVALID (kept in the report with its reasons) on any watchdog
event, a different non-zero VEL value, a non-zero VEL after the stop, an after-stop ENC count other than ceil(R_ss/ramp_step) - 1, a truth
rampL/rampR last non-zero value more than 0.01 rpm from R_last, missing
stationary endpoints, no stop command, or the wrong VEL shape.
Verdict: FAIL if any valid trial is out of limits; else PASS with at least 3
valid trials, otherwise INCOMPLETE.

Not checkable from the logs, so confirm it separately: that the driver build
integrates with a fixed dt (FR-B-4).

--out must not be one of the input files.

Exits 0 (PASS), 1 (FAIL or INCOMPLETE) or 2 (usage or input error).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import sys

from tools.mock_pico.mock_pico import HEADERS
from tools.mock_pico.protocol import parse_vel
from tools.sim_eval.eval_odom import stamp_to_seconds, unwrap_angles

SCOPE = ("Mock-only calculation check. Not to be reused for Unity S01-S04, "
         "mapping/arrival, or real-robot criteria.")
NOT_CHECKED = ["driver integrates with a fixed dt (FR-B-4)"]
# condition -> (kind, quantize setting it names, or None)
CONDITIONS = {
    "ac-b-2-quantize-off": ("straight", False),
    "ac-b-2-quantize-on": ("straight", True),
    "ac-b-3-encoder-quantize-off": ("encoder-turn", False),
    "ac-b-3-encoder-quantize-on": ("encoder-turn", True),
    "ac-b-3-imu": ("imu-turn", None),
    "ac-b-3-gyro": ("gyro-turn", None),
    "ac-b-4-quantize-off": ("scale", False),
}
YAW_SOURCE = {"straight": "encoder", "scale": "encoder",
              "encoder-turn": "encoder", "imu-turn": "imu",
              "gyro-turn": "gyro"}
# mock keys fixed by the firmware (requirements section 1)
FIRMWARE_CONSTANTS = {"firmware_encoder_slits": 24.0,
                      "target_rpm_max_fw": 50.0,
                      "ramp_rpm_per_step": 5.0, "ctrl_period": 0.1}
RELATIVE_LIMIT = 0.002  # 0.2%
HEADING_LIMIT = {"imu-turn": math.radians(1.0), "gyro-turn": math.radians(2.0)}
RAMP_MATCH_RPM = 0.01
SAME_POSE = 1e-12
MIN_REST_SEC = 0.5
TIME_EPS = 1e-6  # float error of stamps in seconds
TRIAL_FILES = ("odom.csv", "truth.csv", "proto.csv", "events.csv")
MIN_VALID_TRIALS = 3
ODOM_HEADER = ("sec", "nanosec", "x", "y", "yaw")

# Parameter keys: name -> default (None = required).
DRIVER_KEYS = {
    "wheel_radius": None, "wheel_separation": None,
    "wheel_radius_left": 0.0, "wheel_radius_right": 0.0,  # > 0 overrides
    "encoder_slits": None, "encoder_gear_ratio": 1.0,
    "encoder_edges_per_slit": 1.0, "encoder_pulses_per_rev": 0.0,
    "firmware_encoder_slits": None, "encoder_period_sec": 0.1,
    "odom_source": "command",  # string; the default is the node's
    "yaw_source": None,
}
STRING_KEYS = ("odom_source", "yaw_source")
MOCK_KEYS = {
    "wheel_radius": None, "wheel_separation": None,
    "true_encoder_slits": None, "true_encoder_gear_ratio": None,
    "encoder_edges_per_slit": None, "firmware_encoder_slits": None,
    "target_rpm_max_fw": None, "ramp_rpm_per_step": None, "ctrl_period": None,
}
MAY_BE_ZERO = ("wheel_radius_left", "wheel_radius_right",
               "encoder_pulses_per_rev")


def read_params(path, keys):
    """Read known scalar keys from a YAML file (a subset parser, no PyYAML).

    Only `key: value` lines are understood, at any indentation, with `#`
    comments stripped. Unknown keys are ignored; a known key given twice is
    an error. `quantize` (true/false) is read when present. `odom_source`
    and `yaw_source` are strings, with optional quotes; all other keys are
    numbers.
    """
    found = {}
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = re.sub(r"(^|\s)#.*", "", line.rstrip("\n"))
            match = re.match(r"\s*(\w+)\s*:\s*(.*?)\s*$", line)
            if not match or (match[1] not in keys and match[1] != "quantize"):
                continue
            key, text = match[1], match[2]
            if key in found:
                raise ValueError(f"{path}: {key} is given more than once")
            if key == "quantize":
                if text.lower() not in ("true", "false"):
                    raise ValueError(f"{path}: quantize must be true or false")
                found[key] = text.lower() == "true"
                continue
            if key in STRING_KEYS:
                found[key] = text.strip("'\"")
                continue
            try:
                value = float(text)
            except ValueError:
                raise ValueError(f"{path}: {key} is not a number: {text!r}")
            low_ok = value >= 0 if key in MAY_BE_ZERO else value > 0
            if not (math.isfinite(value) and low_ok):
                raise ValueError(f"{path}: {key} must be positive, got {text}")
            found[key] = value
    for key, default in keys.items():
        if key not in found:
            # the slit count is not needed when pulses per rev is given
            if key == "encoder_slits" and found.get("encoder_pulses_per_rev"):
                found[key] = 0.0
            elif default is None:
                raise ValueError(f"{path}: missing parameter {key}")
            else:
                found[key] = default
    return found


def load_params(driver_path, mock_path):
    """(driver, mock) parameters, each with its pulses per revolution "P"."""
    driver = read_params(driver_path, DRIVER_KEYS)
    driver["P"] = driver["encoder_pulses_per_rev"] or (
        driver["encoder_slits"] * driver["encoder_gear_ratio"]
        * driver["encoder_edges_per_slit"])
    mock = read_params(mock_path, MOCK_KEYS)
    mock["P"] = (mock["true_encoder_slits"] * mock["true_encoder_gear_ratio"]
                 * mock["encoder_edges_per_slit"])
    if "quantize" not in mock:
        raise ValueError(f"{mock_path}: missing parameter quantize")
    return driver, mock


def check_prerequisites(condition, driver, mock):
    """Raise ValueError when the parameters do not fit the condition."""
    kind, quantize = CONDITIONS[condition]

    def equal(label, a, b):
        if not math.isclose(a, b, rel_tol=1e-9):
            raise ValueError(f"{condition} needs {label}, got {a:g} and {b:g}")

    if driver["odom_source"] != "encoder":
        raise ValueError(
            f"driver odom_source must be encoder, got "
            f"{driver['odom_source']!r} (if the key is missing, the node "
            "default is command)")
    if driver["yaw_source"] != YAW_SOURCE[kind]:
        raise ValueError(f"{condition} needs driver yaw_source: "
                         f"{YAW_SOURCE[kind]}, got {driver['yaw_source']!r}")
    for key, value in FIRMWARE_CONSTANTS.items():
        equal(f"mock {key} = {value:g} (firmware constant)", mock[key], value)
    equal("firmware_encoder_slits driver == mock",
          driver["firmware_encoder_slits"], mock["firmware_encoder_slits"])
    equal("driver encoder_period_sec == mock ctrl_period",
          driver["encoder_period_sec"], mock["ctrl_period"])
    for key in ("wheel_radius", "wheel_radius_left", "wheel_radius_right"):
        equal(f"driver {key} == mock wheel_radius",
              driver[key] or driver["wheel_radius"], mock["wheel_radius"])
    equal("wheel_separation driver == mock",
          driver["wheel_separation"], mock["wheel_separation"])
    if kind == "scale":
        equal("mock P_true == 24", mock["P"], 24.0)
        equal("driver P == 20 (P_true is 24)", driver["P"], 20.0)
    else:
        equal("driver P == mock P_true", driver["P"], mock["P"])
    if quantize is not None and mock["quantize"] != quantize:
        raise ValueError(f"{condition} does not match mock quantize: "
                         f"{str(mock['quantize']).lower()}")


def ramp_tail(vel, mock):
    """(R_ss, R_last, after-stop ENC count) for one wheel's non-zero VEL."""
    step = mock["ramp_rpm_per_step"]
    r_ss = abs(vel) * mock["target_rpm_max_fw"] / 255.0
    count = math.ceil(r_ss / step - 1e-9) - 1
    return r_ss, r_ss - step * count, count


def tail_distance(r_last, mock):
    """delta_tail [m] of one wheel."""
    return (2.0 * math.pi * mock["wheel_radius"] / 60.0 * r_last
            * mock["firmware_encoder_slits"] / mock["P"] * mock["ctrl_period"])


def tolerance_for(condition, true_value, driver, mock):
    """Tolerance of a straight [m] or turn [rad] condition (not AC-B-4)."""
    kind, quantize = CONDITIONS[condition]
    if kind in HEADING_LIMIT:
        return HEADING_LIMIT[kind]
    tolerance = RELATIVE_LIMIT * abs(true_value)
    if quantize:
        pulse = 2.0 * math.pi * driver["wheel_radius"] / driver["P"]
        if kind == "encoder-turn":
            pulse *= 2.0 / driver["wheel_separation"]
        tolerance += pulse
    return tolerance


def read_rows(path, header):
    """Data rows of a CSV with exactly this header, in file order."""
    with open(path, encoding="utf-8", newline="") as f:
        rows = list(csv.reader(f))
    if not rows or tuple(rows[0]) != tuple(header):
        raise ValueError(f"{path}: expected header {','.join(header)}")
    if any(len(row) != len(header) for row in rows[1:]):
        raise ValueError(f"{path}: a row has the wrong number of fields")
    return rows[1:]


def _numbers(path, row):
    values = [float(v) for v in row]
    if not all(map(math.isfinite, values)):
        raise ValueError(f"{path}: non-finite value in {','.join(row)}")
    return values


def load_trial(directory):
    """(odom, truth, proto, events); odom is time-sorted [(t, x, y, yaw)]."""
    path = os.path.join(directory, "odom.csv")
    odom = [_numbers(path, row) for row in read_rows(path, ODOM_HEADER)]
    odom = sorted(((stamp_to_seconds(s, n), x, y, yaw)
                   for s, n, x, y, yaw in odom), key=lambda row: row[0])
    path = os.path.join(directory, "truth.csv")
    truth = [_numbers(path, row)
             for row in read_rows(path, HEADERS["truth.csv"])]
    if any(b[1] < a[1] for a, b in zip(truth, truth[1:])):
        raise ValueError(f"{path}: t_virt goes backwards")
    proto = read_rows(os.path.join(directory, "proto.csv"),
                      HEADERS["proto.csv"])
    events = read_rows(os.path.join(directory, "events.csv"),
                       HEADERS["events.csv"])
    return odom, truth, proto, events


def parse_proto(proto):
    """(last non-zero VEL or None, ENC count after the stop or None,
    reasons why the VEL lines are not one constant motion segment)."""
    vel = None
    after_stop = None  # stays None until the stop command is seen
    values = []  # distinct non-zero VEL commands, in order of appearance
    resumed = False
    for _t, direction, line in proto:
        command = parse_vel(line) if direction == "rx" else None
        if command is not None and command != (0, 0):
            if command not in values:
                values.append(command)
            resumed = resumed or after_stop is not None
            vel, after_stop = command, None
        elif command == (0, 0) and vel is not None and after_stop is None:
            after_stop = 0
        elif (direction == "tx" and line.startswith("ENC ")
              and after_stop is not None):
            after_stop += 1
    problems = []
    if len(values) > 1:
        seen = ", ".join("VEL %d %d" % v for v in values)
        problems.append(f"different non-zero VEL values ({seen}); "
                        "one constant command is needed")
    if resumed:
        problems.append("non-zero VEL again after the stop; "
                        "one motion segment is needed")
    return vel, after_stop, problems


def endpoint_problem(times, poses, constant_ok=False):
    """Why the (x, y, yaw) series has no stationary endpoints, or None.

    With constant_ok, a series that never moves is one long stationary run.
    """
    def run_length(series):
        for i, pose in enumerate(series):
            if any(abs(a - b) > SAME_POSE for a, b in zip(pose, series[0])):
                return i
        return len(series)

    if not poses:
        return "no samples"
    head = run_length(poses)
    if head == len(poses) and not constant_ok:
        return "pose is constant over the whole series (no motion)"
    tail = run_length(poses[::-1])
    spans = (times[head - 1] - times[0], times[-1] - times[-tail])
    if min(head, tail) < 2 or min(spans) < MIN_REST_SEC - TIME_EPS:
        return ("not stationary at both ends (identical samples: "
                f"start {head} over {spans[0]:.3f} s, end {tail} over "
                f"{spans[1]:.3f} s; 2 over {MIN_REST_SEC} s needed)")
    return None


def evaluate_trial(directory, condition, driver, mock):
    """Audit record of one trial; within_limit is None when invalid."""
    kind = CONDITIONS[condition][0]
    odom, truth, proto, events = load_trial(directory)
    reasons = []
    result = {"directory": directory}

    watchdogs = sum(1 for row in events if row[1] == "watchdog")
    result["watchdog_events"] = watchdogs
    if watchdogs:
        reasons.append(f"{watchdogs} watchdog event(s)")

    odom_poses = [row[1:4] for row in odom]
    truth_poses = [row[2:5] for row in truth]
    for name, times, poses, constant_ok in (
            ("odom", [row[0] for row in odom], odom_poses, True),
            ("truth", [row[1] for row in truth], truth_poses, False)):
        problem = endpoint_problem(times, poses, constant_ok)
        if problem:
            reasons.append(f"{name}: {problem}")
    if truth and any(truth[0][7:9] + truth[-1][7:9]):
        reasons.append("truth: ramp is not 0 at the first and last sample")

    values = {}
    if odom and truth:
        for name, poses in (("odom", odom_poses), ("true", truth_poses)):
            start, end = poses[0], poses[-1]
            result[f"{name}_start"], result[f"{name}_end"] = start, end
            values[f"d_{name}"] = math.dist(start[:2], end[:2])
            yaws = [p[2] for p in poses]
            if name == "odom":  # truth yaw is recorded unwrapped
                yaws = unwrap_angles(yaws)
            values[f"delta_{name}"] = yaws[-1] - yaws[0]
            result[f"d_{name}_m"] = values[f"d_{name}"]
            result[f"delta_{name}_deg"] = math.degrees(values[f"delta_{name}"])

    vel, enc_after, sequence_problems = parse_proto(proto)
    reasons.extend(sequence_problems)
    result["vel"] = list(vel) if vel else None
    result["enc_after_stop"] = enc_after
    r_truth = [next((row[i] for row in reversed(truth) if row[i]), None)
               for i in (7, 8)]
    result["r_last_rpm_truth"] = r_truth
    shape_ok = False
    if vel is None:
        reasons.append("no non-zero VEL command")
    else:
        sign = -1 if kind.endswith("turn") else 1
        shape_ok = vel[0] != 0 and vel[0] == sign * vel[1]
        if not shape_ok:
            wanted = "left == -right" if sign < 0 else "left == right"
            reasons.append(f"VEL {vel[0]} {vel[1]}: {condition} needs "
                           f"{wanted} != 0")
        if enc_after is None:
            reasons.append("no stop command (VEL 0 0) after the last VEL")

    tails = None
    if shape_ok:
        ramps = [ramp_tail(v, mock) for v in vel]
        expected_count = ramps[0][2]
        tails = [tail_distance(r[1], mock) for r in ramps]
        result["r_ss_rpm"] = [r[0] for r in ramps]
        result["r_last_rpm_vel"] = [r[1] for r in ramps]
        result["delta_tail_m"] = tails
        result["delta_theta_tail_deg"] = math.degrees(
            sum(tails) / mock["wheel_separation"])
        result["enc_after_stop_expected"] = expected_count
        if enc_after is not None and enc_after != expected_count:
            reasons.append(f"{enc_after} ENC lines after the stop, "
                           f"expected {expected_count}")
        for side, ramp, seen in zip(("left", "right"), ramps, r_truth):
            if seen is None or abs(seen - ramp[1]) > RAMP_MATCH_RPM:
                reasons.append(f"{side} R_last mismatch: from VEL "
                               f"{ramp[1]:.4f} rpm, truth {seen}")

    within = None
    if tails and values:
        judged = judge(condition, values, tails, driver, mock)
        if judged is None:
            reasons.append("true motion is zero; nothing to compare")
        else:
            result.update(judged)
            within = abs(judged["error"]) <= judged["tolerance"]
    result["valid"] = not reasons
    result["invalid_reasons"] = reasons
    result["within_limit"] = within if not reasons else None
    return result


def judge(condition, values, tails, driver, mock):
    """measured / expected / tolerance / error of one trial, or None."""
    kind = CONDITIONS[condition][0]
    if kind in ("straight", "scale"):
        d_true, d_odom = values["d_true"], values["d_odom"]
        if d_true == 0:
            return None
        if kind == "scale":
            measured = d_odom / d_true
            expected = mock["P"] / driver["P"] * (1.0 - tails[0] / d_true)
            tolerance = RELATIVE_LIMIT * abs(expected)
            unit = "ratio"
        else:
            measured = d_odom
            expected = d_true - tails[0]
            tolerance = tolerance_for(condition, d_true, driver, mock)
            unit = "m"
        error = measured - expected
    else:
        true, measured = values["delta_true"], values["delta_odom"]
        if true == 0:
            return None
        tolerance = tolerance_for(condition, true, driver, mock)
        if kind == "encoder-turn":
            sign = math.copysign(1.0, true)
            expected = true - sign * sum(tails) / mock["wheel_separation"]
            error = sign * (measured - expected)
        else:
            expected = true
            error = measured - expected
        measured, expected, tolerance, error = map(
            math.degrees, (measured, expected, tolerance, error))
        unit = "deg"
    return {"measured": measured, "expected": expected,
            "tolerance": tolerance, "error": error, "unit": unit}


def summarize(trials):
    """(counts, verdict) over the trial records."""
    valid = [t for t in trials if t["valid"]]
    failed = sum(1 for t in valid if not t["within_limit"])
    counts = {"total": len(trials), "valid": len(valid),
              "invalid": len(trials) - len(valid), "failed": failed}
    if failed:
        return counts, "FAIL"
    return counts, "PASS" if len(valid) >= MIN_VALID_TRIALS else "INCOMPLETE"


def check_out(out, inputs):
    """Raise ValueError when writing `out` would overwrite an input file."""
    for path in inputs:
        if os.path.realpath(out) == os.path.realpath(path) or (
                os.path.exists(out) and os.path.exists(path)
                and os.path.samefile(out, path)):
            raise ValueError(f"--out {out} is the input file {path}")


def describe(trial):
    if trial["valid"]:
        status = "VALID " + ("PASS" if trial["within_limit"] else "FAIL")
    else:
        status = "INVALID (" + "; ".join(trial["invalid_reasons"]) + ")"
    text = f"trial {trial['directory']}: {status}"
    if "measured" in trial:
        text += (f" measured={trial['measured']:.6f} "
                 f"expected={trial['expected']:.6f} "
                 f"tolerance={trial['tolerance']:.6f} "
                 f"error={trial['error']:+.6f} [{trial['unit']}]")
    return text


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=f"Judge mock odometry trials (AC-B-2..4). {SCOPE}")
    parser.add_argument("--condition", required=True, choices=list(CONDITIONS))
    parser.add_argument("--driver-params", required=True,
                        help="effective driver parameters of the runs")
    parser.add_argument("--mock-params", required=True,
                        help="effective mock parameters of the runs")
    parser.add_argument("--out", help="write the JSON report here")
    parser.add_argument("trials", nargs="+", metavar="TRIAL_DIR",
                        help="directory with odom.csv, truth.csv, proto.csv "
                             "and events.csv")
    args = parser.parse_args(argv)

    try:
        if args.out:
            check_out(args.out, [args.driver_params, args.mock_params] + [
                os.path.join(t, name)
                for t in args.trials for name in TRIAL_FILES])
        driver, mock = load_params(args.driver_params, args.mock_params)
        check_prerequisites(args.condition, driver, mock)
        if len({os.path.realpath(t) for t in args.trials}) != len(args.trials):
            raise ValueError("the same trial directory is given twice")
        trials = [evaluate_trial(t, args.condition, driver, mock)
                  for t in args.trials]
        counts, verdict = summarize(trials)
        if args.out:
            with open(args.out, "w", encoding="utf-8") as f:
                json.dump({
                    "scope": SCOPE, "condition": args.condition,
                    "verdict": verdict, "counts": counts,
                    "driver_params": driver, "mock_params": mock,
                    "not_checked": NOT_CHECKED, "trials": trials,
                }, f, indent=2)
    except (OSError, ValueError, csv.Error) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    print(f"condition: {args.condition} ({SCOPE})")
    for trial in trials:
        print(describe(trial))
    detail = (f"{counts['valid']} valid, {counts['invalid']} invalid, "
              f"{counts['failed']} out of limits")
    if verdict == "INCOMPLETE":
        detail += f"; at least {MIN_VALID_TRIALS} valid trials are needed"
    print(f"OVERALL: {verdict} ({detail})")
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
