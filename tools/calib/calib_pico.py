#!/usr/bin/env python3
"""Pico calibration trials and result summary (PR-20, Issue #71).

Run calibration trials against the in-process mock Pico (no hardware) or a
real Pico over USB serial, then summarize the trial files into
calib_result.yaml with candidate params.yaml values, statistics and verdicts.

    python3 -m tools.calib.calib_pico run --mock --out-dir /tmp/calib-mock
    python3 -m tools.calib.calib_pico summarize /tmp/calib-mock

    python3 -m tools.calib.calib_pico run --port /dev/ttyACM0 \\
        --out-dir /tmp/calib-real --kind both --trials 3
    python3 -m tools.calib.calib_pico summarize /tmp/calib-real

The mock run is a dry run of the procedure, not a measurement of the real
robot. The summary is a candidate only; applying it to params.yaml is a
separate decision. See docs/calibration.md for the full procedure.
"""

import argparse
import json
import math
import os
import sys
import time

# Firmware constants (firmware/pico/src/config.h). Kept as defaults in the
# trial files so an old session stays interpretable.
FIRMWARE_ENCODER_SLITS = 24
FIRMWARE_TARGET_RPM_MAX = 50.0
FIRMWARE_RAMP_RPM_PER_STEP = 5.0
FIRMWARE_CONTROL_PERIOD_S = 0.1

# Reference values from the measured robot dimensions and sim params. A session
# may override them, but all trials in one session must use the same values.
DEFAULT_WHEEL_RADIUS = 0.0335915
DEFAULT_WHEEL_SEPARATION = 0.12873
DEFAULT_ENCODER_SLITS = 20
DEFAULT_FIRMWARE_ENCODER_SLITS = FIRMWARE_ENCODER_SLITS

DEFAULT_VELOCITY = 60
DEFAULT_DURATION_S = 2.0
DEFAULT_TRIALS = 3
DEFAULT_MIN_TRIALS = 3
DEFAULT_MAX_RELATIVE_STDEV = 0.05

SEND_PERIOD_S = 0.2       # 5 Hz, below the 300 ms firmware command timeout
SETTLE_SEC = 1.0          # wait this long without ENC after the stop command
MAX_POST_STOP_SEC = 5.0
DRAIN_SEC = 0.5
PARAM_KEYS = ("wheel_radius", "wheel_separation", "encoder_slits",
              "firmware_encoder_slits")
STAT_KEYS = ("n", "mean", "stdev", "min", "max", "relative_stdev")


def _finite(value, positive=False, nonnegative=False):
    """Return value as a finite float, or None when it is not usable."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    if not math.isfinite(number):
        return None
    if positive and number <= 0:
        return None
    if nonnegative and number < 0:
        return None
    return number


def _maybe_int(value):
    value = float(value)
    return int(value) if value.is_integer() else value


def validate_params(wheel_radius=DEFAULT_WHEEL_RADIUS,
                    wheel_separation=DEFAULT_WHEEL_SEPARATION,
                    encoder_slits=DEFAULT_ENCODER_SLITS,
                    firmware_encoder_slits=DEFAULT_FIRMWARE_ENCODER_SLITS):
    params = {
        "wheel_radius": _finite(wheel_radius, positive=True),
        "wheel_separation": _finite(wheel_separation, positive=True),
        "encoder_slits": _finite(encoder_slits, positive=True),
        "firmware_encoder_slits": _finite(firmware_encoder_slits, positive=True),
    }
    for key, value in params.items():
        if value is None:
            raise ValueError(f"{key} must be a positive finite number")
    params["encoder_slits"] = _maybe_int(params["encoder_slits"])
    params["firmware_encoder_slits"] = _maybe_int(params["firmware_encoder_slits"])
    return params


def tail_correction_rpm_sec(velocity, period, target_rpm_max, ramp_step):
    """Compensate the final ramp-down ENC row the firmware does not report.

    The firmware returns before report_encoders() when both ramps reach zero,
    and the mock follows the same rule. The missing row is one control period
    at R_last = R_ss - ramp_step * (ceil(R_ss / ramp_step) - 1).
    """
    if velocity == 0:
        return 0.0
    r_ss = abs(velocity) / 255.0 * target_rpm_max
    if r_ss <= 0:
        return 0.0
    r_last = r_ss - ramp_step * (math.ceil(r_ss / ramp_step - 1e-9) - 1)
    return math.copysign(r_last * period, velocity)


def _signed_integral(total, command, period, target_rpm_max, ramp_step):
    """Sign and tail-correct an ENC integral; no ENC rows stays zero."""
    if total == 0:
        return 0.0
    return math.copysign(total, command) + tail_correction_rpm_sec(
        command, period, target_rpm_max, ramp_step)


def _trial_firmware(target_rpm_max=FIRMWARE_TARGET_RPM_MAX,
                    ramp_rpm_per_step=FIRMWARE_RAMP_RPM_PER_STEP,
                    control_period_s=FIRMWARE_CONTROL_PERIOD_S):
    return {
        "encoder_slits": FIRMWARE_ENCODER_SLITS,
        "target_rpm_max": float(target_rpm_max),
        "ramp_rpm_per_step": float(ramp_rpm_per_step),
        "control_period_s": float(control_period_s),
    }


def _parse_yaw_delta(line_parts, previous_yaw):
    """Return (new_previous_yaw, yaw_delta_deg) from an IMU line."""
    if len(line_parts) < 2:
        return previous_yaw, 0.0
    try:
        yaw = float(line_parts[1])
    except ValueError:
        return previous_yaw, 0.0
    if not math.isfinite(yaw):
        return previous_yaw, 0.0
    if previous_yaw is None:
        return yaw, 0.0
    return yaw, (yaw - previous_yaw + 180.0) % 360.0 - 180.0


def run_mock_trial(kind, velocity=DEFAULT_VELOCITY, duration_s=DEFAULT_DURATION_S,
                   params=None, target_rpm_max=FIRMWARE_TARGET_RPM_MAX,
                   ramp_rpm_per_step=FIRMWARE_RAMP_RPM_PER_STEP,
                   control_period_s=FIRMWARE_CONTROL_PERIOD_S):
    """Run one trial against an in-process mock Pico on virtual time."""
    from tools.mock_pico.kinematics import Body
    from tools.mock_pico.mock_pico import MockPico
    from tools.mock_pico.wheel_model import WheelModel

    if kind not in ("straight", "turn"):
        raise ValueError("kind must be straight or turn")
    params = validate_params(**(
        params if params is not None else {}))
    left, right = ((velocity, velocity) if kind == "straight"
                   else (velocity, -velocity))
    wheel = WheelModel(
        target_rpm_max_fw=target_rpm_max,
        ramp_rpm_per_step=ramp_rpm_per_step,
        ctrl_period=control_period_s,
        firmware_encoder_slits=params["firmware_encoder_slits"],
        true_encoder_slits=20)
    body = Body()
    mock = MockPico(wheel, body, now=0.0)

    enc_left = enc_right = 0.0
    previous_yaw = None
    yaw_delta_deg = 0.0
    stopped = False
    quiet_s = 0.0
    t = 0.0
    cycle = 0
    while True:
        if t < duration_s - 1e-9:
            if cycle % 2 == 0:  # send at 5 Hz
                mock.on_rx(f"VEL {left} {right}\n".encode("ascii"), t)
        elif not stopped:
            mock.on_rx(b"VEL 0 0\n", t)
            stopped = True
        t += control_period_s
        cycle += 1
        lines = mock.tick(t)
        enc_seen = False
        for line in lines:
            parts = line.split()
            if not parts:
                continue
            if parts[0] == "ENC" and len(parts) == 3:
                try:
                    enc_left += abs(float(parts[1])) * control_period_s
                    enc_right += abs(float(parts[2])) * control_period_s
                except ValueError:
                    continue
                enc_seen = True
            elif parts[0] == "IMU":
                previous_yaw, delta = _parse_yaw_delta(parts, previous_yaw)
                yaw_delta_deg += delta
        if stopped:
            if enc_seen:
                quiet_s = 0.0
            else:
                quiet_s += control_period_s
                if quiet_s >= SETTLE_SEC:
                    break
        if t > duration_s + MAX_POST_STOP_SEC:
            break

    signed_left = _signed_integral(
        enc_left, left, control_period_s, target_rpm_max, ramp_rpm_per_step)
    signed_right = _signed_integral(
        enc_right, right, control_period_s, target_rpm_max, ramp_rpm_per_step)
    return {
        "schema": 1,
        "kind": kind,
        "source": "mock",
        "params": params,
        "command": {"left": left, "right": right, "duration_s": duration_s},
        "encoder_period_sec": control_period_s,
        "enc_left_rpm_sec": signed_left,
        "enc_right_rpm_sec": signed_right,
        "yaw_delta_rad": math.radians(yaw_delta_deg),
        "measured_distance_m": (math.hypot(body.x, body.y)
                                if kind == "straight" else None),
        "firmware": _trial_firmware(target_rpm_max, ramp_rpm_per_step,
                                    control_period_s),
    }


class SerialLink:
    """Thin pyserial wrapper; imported lazily so mock mode needs no pyserial."""

    def __init__(self, port, baud_rate):
        import serial
        self._serial = serial.Serial(port, baud_rate, timeout=0.02)

    def discard_input(self):
        """Drop lines buffered while idle, including a half-received one."""
        self._serial.reset_input_buffer()
        end = time.monotonic() + DRAIN_SEC  # lines still queued in the Pico
        while time.monotonic() < end:
            self._serial.read(256)
        self._serial.readline()

    def write(self, data):
        self._serial.write(data)

    def read_available(self):
        waiting = getattr(self._serial, "in_waiting", 0)
        if waiting:
            return self._serial.read(waiting)
        return b""

    def close(self):
        self._serial.close()


def _prompt_distance(label):
    while True:
        try:
            text = input(f"Measured straight-line distance for {label} [m] "
                         "(blank to skip): ")
        except EOFError:
            return None
        text = text.strip()
        if not text:
            return None
        try:
            value = float(text)
        except ValueError:
            print("calib_pico: enter a number in metres", file=sys.stderr)
            continue
        if not math.isfinite(value) or value <= 0:
            print("calib_pico: distance must be a positive finite number",
                  file=sys.stderr)
            continue
        return value


def _confirm_start(label):
    """Block until the operator says the robot may move."""
    if sys.stdin.isatty():  # an earlier stray Enter must not start the motors
        import termios
        termios.tcflush(sys.stdin, termios.TCIFLUSH)
    try:
        answer = input(f"{label}: the robot will MOVE. Stand clear, then press "
                       "Enter (q to abort): ")
    except EOFError:
        answer = "q"
    if answer.strip():
        raise ValueError("aborted before " + label)


def run_serial_trial(link, kind, velocity=DEFAULT_VELOCITY,
                     duration_s=DEFAULT_DURATION_S, params=None,
                     target_rpm_max=FIRMWARE_TARGET_RPM_MAX,
                     ramp_rpm_per_step=FIRMWARE_RAMP_RPM_PER_STEP,
                     control_period_s=FIRMWARE_CONTROL_PERIOD_S,
                     distance_m=None, label="trial"):
    """Run one trial on a serial link and return its trial record."""
    if kind not in ("straight", "turn"):
        raise ValueError("kind must be straight or turn")
    params = validate_params(**(
        params if params is not None else {}))
    left, right = ((velocity, velocity) if kind == "straight"
                   else (velocity, -velocity))
    link.discard_input()
    start = time.monotonic()
    next_send = start
    stop_time = None
    last_enc_at = None
    buf = b""
    enc_left = enc_right = 0.0
    previous_yaw = None
    yaw_delta_deg = 0.0

    while True:
        now = time.monotonic()
        if stop_time is None:
            if now - start < duration_s:
                if now >= next_send:
                    link.write(f"VEL {left} {right}\n".encode("ascii"))
                    next_send = max(next_send + SEND_PERIOD_S, now + 0.01)
            else:
                link.write(b"VEL 0 0\n")
                stop_time = now
                last_enc_at = now
        data = link.read_available()
        if data:
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", errors="replace").strip()
                parts = line.split()
                if not parts:
                    continue
                if parts[0] == "ENC" and len(parts) == 3:
                    try:
                        enc_left += abs(float(parts[1])) * control_period_s
                        enc_right += abs(float(parts[2])) * control_period_s
                    except ValueError:
                        continue
                    last_enc_at = now
                elif parts[0] == "IMU":
                    previous_yaw, delta = _parse_yaw_delta(parts, previous_yaw)
                    yaw_delta_deg += delta
        else:
            time.sleep(0.01)
        if stop_time is not None:
            if now - stop_time > MAX_POST_STOP_SEC:
                break
            if last_enc_at is not None and now - last_enc_at >= SETTLE_SEC:
                break
        if now - start > duration_s + MAX_POST_STOP_SEC:
            break

    signed_left = _signed_integral(
        enc_left, left, control_period_s, target_rpm_max, ramp_rpm_per_step)
    signed_right = _signed_integral(
        enc_right, right, control_period_s, target_rpm_max, ramp_rpm_per_step)
    measured_distance = None
    if kind == "straight":
        measured_distance = (_finite(distance_m, positive=True)
                             if distance_m is not None else None)
        if measured_distance is None and distance_m is None:
            measured_distance = _prompt_distance(label)
    return {
        "schema": 1,
        "kind": kind,
        "source": "serial",
        "params": params,
        "command": {"left": left, "right": right, "duration_s": duration_s},
        "encoder_period_sec": control_period_s,
        "enc_left_rpm_sec": signed_left,
        "enc_right_rpm_sec": signed_right,
        "yaw_delta_rad": math.radians(yaw_delta_deg),
        "measured_distance_m": measured_distance,
        "firmware": _trial_firmware(target_rpm_max, ramp_rpm_per_step,
                                    control_period_s),
    }


def _check_new_session_dir(out_dir):
    os.makedirs(out_dir, exist_ok=True)
    existing = [name for name in os.listdir(out_dir)
                if name.startswith("trial_") and name.endswith(".json")]
    if existing:
        raise ValueError(
            f"{out_dir}: session directory already has trial files "
            "(use a new directory for each session)")


def _write_trial(out_dir, index, trial):
    path = os.path.join(
        out_dir, f"trial_{index:03d}_{trial['kind']}.json")
    with open(path, "x", encoding="utf-8") as f:
        json.dump(trial, f, indent=2, sort_keys=True)
        f.write("\n")
    return path


def _write_session(out_dir, trials):
    _check_new_session_dir(out_dir)
    paths = []
    for index, trial in enumerate(trials, 1):
        paths.append(_write_trial(out_dir, index, trial))
    return paths


def _kinds_for(kind):
    if kind == "both":
        return ["straight", "turn"]
    return [kind]


def run_mock_session(out_dir, kind="both", trials_per_kind=DEFAULT_TRIALS,
                     velocity=DEFAULT_VELOCITY, duration_s=DEFAULT_DURATION_S,
                     params=None):
    params = validate_params(**(
        params if params is not None else {}))
    if trials_per_kind < 1:
        raise ValueError("trials must be >= 1")
    trials = []
    for trial_kind in _kinds_for(kind):
        for _ in range(trials_per_kind):
            trials.append(run_mock_trial(
                trial_kind, velocity=velocity, duration_s=duration_s,
                params=params))
    return _write_session(out_dir, trials)


def run_serial_session(out_dir, port, baud_rate=115200, kind="both",
                       trials_per_kind=DEFAULT_TRIALS,
                       velocity=DEFAULT_VELOCITY,
                       duration_s=DEFAULT_DURATION_S, params=None):
    params = validate_params(**(
        params if params is not None else {}))
    if trials_per_kind < 1:
        raise ValueError("trials must be >= 1")
    _check_new_session_dir(out_dir)
    link = SerialLink(port, baud_rate)
    paths = []
    try:
        index = 0
        for trial_kind in _kinds_for(kind):
            for number in range(1, trials_per_kind + 1):
                index += 1
                label = f"{trial_kind} trial {number}"
                _confirm_start(label)
                trial = run_serial_trial(
                    link, trial_kind, velocity=velocity,
                    duration_s=duration_s, params=params, label=label)
                paths.append(_write_trial(out_dir, index, trial))
                print(f"{os.path.basename(paths[-1])}: "
                      f"enc_left={trial['enc_left_rpm_sec']:.3f} "
                      f"enc_right={trial['enc_right_rpm_sec']:.3f} "
                      f"yaw={trial['yaw_delta_rad']:.4f} "
                      f"distance={trial['measured_distance_m']}")
    finally:
        try:
            link.write(b"VEL 0 0\n")  # also covers Ctrl-C mid-trial
        finally:
            link.close()
    return paths


def load_trials(session_dir):
    if not os.path.isdir(session_dir):
        raise ValueError(f"{session_dir}: not a session directory")
    names = sorted(name for name in os.listdir(session_dir)
                   if name.startswith("trial_") and name.endswith(".json"))
    if not names:
        raise ValueError(f"{session_dir}: no trial_*.json files")
    trials = []
    for name in names:
        path = os.path.join(session_dir, name)
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            if not isinstance(data, dict):
                raise ValueError("trial file must contain a JSON object")
            data = dict(data)
            data["_file"] = name
            trials.append(data)
        except (OSError, ValueError, TypeError) as exc:
            trials.append({"_file": name, "_load_error": str(exc)})
    return trials


def _statistics(values):
    n = len(values)
    if n == 0:
        return {"n": 0, "mean": None, "stdev": None, "min": None,
                "max": None, "relative_stdev": None}
    mean = sum(values) / n
    if n > 1:
        stdev = math.sqrt(sum((v - mean) ** 2 for v in values) / (n - 1))
    else:
        stdev = 0.0
    relative = stdev / abs(mean) if mean else None
    return {
        "n": n,
        "mean": mean,
        "stdev": stdev,
        "min": min(values),
        "max": max(values),
        "relative_stdev": relative,
    }


def _parse_trial_params(trial):
    params = trial.get("params")
    if not isinstance(params, dict):
        raise ValueError("missing params object")
    parsed = {}
    for key in PARAM_KEYS:
        value = _finite(params.get(key), positive=True)
        if value is None:
            raise ValueError(f"params.{key} must be a positive finite number")
        parsed[key] = value
    return parsed


def _same_params(left, right):
    return all(math.isclose(left[key], right[key], rel_tol=1e-12, abs_tol=0.0)
               for key in PARAM_KEYS)


def _firmware_target(trial, default):
    firmware = trial.get("firmware")
    if isinstance(firmware, dict):
        value = _finite(firmware.get("target_rpm_max"), positive=True)
        if value is not None:
            return value
    return default


def summarize_trials(trials, min_trials=DEFAULT_MIN_TRIALS,
                     max_relative_stdev=DEFAULT_MAX_RELATIVE_STDEV):
    if not isinstance(min_trials, int) or min_trials < 1:
        raise ValueError("min_trials must be an integer >= 1")
    if (_finite(max_relative_stdev, positive=True) is None):
        raise ValueError("max_relative_stdev must be a positive finite number")

    estimates = {"wheel_radius": [], "wheel_separation": []}
    turns = []  # (ENC difference, yaw), resolved once the radius is known
    invalid_trials = []
    session_params = None
    firmware_target = None

    def invalid(name, reason):
        invalid_trials.append({"trial": name, "reason": reason})

    for index, trial in enumerate(trials):
        if not isinstance(trial, dict):
            invalid(f"trial {index + 1}", "trial is not a JSON object")
            continue
        name = trial.get("_file", f"trial {index + 1}")
        if "_load_error" in trial:
            invalid(name, str(trial["_load_error"]))
            continue
        try:
            params = _parse_trial_params(trial)
        except ValueError as exc:
            invalid(name, str(exc))
            continue
        if session_params is None:
            session_params = params
        elif not _same_params(params, session_params):
            invalid(name, "reference params differ from the first trial")
            continue

        kind = trial.get("kind")
        if kind not in ("straight", "turn"):
            invalid(name, "kind must be straight or turn")
            continue
        left = _finite(trial.get("enc_left_rpm_sec"))
        right = _finite(trial.get("enc_right_rpm_sec"))
        if left is None or right is None:
            invalid(name, "enc integrals must be finite numbers")
            continue
        if firmware_target is None:
            firmware_target = _firmware_target(trial, FIRMWARE_TARGET_RPM_MAX)

        if kind == "straight":
            distance = _finite(trial.get("measured_distance_m"), positive=True)
            if distance is None:
                invalid(name, "straight trial needs a positive measured_distance_m")
                continue
            average = (left + right) / 2.0
            if min(abs(left), abs(right)) <= 1e-12 or abs(average) <= 1e-12:
                invalid(name, "straight trial ENC integral is zero")
                continue
            radius = (distance * 60.0 * params["encoder_slits"]
                      / (2.0 * math.pi * params["firmware_encoder_slits"]
                         * abs(average)))
            if not math.isfinite(radius) or radius <= 0:
                invalid(name, "could not estimate wheel_radius")
                continue
            estimates["wheel_radius"].append(radius)
        else:
            yaw = _finite(trial.get("yaw_delta_rad"))
            if yaw is None or abs(yaw) <= 1e-12:
                invalid(name, "turn trial needs a nonzero yaw_delta_rad")
                continue
            difference = right - left
            if abs(difference) <= 1e-12:
                invalid(name, "turn trial ENC difference is zero")
                continue
            if difference * yaw <= 0:
                invalid(name, "turn trial ENC difference and yaw sign differ")
                continue
            if min(abs(left), abs(right)) <= 1e-12:
                invalid(name, "turn trial ENC integral is zero on one wheel")
                continue
            turns.append((difference, yaw))

    if turns:
        radii = estimates["wheel_radius"]
        radius = (sum(radii) / len(radii) if radii
                  else session_params["wheel_radius"])
        ratio = (session_params["firmware_encoder_slits"]
                 / session_params["encoder_slits"])
        estimates["wheel_separation"] = [
            radius * 2.0 * math.pi * ratio * (difference / 60.0) / yaw
            for difference, yaw in turns]

    statistics = {key: _statistics(values) for key, values in estimates.items()}
    verdict = {}
    for key, stats in statistics.items():
        if stats["n"] == 0 or stats["n"] < min_trials:
            verdict[key] = "INCOMPLETE"
        elif (stats["relative_stdev"] is None
              or stats["relative_stdev"] > max_relative_stdev):
            verdict[key] = "FAIL"
        else:
            verdict[key] = "PASS"

    if any(value == "FAIL" for value in verdict.values()):
        overall = "FAIL"
    elif invalid_trials or any(value == "INCOMPLETE"
                               for value in verdict.values()):
        overall = "INCOMPLETE"
    else:
        overall = "PASS"
    verdict["overall"] = overall

    radius_mean = statistics["wheel_radius"]["mean"]
    separation_mean = statistics["wheel_separation"]["mean"]
    # P comes from the DIAG count: a turn cannot separate it from the tread.
    encoder_slits = (_maybe_int(session_params["encoder_slits"])
                     if session_params is not None else None)
    firmware_slits = (int(round(session_params["firmware_encoder_slits"]))
                      if session_params is not None else None)
    max_speed = None
    if (radius_mean is not None and encoder_slits
            and firmware_slits is not None):
        target = (firmware_target if firmware_target is not None
                  else FIRMWARE_TARGET_RPM_MAX)
        max_speed = (target * 2.0 * math.pi * radius_mean / 60.0
                     * firmware_slits / encoder_slits)
    candidates = {
        "wheel_radius": radius_mean,
        "wheel_separation": separation_mean,
        "encoder_slits": encoder_slits,
        "firmware_encoder_slits": firmware_slits,
        "max_linear_speed": max_speed,
    }
    return {
        "candidates": candidates,
        "statistics": statistics,
        "verdict": verdict,
        "criteria": {"min_trials": min_trials,
                     "max_relative_stdev": float(max_relative_stdev)},
        "invalid_trials": invalid_trials,
        "reference_params": session_params,
    }


def _format_scalar(value):
    if value is None:
        return "null"
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("cannot write a non-finite value to YAML")
        text = format(value, ".9g")
        if "e" not in text and "E" not in text and "." not in text:
            text += ".0"
        return text
    return json.dumps(value, ensure_ascii=False)


def format_result_yaml(report):
    lines = [
        "# Generated by tools/calib/calib_pico.py summarize.",
        "# Candidate values only; review before applying them to params.yaml.",
        "base_driver:",
        "  ros__parameters:",
    ]
    candidates = report["candidates"]
    for key in ("wheel_radius", "wheel_separation", "encoder_slits",
                "firmware_encoder_slits", "max_linear_speed"):
        lines.append(f"    {key}: {_format_scalar(candidates.get(key))}")
    lines.append("statistics:")
    for key in ("wheel_radius", "wheel_separation"):
        stats = report["statistics"][key]
        lines.append(f"  {key}:")
        for field in STAT_KEYS:
            lines.append(f"    {field}: {_format_scalar(stats[field])}")
    lines.append("verdict:")
    for key in ("wheel_radius", "wheel_separation"):
        lines.append(f"  {key}: {report['verdict'][key]}")
    lines.append(f"  overall: {report['verdict']['overall']}")
    lines.append("criteria:")
    lines.append(f"  min_trials: {report['criteria']['min_trials']}")
    lines.append(
        "  max_relative_stdev: "
        f"{_format_scalar(report['criteria']['max_relative_stdev'])}")
    invalid = report["invalid_trials"]
    if invalid:
        lines.append("invalid_trials:")
        for item in invalid:
            lines.append(f"  - trial: {json.dumps(item['trial'])}")
            lines.append(f"    reason: {json.dumps(item['reason'])}")
    else:
        lines.append("invalid_trials: []")
    return "\n".join(lines) + "\n"


def _parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Run Pico calibration trials and summarize them into "
                    "calib_result.yaml (candidates, statistics, verdicts).")
    sub = parser.add_subparsers(dest="command", required=True)

    summarize = sub.add_parser(
        "summarize", help="summarize trial_*.json in a session directory")
    summarize.add_argument("session_dir", help="calibration session directory")
    summarize.add_argument(
        "--out", default=None,
        help="output path (default: SESSION_DIR/calib_result.yaml)")
    summarize.add_argument("--min-trials", type=int,
                           default=DEFAULT_MIN_TRIALS)
    summarize.add_argument("--max-relative-stdev", type=float,
                           default=DEFAULT_MAX_RELATIVE_STDEV)

    run = sub.add_parser("run", help="run calibration trials")
    run.add_argument("--out-dir", required=True,
                     help="new directory for trial_*.json")
    target = run.add_mutually_exclusive_group(required=True)
    target.add_argument("--mock", action="store_true",
                        help="use the in-process mock Pico (dry run)")
    target.add_argument("--port", help="serial device of the real Pico")
    run.add_argument("--baud-rate", type=int, default=115200)
    run.add_argument("--kind", choices=("straight", "turn", "both"),
                     default="both")
    run.add_argument("--trials", type=int, default=DEFAULT_TRIALS,
                     help="trials per kind")
    run.add_argument("--velocity", type=int, default=DEFAULT_VELOCITY,
                     help="VEL magnitude 1..255")
    run.add_argument("--duration", type=float, default=DEFAULT_DURATION_S,
                     help="drive time per trial [s]")
    run.add_argument("--wheel-radius", type=float,
                     default=DEFAULT_WHEEL_RADIUS)
    run.add_argument("--wheel-separation", type=float,
                     default=DEFAULT_WHEEL_SEPARATION)
    run.add_argument("--encoder-slits", type=float,
                     default=DEFAULT_ENCODER_SLITS)
    run.add_argument("--firmware-encoder-slits", type=float,
                     default=DEFAULT_FIRMWARE_ENCODER_SLITS)
    return parser.parse_args(argv)


def main(argv=None):
    args = _parse_args(argv)
    try:
        if args.command == "run":
            if not 1 <= args.velocity <= 255:
                raise ValueError("velocity must be between 1 and 255")
            if _finite(args.duration, positive=True) is None:
                raise ValueError("duration must be a positive finite number")
            if args.baud_rate <= 0:
                raise ValueError("baud_rate must be positive")
            params = validate_params(
                wheel_radius=args.wheel_radius,
                wheel_separation=args.wheel_separation,
                encoder_slits=args.encoder_slits,
                firmware_encoder_slits=args.firmware_encoder_slits)
            kwargs = {
                "kind": args.kind,
                "trials_per_kind": args.trials,
                "velocity": args.velocity,
                "duration_s": args.duration,
                "params": params,
            }
            if args.mock:
                paths = run_mock_session(args.out_dir, **kwargs)
            else:
                paths = run_serial_session(
                    args.out_dir, args.port, baud_rate=args.baud_rate,
                    **kwargs)
            print(f"wrote {len(paths)} trial file(s) to {args.out_dir}")
            return 0

        trials = load_trials(args.session_dir)
        report = summarize_trials(
            trials, min_trials=args.min_trials,
            max_relative_stdev=args.max_relative_stdev)
        out = args.out or os.path.join(args.session_dir,
                                       "calib_result.yaml")
        with open(out, "w", encoding="utf-8") as f:
            f.write(format_result_yaml(report))
        overall = report["verdict"]["overall"]
        print(f"wrote {out}: overall={overall}")
        return 0 if overall == "PASS" else 1
    except (OSError, ValueError, ImportError, TypeError) as exc:
        print(f"calib_pico: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
