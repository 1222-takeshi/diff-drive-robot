"""Estimate per-wheel motor parameters from bench measurement CSVs.

The bench session (docs/measurement-checklist.md) measures each motor
open-loop: a voltage sweep, a stall-current series and a step response
per wheel. This module turns the recorded CSVs (formats in
tools/measurement/README.md) into the motor-model parameters of the
individual profile -- wheels.<side>.motor.gain,
wheels.<side>.motor.deadband_rad_per_s and
wheels.<side>.motor.time_constant_s -- and into the OQ-03 / OQ-04 /
OQ-09 summary values used by Issue #126.

Pure Python, stdlib only, so it can be unit-tested anywhere.
"""

import argparse
import csv
import json
import math
import os
import statistics
import sys

WHEELS = ("left", "right")
FULL_VOLTAGE_DEFAULT = 4.8    # top of the checklist voltage sweep [V]
STALL_VOLTAGE = 3.0           # voltage of the checklist stall test [V]
STALL_VOLTAGE_TOL = 0.05      # display rounding accepted as reached [V]
DRIVER_LIMIT_A = 0.8          # L9110S per-channel limit behind OQ-09 [A]
GAIN_RATIO_MIN_VOLTAGE = 2.5  # ratio cross-check only at/above this [V]


def rpm_to_rad_per_s(rpm):
    return rpm * 2.0 * math.pi / 60.0


def _float_or_none(text):
    if text is None:
        return None
    text = text.strip()
    if not text:
        return None
    return float(text)


def read_rows(path):
    """Read a CSV file into a list of {column: stripped string} dicts."""
    rows = []
    with open(path, encoding="utf-8", newline="") as f:
        for raw in csv.DictReader(f):
            row = {}
            for key, value in raw.items():
                if key is None:
                    continue
                row[key.strip()] = (value or "").strip()
            rows.append(row)
    return rows


def parse_sweep(rows):
    """Group voltage-sweep rows by wheel.

    The rpm column wins when filled; otherwise rpm is derived from the
    rotations counted in 10 s (rotations * 6), as the checklist defines.
    Rows without a usable voltage or speed are skipped and counted.
    """
    by_wheel = {wheel: [] for wheel in WHEELS}
    skipped = 0
    for row in rows:
        wheel = row.get("wheel", "")
        voltage = _float_or_none(row.get("voltage_v"))
        rpm = _float_or_none(row.get("rpm"))
        if rpm is None:
            rotations = _float_or_none(row.get("rotations_10s"))
            if rotations is not None:
                rpm = rotations * 6.0
        if wheel not in by_wheel or voltage is None or rpm is None:
            skipped += 1
            continue
        by_wheel[wheel].append({
            "voltage_v": voltage,
            "current_a": _float_or_none(row.get("current_a")),
            "rpm": rpm,
            "note": row.get("note", ""),
        })
    for wheel in WHEELS:
        by_wheel[wheel].sort(key=lambda p: p["voltage_v"])
    return by_wheel, skipped


def parse_stall(rows):
    """Group stall-test rows by wheel (limit / display voltage / current)."""
    by_wheel = {wheel: [] for wheel in WHEELS}
    skipped = 0
    for row in rows:
        wheel = row.get("wheel", "")
        limit = _float_or_none(row.get("limit_a"))
        voltage = _float_or_none(row.get("voltage_v"))
        current = _float_or_none(row.get("current_a"))
        if wheel not in by_wheel or limit is None or current is None:
            skipped += 1
            continue
        by_wheel[wheel].append({
            "limit_a": limit, "voltage_v": voltage, "current_a": current,
            "note": row.get("note", ""),
        })
    for wheel in WHEELS:
        by_wheel[wheel].sort(key=lambda p: p["limit_a"])
    return by_wheel, skipped


def parse_step(rows):
    """Group step-response samples by wheel and trial: [(t_s, rpm)]."""
    by_wheel = {wheel: {} for wheel in WHEELS}
    skipped = 0
    for row in rows:
        wheel = row.get("wheel", "")
        t_s = _float_or_none(row.get("t_s"))
        rpm = _float_or_none(row.get("rpm"))
        if wheel not in by_wheel or t_s is None or rpm is None:
            skipped += 1
            continue
        trial = row.get("trial", "") or "1"
        by_wheel[wheel].setdefault(trial, []).append((t_s, rpm))
    for wheel in WHEELS:
        for trial in by_wheel[wheel]:
            by_wheel[wheel][trial].sort()
    return by_wheel, skipped


def parse_summary(rows):
    """Read summary.csv key/value rows into {key: float}."""
    values = {}
    for row in rows:
        key = row.get("key", "")
        value = _float_or_none(row.get("value"))
        if key and value is not None:
            values[key] = value
    return values


def fit_line(xs, ys):
    """Least-squares y = slope * x + intercept; returns (slope, intercept, r2)."""
    n = len(xs)
    if n < 2:
        raise ValueError("need at least two points to fit a line")
    mean_x = sum(xs) / n
    mean_y = sum(ys) / n
    sxx = sum((x - mean_x) ** 2 for x in xs)
    if sxx == 0:
        raise ValueError("all x values are identical")
    sxy = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys))
    slope = sxy / sxx
    intercept = mean_y - slope * mean_x
    ss_tot = sum((y - mean_y) ** 2 for y in ys)
    ss_res = sum((y - (slope * x + intercept)) ** 2 for x, y in zip(xs, ys))
    r_squared = 1.0 - ss_res / ss_tot if ss_tot > 0 else 1.0
    return slope, intercept, r_squared


def analyze_sweep(points, full_voltage=FULL_VOLTAGE_DEFAULT):
    """Fit rpm = slope * (V - dead_voltage) over the rotating points.

    Also picks the no-load current (OQ-03): the current of the sweep row
    closest to full_voltage, which the checklist fixes as the 4.8 V row.
    """
    rotating = [p for p in points if p["rpm"] > 0]
    if len(rotating) < 2:
        raise ValueError("need at least two rotating sweep points")
    slope, intercept, r_squared = fit_line(
        [p["voltage_v"] for p in rotating], [p["rpm"] for p in rotating])
    if slope <= 0:
        raise ValueError("sweep fit slope must be positive")
    top = min(points, key=lambda p: abs(p["voltage_v"] - full_voltage))
    return {
        "slope_rpm_per_v": slope,
        "dead_voltage_v": -intercept / slope,
        "r_squared": r_squared,
        "rotating_points": len(rotating),
        "rpm_at_full_fit": slope * full_voltage + intercept,
        "no_load_current_a": top["current_a"],
        "no_load_voltage_v": top["voltage_v"],
    }


def estimate_gains(sweeps, fits):
    """Per-wheel gain from the sweep slopes, normalized to a mean of 1.

    At equal applied voltage the steady speed ratio of the two wheels is
    the slope ratio, so slope / mean(slope) is the trim that makes the
    simulated wheels reproduce the measured left/right asymmetry.
    A cross-check from the per-voltage rpm ratios is returned as well.
    """
    slopes = {w: fits[w]["slope_rpm_per_v"] for w in WHEELS}
    mean_slope = sum(slopes.values()) / len(slopes)
    gains = {w: slopes[w] / mean_slope for w in WHEELS}
    right_by_v = {p["voltage_v"]: p["rpm"] for p in sweeps["right"]}
    ratios = []
    for point in sweeps["left"]:
        other = right_by_v.get(point["voltage_v"])
        if (point["voltage_v"] >= GAIN_RATIO_MIN_VOLTAGE
                and point["rpm"] > 0 and other):
            ratios.append(point["rpm"] / other)
    crosscheck = None
    if ratios:
        ratio = sum(ratios) / len(ratios)
        crosscheck = {
            "left_over_right": ratio,
            "gain_left": 2.0 * ratio / (1.0 + ratio),
            "gain_right": 2.0 / (1.0 + ratio),
            "points": len(ratios),
        }
    return gains, crosscheck


def estimate_deadband(fit, start_voltage_v, full_voltage=FULL_VOLTAGE_DEFAULT):
    """Deadband of the motor model [rad/s] from the start voltage.

    Convention (docs/measurement-analysis.md): a command is a fraction
    of the full-scale point -- the fitted steady speed at full_voltage
    with the bench supply at full_voltage. The wheel starts moving once
    the applied voltage reaches the start voltage, so the smallest
    command that moves it is omega_full * start_voltage / full_voltage.
    The measured start voltage is the primary basis; the fitted dead
    voltage (x-intercept of the sweep fit) is the cross-check and the
    fallback when no start voltage was recorded.
    """
    omega_full = rpm_to_rad_per_s(fit["rpm_at_full_fit"])
    from_fit = omega_full * fit["dead_voltage_v"] / full_voltage
    result = {
        "omega_full_rad_per_s": omega_full,
        "full_voltage_v": full_voltage,
        "from_fit_rad_per_s": from_fit,
    }
    if start_voltage_v is not None:
        result["deadband_rad_per_s"] = (
            omega_full * start_voltage_v / full_voltage)
        result["basis"] = "measured start voltage"
        result["start_voltage_v"] = start_voltage_v
    else:
        result["deadband_rad_per_s"] = from_fit
        result["basis"] = "fitted dead voltage (no measured start voltage)"
    return result


def _steady_state(rpms):
    tail = max(1, int(math.ceil(len(rpms) * 0.2)))
    return sum(rpms[-tail:]) / tail


def fit_first_order(samples):
    """Fit rpm(t) = ss * (1 - exp(-(t - t0) / tau)) to step samples.

    t0 is the sample just before the response first exceeds 2% of the
    steady state. tau comes from a grid search on the SSE (coarse log
    grid plus ternary refinement); the 63.2% crossing time is reported
    as an independent cross-check.
    """
    ts = [s[0] for s in samples]
    rpms = [s[1] for s in samples]
    steady = _steady_state(rpms)
    if steady <= 0:
        raise ValueError("step response never reaches a positive steady state")
    threshold = 0.02 * steady
    start_idx = None
    for i, rpm in enumerate(rpms):
        if rpm > threshold:
            start_idx = i
            break
    if start_idx is None:
        raise ValueError("step response never leaves zero")
    t0 = ts[start_idx - 1] if start_idx > 0 else ts[0]

    def sse(tau):
        total = 0.0
        for t_s, rpm in samples:
            dt = t_s - t0
            pred = steady * (1.0 - math.exp(-dt / tau)) if dt > 0 else 0.0
            total += (rpm - pred) ** 2
        return total

    grid = [0.005 * (1.05 ** i) for i in range(120)]
    best = min(grid, key=sse)
    lo, hi = best / 1.05, best * 1.05
    for _ in range(60):
        mid1 = lo + (hi - lo) / 3.0
        mid2 = hi - (hi - lo) / 3.0
        if sse(mid1) < sse(mid2):
            hi = mid2
        else:
            lo = mid1
    tau = (lo + hi) / 2.0

    target = 0.632 * steady
    tau_63 = None
    for (t_prev, r_prev), (t_cur, r_cur) in zip(samples, samples[1:]):
        if r_prev < target <= r_cur:
            frac = (target - r_prev) / (r_cur - r_prev)
            tau_63 = t_prev + frac * (t_cur - t_prev) - t0
            break
    return {
        "tau_s": tau,
        "tau_63_s": tau_63,
        "steady_rpm": steady,
        "t0_s": t0,
        "points": len(samples),
    }


def analyze_step(trials):
    """Fit every trial of one wheel; the time constant is the median."""
    fits = {}
    for name in sorted(trials):
        fits[name] = fit_first_order(trials[name])
    return {
        "trials": fits,
        "time_constant_s": statistics.median(
            f["tau_s"] for f in fits.values()),
    }


def analyze_stall(points):
    """Stall current at STALL_VOLTAGE and the OQ-09 driver judgement.

    A row counts as reached when the display voltage got to the test
    voltage (within display rounding): its current is the stall
    current. When every step hit the current limit instead, the stall
    current is only known to exceed the largest tried current.
    """
    reached = [p for p in points
               if p["voltage_v"] is not None
               and p["voltage_v"] >= STALL_VOLTAGE - STALL_VOLTAGE_TOL]
    if reached:
        best = min(reached, key=lambda p: p["limit_a"])
        stall = best["current_a"]
        return {
            "stall_current_a": stall,
            "reached_limit_a": best["limit_a"],
            "oq09": "ok" if stall <= DRIVER_LIMIT_A else "exceeds",
            "basis": "display voltage reached the stall-test voltage",
        }
    currents = [p["current_a"] for p in points if p["current_a"] is not None]
    if not currents:
        raise ValueError("no usable stall rows")
    lower = max(currents)
    return {
        "stall_current_a": None,
        "lower_bound_a": lower,
        "oq09": "exceeds" if lower > DRIVER_LIMIT_A else "indeterminate",
        "basis": "current limit hit at every step; the stall current is "
                 "above the largest tried current",
    }


def analyze_session(session_dir, full_voltage=FULL_VOLTAGE_DEFAULT):
    """Analyze one measurement session directory into a report dict."""
    def _read(name):
        return read_rows(os.path.join(session_dir, name))

    sweeps, sweep_skipped = parse_sweep(_read("voltage_sweep.csv"))
    stalls, stall_skipped = parse_stall(_read("stall_current.csv"))
    steps, step_skipped = parse_step(_read("step_response.csv"))
    summary = {}
    summary_path = os.path.join(session_dir, "summary.csv")
    if os.path.exists(summary_path):
        summary = parse_summary(_read("summary.csv"))

    fits = {w: analyze_sweep(sweeps[w], full_voltage) for w in WHEELS}
    gains, gain_crosscheck = estimate_gains(sweeps, fits)

    report = {
        "session_dir": session_dir,
        "full_voltage_v": full_voltage,
        "gain_crosscheck": gain_crosscheck,
        "skipped_rows": {
            "voltage_sweep": sweep_skipped,
            "stall_current": stall_skipped,
            "step_response": step_skipped,
        },
        "wheels": {},
    }
    for wheel in WHEELS:
        entry = {
            "sweep_fit": fits[wheel],
            "gain": gains[wheel],
            "deadband": estimate_deadband(
                fits[wheel], summary.get("start_voltage_%s_v" % wheel),
                full_voltage),
        }
        if steps[wheel]:
            entry["step_response"] = analyze_step(steps[wheel])
        if stalls[wheel]:
            entry["stall"] = analyze_stall(stalls[wheel])
        report["wheels"][wheel] = entry
    return report


def profile_snippet(report):
    """Render the wheels.<side>.motor block of the individual profile."""
    lines = [
        "# Estimated by tools/measurement/analyze_motor.py from bench data.",
        "# Evidence: the measurement record (docs/measurement-analysis.md).",
        "# Applying the values to the real robot is decided separately",
        "# by the calibration issues (#69-#72).",
        "wheels:",
    ]
    for wheel in WHEELS:
        entry = report["wheels"][wheel]
        step = entry.get("step_response")
        if step:
            tau_line = "      time_constant_s: %.4f" % step["time_constant_s"]
        else:
            tau_line = "      time_constant_s: null  # no step-response data"
        lines += [
            "  %s:" % wheel,
            "    motor:",
            "      gain: %.4f" % entry["gain"],
            "      deadband_rad_per_s: %.4f"
            % entry["deadband"]["deadband_rad_per_s"],
            tau_line,
        ]
    return "\n".join(lines) + "\n"


def format_summary(report):
    lines = ["Motor characterization estimate (full-scale %.1f V)"
             % report["full_voltage_v"]]
    for wheel in WHEELS:
        entry = report["wheels"][wheel]
        fit = entry["sweep_fit"]
        dead = entry["deadband"]
        lines.append("")
        lines.append("%s wheel:" % wheel)
        lines.append("  sweep fit: %.1f rpm/V, dead voltage %.2f V, R^2 %.4f"
                     " (%d rotating points)"
                     % (fit["slope_rpm_per_v"], fit["dead_voltage_v"],
                        fit["r_squared"], fit["rotating_points"]))
        lines.append("  no-load current (OQ-03): %s A at %.1f V"
                     % (fit["no_load_current_a"], fit["no_load_voltage_v"]))
        lines.append("  gain: %.4f" % entry["gain"])
        lines.append("  deadband: %.3f rad/s (%s; fit cross-check %.3f)"
                     % (dead["deadband_rad_per_s"], dead["basis"],
                        dead["from_fit_rad_per_s"]))
        step = entry.get("step_response")
        if step:
            lines.append("  time constant: %.3f s (median of %d trial(s))"
                         % (step["time_constant_s"], len(step["trials"])))
        else:
            lines.append("  time constant: no step-response data")
        stall = entry.get("stall")
        if stall:
            if stall["stall_current_a"] is not None:
                lines.append("  stall current (OQ-04): %.2f A -> OQ-09: %s"
                             % (stall["stall_current_a"], stall["oq09"]))
            else:
                lines.append("  stall current (OQ-04): above %.2f A"
                             " -> OQ-09: %s"
                             % (stall["lower_bound_a"], stall["oq09"]))
    cross = report["gain_crosscheck"]
    if cross:
        lines.append("")
        lines.append("gain cross-check from rpm ratios: left %.4f,"
                     " right %.4f (%d points)"
                     % (cross["gain_left"], cross["gain_right"],
                        cross["points"]))
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Estimate motor-model parameters from a bench "
                    "measurement session directory.")
    parser.add_argument("session_dir",
                        help="directory holding voltage_sweep.csv, "
                             "stall_current.csv, step_response.csv and "
                             "summary.csv")
    parser.add_argument("--full-voltage", type=float,
                        default=FULL_VOLTAGE_DEFAULT,
                        help="top of the voltage sweep [V] (default: %(default)s)")
    parser.add_argument("--out", help="write the full report as JSON here")
    parser.add_argument("--profile-out",
                        help="write the profile wheels snippet as YAML here")
    args = parser.parse_args(argv)

    try:
        report = analyze_session(args.session_dir, args.full_voltage)
    except (OSError, ValueError) as exc:
        print("error: %s" % exc, file=sys.stderr)
        return 2
    sys.stdout.write(format_summary(report))
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(report, f, indent=2, sort_keys=True)
            f.write("\n")
    if args.profile_out:
        with open(args.profile_out, "w", encoding="utf-8") as f:
            f.write(profile_snippet(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
