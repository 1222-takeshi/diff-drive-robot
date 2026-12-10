"""Evaluate recorded /odom poses against ground truth (Issue #68).

Reads an /odom recording and a ground-truth recording taken on the
same virtual timeline and aggregates the odometry error:

    --odom odom.csv    record_odom.py output (sec,nanosec,x,y,yaw)
    --truth truth.csv  record_truth.py output (sec,nanosec,x,y,yaw),
                       or a mock_pico run log truth.csv
                       (t_mono,t_virt,x,y,yaw_unwrapped,...), whose
                       time base is the t_virt column

Both stamps come from the same clock as the /odom stamps (the
simulator physics clock for record_truth.py, the virtual control
clock for mock_pico), so the two series are aligned sample by sample:
every /odom sample is paired with the nearest truth sample within
--match-tolerance seconds. The yaw stored by record_odom.py is
wrapped to (-pi, pi]; unwrapping it is this tool's job (see the
record_odom.py notes in README.md).

Relative comparison (acceptance criterion of Issue #68): the raw
offset between the odometry frame and the truth frame is arbitrary,
so the comparison is anchored on the stationary interval after a
reset. The mean odom-minus-truth offset over the anchor window
(--anchor-start, defaulting to the first matched sample, plus
--anchor-duration seconds) is removed from the whole series before
the errors are computed. A recording that spans a /sim/reset keeps
both the time reference and the pose jump (Issue #120); anchor after
the reset with --anchor-start in that case.

Exclusions (used by AC-R-3): intervals in which the real-time factor
deviates can be invalidated, so their samples do not enter the
aggregation. They are given explicitly with --exclude START:END (in
the shared virtual timeline, repeatable), or derived from a mock_pico
truth.csv with --rtf-tolerance: the RTF is computed per 1 s bucket of
virtual time from the t_mono/t_virt columns, and buckets whose RTF
deviates from 1.0 by more than the tolerance are invalidated. The
record_truth.py format carries no wall-clock column, so
--rtf-tolerance with such an input is an error rather than being
silently ignored.

Thresholds: no threshold has a default here. Each one is a CLI
parameter (--max-pos-error, --rms-pos-error, --final-pos-error, and
the yaw counterparts); a check line is printed only for the
thresholds actually given. With no thresholds the tool aggregates
and reports without a pass/fail verdict. The mock odometry criteria
AC-B-2..4 are not judged through these thresholds: they compare
stationary endpoints with a tail correction and have their own tool,
eval_mock_odom.py.

Prints the measurements, writes a JSON summary with --out, and exits
0 (every given check passed, or aggregation only), 1 (a given check
failed) or 2 (usage or input error). The evaluation core does not
depend on ROS. Reading a bag is out of scope, like for the other
tools in this set: record the samples first (record_odom.py,
record_truth.py), then judge them here.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import statistics
import sys

# Operational defaults (not judgement thresholds): how close in time
# a truth sample may be to count as the counterpart of an /odom
# sample, and how long the stationary anchor window is.
DEFAULT_MATCH_TOLERANCE = 0.05  # s
DEFAULT_ANCHOR_DURATION = 1.0   # s

# Virtual-time bucket over which the RTF is computed from a mock_pico
# truth.csv (the raw rows share t_virt values within a control cycle,
# so per-row factors would be meaningless).
RTF_BUCKET = 1.0  # s


def wrap_angle(angle):
    """Wrap an angle to (-pi, pi]."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


def unwrap_angles(yaws):
    """Make a wrapped yaw series continuous (jumps of 2*pi removed)."""
    unwrapped = []
    offset = 0.0
    previous = None
    for yaw in yaws:
        if previous is not None:
            step = yaw - previous
            if step > math.pi:
                offset -= 2.0 * math.pi
            elif step < -math.pi:
                offset += 2.0 * math.pi
        unwrapped.append(yaw + offset)
        previous = yaw
    return unwrapped


def stamp_to_seconds(sec, nanosec):
    return int(sec) + int(nanosec) / 1e9


def load_odom_csv(path):
    """Load a record_odom.py CSV into [(t, x, y, yaw)], time-sorted."""
    series = []
    with open(path, encoding="utf-8") as f:
        header = f.readline()
        if not header.startswith("sec,nanosec,x,y,yaw"):
            raise ValueError(f"{path}: unexpected header {header.strip()!r}")
        for line in f:
            parts = line.strip().split(",")
            if len(parts) != 5:
                continue
            sec, nanosec, x, y, yaw = parts
            series.append((stamp_to_seconds(sec, nanosec),
                           float(x), float(y), float(yaw)))
    series.sort(key=lambda row: row[0])
    return series


def load_truth_csv(path):
    """Load a truth CSV into (series, mono_pairs).

    series is [(t, x, y, yaw)] on the virtual timeline, time-sorted.
    mono_pairs is [(t_virt, t_mono)] for a mock_pico truth.csv (the
    #56 format), or None for a record_truth.py CSV, which has no
    wall-clock column.
    """
    series = []
    mono_pairs = None
    with open(path, encoding="utf-8") as f:
        header = f.readline()
        if header.startswith("sec,nanosec,x,y,yaw"):
            for line in f:
                parts = line.strip().split(",")
                if len(parts) != 5:
                    continue
                sec, nanosec, x, y, yaw = parts
                series.append((stamp_to_seconds(sec, nanosec),
                               float(x), float(y), float(yaw)))
        elif header.startswith("t_mono,t_virt"):
            mono_pairs = []
            for line in f:
                parts = line.strip().split(",")
                if len(parts) < 5:
                    continue
                t_mono = float(parts[0])
                t_virt = float(parts[1])
                series.append((t_virt, float(parts[2]), float(parts[3]),
                               float(parts[4])))
                mono_pairs.append((t_virt, t_mono))
        else:
            raise ValueError(f"{path}: unexpected header {header.strip()!r}")
    series.sort(key=lambda row: row[0])
    if mono_pairs is not None:
        mono_pairs.sort(key=lambda pair: pair[0])
    return series, mono_pairs


def match_samples(odom, truth, tolerance=DEFAULT_MATCH_TOLERANCE):
    """Pair every /odom sample with its nearest truth sample.

    Returns [(t, odom_pose, truth_pose)] in /odom time order, where a
    pose is an (x, y, yaw) triple. /odom samples whose nearest truth
    sample is farther than `tolerance` seconds are dropped.
    """
    if not truth:
        return []
    truth_times = [row[0] for row in truth]
    matched = []
    for (t, x, y, yaw) in odom:
        index = bisect.bisect_left(truth_times, t)
        best = None
        best_gap = None
        for candidate in (index - 1, index):
            if 0 <= candidate < len(truth):
                gap = abs(truth_times[candidate] - t)
                if best_gap is None or gap < best_gap:
                    best = truth[candidate]
                    best_gap = gap
        if best is not None and best_gap <= tolerance:
            matched.append((t, (x, y, yaw), (best[1], best[2], best[3])))
    return matched


def _yaw_differences(matched):
    """Continuous odom-minus-truth yaw difference per matched sample."""
    wrapped = [wrap_angle(odom_pose[2] - truth_pose[2])
               for (_t, odom_pose, truth_pose) in matched]
    return unwrap_angles(wrapped)


def compute_anchor_offset(matched, start, end):
    """Mean odom-minus-truth offset over the anchor window [start, end].

    Returns (dx, dy, dyaw, count). Raises ValueError when the window
    holds no matched sample.
    """
    dxs, dys, dyaws = [], [], []
    differences = _yaw_differences(matched)
    for (t, odom_pose, truth_pose), dyaw in zip(matched, differences):
        if start <= t <= end:
            dxs.append(odom_pose[0] - truth_pose[0])
            dys.append(odom_pose[1] - truth_pose[1])
            dyaws.append(dyaw)
    if not dxs:
        raise ValueError(
            f"no matched samples in the anchor window [{start}, {end}]")
    return (statistics.fmean(dxs), statistics.fmean(dys),
            statistics.fmean(dyaws), len(dxs))


def rtf_exclusion_intervals(mono_pairs, tolerance, bucket=RTF_BUCKET):
    """Virtual-time intervals whose RTF deviates from 1.0.

    mono_pairs is [(t_virt, t_mono)]. The RTF of one bucket is
    (last t_virt - first t_virt) / (last t_mono - first t_mono) over
    the bucket's rows; buckets deviating by more than `tolerance`
    are returned, adjacent ones merged, as [(start, end)].
    """
    buckets = {}
    for t_virt, t_mono in mono_pairs:
        key = math.floor(t_virt / bucket)
        buckets.setdefault(key, []).append((t_virt, t_mono))
    flagged = []
    for key in sorted(buckets):
        rows = buckets[key]
        if len(rows) < 2:
            continue
        d_virt = rows[-1][0] - rows[0][0]
        d_mono = rows[-1][1] - rows[0][1]
        if d_mono <= 0:
            continue
        if abs(d_virt / d_mono - 1.0) > tolerance:
            flagged.append((key * bucket, (key + 1) * bucket))
    merged = []
    for start, end in flagged:
        if merged and start <= merged[-1][1]:
            merged[-1] = (merged[-1][0], max(merged[-1][1], end))
        else:
            merged.append((start, end))
    return merged


def parse_interval(spec):
    """Parse an exclusion interval "START:END" into (start, end)."""
    parts = spec.split(":")
    if len(parts) != 2:
        raise ValueError(f"invalid interval {spec!r}, expected START:END")
    start, end = float(parts[0]), float(parts[1])
    if not start < end:
        raise ValueError(f"invalid interval {spec!r}, expected START < END")
    return (start, end)


def _in_intervals(t, intervals):
    return any(start <= t <= end for (start, end) in intervals)


def _stats(values):
    return {
        "max": max(values),
        "rms": math.sqrt(statistics.fmean([v * v for v in values])),
        "mean": statistics.fmean(values),
    }


# Threshold parameter name -> key of the measured value it judges.
THRESHOLD_MEASURES = {
    "max_pos_error": ("errors", "pos_max"),
    "max_yaw_error": ("errors", "yaw_max"),
    "rms_pos_error": ("errors", "pos_rms"),
    "rms_yaw_error": ("errors", "yaw_rms"),
    "final_pos_error": ("errors", "final_pos"),
    "final_yaw_error": ("errors", "final_yaw"),
}


def evaluate(odom, truth, anchor_start=None,
             anchor_duration=DEFAULT_ANCHOR_DURATION,
             match_tolerance=DEFAULT_MATCH_TOLERANCE,
             exclude_intervals=(), thresholds=None):
    """Aggregate the odometry error of `odom` against `truth`.

    Both series are [(t, x, y, yaw)] on the same timeline. Returns
    the result dict described in the module docstring; raises
    ValueError when there is nothing to aggregate.
    """
    matched = match_samples(odom, truth, tolerance=match_tolerance)
    if not matched:
        raise ValueError("no /odom sample matched a truth sample "
                         f"within {match_tolerance} s")
    intervals = list(exclude_intervals)
    kept = [entry for entry in matched
            if not _in_intervals(entry[0], intervals)]
    if not kept:
        raise ValueError("every matched sample falls in an excluded "
                         "interval")

    start = matched[0][0] if anchor_start is None else anchor_start
    end = start + anchor_duration
    dx, dy, dyaw, anchor_count = compute_anchor_offset(kept, start, end)

    differences = _yaw_differences(kept)
    pos_errors = []
    yaw_errors = []
    for (_t, odom_pose, truth_pose), diff in zip(kept, differences):
        pos_errors.append(math.hypot(
            (odom_pose[0] - dx) - truth_pose[0],
            (odom_pose[1] - dy) - truth_pose[1]))
        yaw_errors.append(abs(diff - dyaw))
    pos = _stats(pos_errors)
    yaw = _stats(yaw_errors)
    errors = {
        "pos_max": pos["max"], "pos_rms": pos["rms"], "pos_mean": pos["mean"],
        "yaw_max": yaw["max"], "yaw_rms": yaw["rms"], "yaw_mean": yaw["mean"],
        "final_pos": pos_errors[-1], "final_yaw": yaw_errors[-1],
    }

    checks = {}
    for name, threshold in (thresholds or {}).items():
        section, key = THRESHOLD_MEASURES[name]
        measured = errors[key] if section == "errors" else None
        checks[name] = {
            "measured": measured,
            "threshold": threshold,
            "pass": measured <= threshold,
        }
    overall = None
    if checks:
        overall = all(entry["pass"] for entry in checks.values())

    return {
        "counts": {
            "odom": len(odom),
            "truth": len(truth),
            "matched": len(matched),
            "excluded": len(matched) - len(kept),
            "used": len(kept),
        },
        "anchor": {
            "start": start,
            "end": end,
            "samples": anchor_count,
            "offset_x": dx,
            "offset_y": dy,
            "offset_yaw": dyaw,
        },
        "exclusions": {
            "intervals": [[s, e] for (s, e) in intervals],
            "excluded_samples": len(matched) - len(kept),
        },
        "errors": errors,
        "checks": checks,
        "overall_pass": overall,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Evaluate recorded /odom poses against ground "
                    "truth (see module docstring).")
    parser.add_argument("--odom", required=True,
                        help="record_odom.py output CSV")
    parser.add_argument("--truth", required=True,
                        help="record_truth.py output CSV, or a mock_pico "
                             "run log truth.csv")
    parser.add_argument("--out", help="write the JSON summary here")
    parser.add_argument("--anchor-start", type=float, default=None,
                        help="anchor window start on the shared timeline "
                             "(default: first matched sample)")
    parser.add_argument("--anchor-duration", type=float,
                        default=DEFAULT_ANCHOR_DURATION,
                        help="anchor window length in seconds "
                             f"(default: {DEFAULT_ANCHOR_DURATION})")
    parser.add_argument("--match-tolerance", type=float,
                        default=DEFAULT_MATCH_TOLERANCE,
                        help="max |dt| in seconds for pairing an /odom "
                             f"sample with a truth sample (default: "
                             f"{DEFAULT_MATCH_TOLERANCE})")
    parser.add_argument("--exclude", action="append", default=[],
                        metavar="START:END",
                        help="exclude this interval of the shared "
                             "timeline from the aggregation (repeatable)")
    parser.add_argument("--rtf-tolerance", type=float, default=None,
                        help="invalidate 1 s buckets whose RTF deviates "
                             "from 1.0 by more than this (mock_pico "
                             "truth.csv only)")
    for name in THRESHOLD_MEASURES:
        parser.add_argument(
            "--" + name.replace("_", "-"), type=float, default=None,
            help=f"judge the measured {name} against this limit "
                 "(no default; see module docstring)")
    args = parser.parse_args(argv)

    try:
        odom = load_odom_csv(args.odom)
        truth, mono_pairs = load_truth_csv(args.truth)
        if not odom or not truth:
            raise ValueError("empty odom or truth recording")
        intervals = [parse_interval(spec) for spec in args.exclude]
        if args.rtf_tolerance is not None:
            if mono_pairs is None:
                raise ValueError(
                    "--rtf-tolerance needs a mock_pico truth.csv "
                    "(t_mono/t_virt columns); the record_truth.py "
                    "format has no wall-clock column")
            intervals.extend(
                rtf_exclusion_intervals(mono_pairs, args.rtf_tolerance))
        thresholds = {}
        for name in THRESHOLD_MEASURES:
            value = getattr(args, name)
            if value is not None:
                thresholds[name] = value
        result = evaluate(
            odom, truth, anchor_start=args.anchor_start,
            anchor_duration=args.anchor_duration,
            match_tolerance=args.match_tolerance,
            exclude_intervals=intervals, thresholds=thresholds)
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    counts = result["counts"]
    print(f"samples: odom={counts['odom']} truth={counts['truth']} "
          f"matched={counts['matched']} excluded={counts['excluded']} "
          f"used={counts['used']}")
    anchor = result["anchor"]
    print(f"anchor: [{anchor['start']:.3f}, {anchor['end']:.3f}] "
          f"samples={anchor['samples']} "
          f"offset=({anchor['offset_x']:.4f} m, {anchor['offset_y']:.4f} m, "
          f"{anchor['offset_yaw']:.4f} rad)")
    if intervals:
        rendered = ", ".join(f"[{s:.3f}, {e:.3f}]" for (s, e) in intervals)
        print(f"exclusions: {rendered}")
    errors = result["errors"]
    print(f"pos error: max={errors['pos_max']:.4f} m "
          f"rms={errors['pos_rms']:.4f} m mean={errors['pos_mean']:.4f} m "
          f"final={errors['final_pos']:.4f} m")
    print(f"yaw error: max={errors['yaw_max']:.4f} rad "
          f"rms={errors['yaw_rms']:.4f} rad mean={errors['yaw_mean']:.4f} rad "
          f"final={errors['final_yaw']:.4f} rad")
    for name, entry in result["checks"].items():
        print(f"check {name}: measured={entry['measured']:.4f} "
              f"threshold={entry['threshold']:.4f} "
              f"{'PASS' if entry['pass'] else 'FAIL'}")
    if result["overall_pass"] is None:
        print("OVERALL: NOT JUDGED (no thresholds given)")
    else:
        print("OVERALL:", "PASS" if result["overall_pass"] else "FAIL")

    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(result, f, indent=2)
    if result["overall_pass"] is None:
        return 0
    return 0 if result["overall_pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
