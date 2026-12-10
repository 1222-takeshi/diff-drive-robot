"""Report arrival odometry coverage. Use --truth and --result for probe files."""

import argparse
from bisect import bisect_left, bisect_right
import csv
from decimal import Decimal
import json
import math
from pathlib import Path

NS = 1_000_000_000
TIMEOUT_NS = 300_000_000
COLUMNS = ("sec", "nanosec", "x", "y", "yaw")


def read_csv(path, *, truth=False):
    try:
        stream = path.open(encoding="utf-8-sig", newline="")
    except FileNotFoundError:
        return False, []
    rows = []
    with stream:
        reader = csv.DictReader(stream, strict=True)
        try:
            fields = reader.fieldnames
            if fields is None:
                return True, rows
            if not set(COLUMNS) <= set(fields) or len(set(fields)) != len(fields):
                raise ValueError("expected unique columns including " + ", ".join(COLUMNS))
            for row in reader:
                if None in row or None in row.values():
                    raise ValueError("row length differs from header")
                sec, nanosec = int(row["sec"]), int(row["nanosec"])
                if not 0 <= nanosec < NS:
                    raise ValueError("nanosec out of range")
                stamp = sec * NS + nanosec
                pose = tuple(float(row[key]) for key in COLUMNS[2:])
                if not all(map(math.isfinite, pose)):
                    raise ValueError("pose must be finite")
                trial = row.get("trial") if truth else None
                if trial is not None:
                    trial = trial.strip()
                    if not trial:
                        raise ValueError("empty trial")
                    if trial.lstrip("+-").isdecimal():
                        trial = int(trial)
                rows.append((stamp, pose, trial))
        except (ValueError, csv.Error) as exc:
            raise ValueError(f"{path}:{reader.line_num}: {exc}") from exc
    return True, rows


def reject_constant(value):
    raise ValueError(f"unexpected JSON constant {value}")


def result_intervals(path):
    """Return usable trial intervals and notes on result content that was skipped."""
    try:
        with path.open(encoding="utf-8-sig") as stream:
            data = json.load(stream, parse_float=Decimal, parse_constant=reject_constant)
    except FileNotFoundError:
        return [], []
    except (ValueError, ArithmeticError) as exc:
        # ArithmeticError: an exponent too large for Decimal to represent.
        raise ValueError(f"{path}: {exc}") from exc
    intervals, skipped = [], []

    def skip(reason, position=None, index=None):
        skipped.append({"position": position, "index": index, "reason": reason})

    if not isinstance(data, dict):
        skip("data_not_object")
        return intervals, skipped
    trials = data.get("trials")
    if not isinstance(trials, list):
        skip("trials_missing_or_not_list")
        return intervals, skipped
    for position, trial in enumerate(trials):
        if not isinstance(trial, dict):
            skip("trial_not_object", position, position)
            continue
        label = trial.get("index")
        if type(label) is not int:
            label = position
        timing = trial.get("timing")
        if not isinstance(timing, dict):
            skip("timing_missing_or_not_object", position, label)
            continue
        start, end = timing.get("start_stamp_s"), timing.get("end_stamp_s")
        if type(start) not in (int, Decimal) or type(end) not in (int, Decimal):
            skip("stamp_missing_or_not_number", position, label)
        elif not all(math.isfinite(float(str(s))) for s in (start, end)):
            skip("stamp_not_finite", position, label)
        elif start > end:
            skip("start_after_end", position, label)
        else:
            # Convert to the nearest nanosecond without binary float arithmetic.
            intervals.append((label, round(start * NS), round(end * NS)))
    return intervals, skipped


def seconds(stamp):
    return None if stamp is None else stamp / NS


def coverage(start, end, stamps):
    left, right = bisect_left(stamps, start), bisect_right(stamps, end)
    first = stamps[left] if left < right else None
    last = stamps[right - 1] if left < right else None
    return {
        "start_s": seconds(start),
        "end_s": seconds(end),
        "odom_rows_within": right - left,
        "odom_first_within_s": seconds(first),
        "odom_last_within_s": seconds(last),
        "start_offset_s": seconds(first - start) if first is not None else None,
        "end_offset_s": seconds(end - last) if last is not None else None,
        "has_odom_at_or_before_start": bool(stamps and stamps[0] <= start),
        "has_odom_at_or_after_end": bool(stamps and stamps[-1] >= end),
        "indeterminate_terminal": not stamps or stamps[-1] < end,
    }


def summarize_odom(present, rows):
    gaps = []
    changes = []
    for left, right in zip(rows, rows[1:]):
        delta = right[0] - left[0]
        if delta:
            changes.append((delta, left, right))
    for i, (delta, left, right) in enumerate(changes):
        if delta < TIMEOUT_NS:
            continue
        # Sustained timer-rate follow-up; allow jitter to need a
        # fifth interval before the 0.2 s span is reached.
        following = []
        for change in changes[i + 1:]:
            if not 25_000_000 <= change[0] <= 75_000_000:
                break
            following.append(change[0])
            if sum(following) >= 200_000_000:
                break
        candidate = len(following) >= 4 and sum(following) >= 200_000_000
        gaps.append({
            "from_s": seconds(left[0]),
            "to_s": seconds(right[0]),
            "gap_s": seconds(delta),
            "classification": "silent_candidate" if candidate else "indeterminate",
            "following_distinct_rows": len(changes) - i,
            "pose_changed_across_gap": left[1] != right[1],
        })
    backward = [-delta for delta, _, _ in changes if delta < 0]
    distinct = len({row[0] for row in rows})
    return {
        "present": present,
        "rows": len(rows),
        "distinct_stamps": distinct,
        "first_stamp_s": seconds(rows[0][0]) if rows else None,
        "last_stamp_s": seconds(rows[-1][0]) if rows else None,
        "span_s": seconds(rows[-1][0] - rows[0][0]) if rows else None,
        "monotonic_non_decreasing": not backward,
        "backward_steps": len(backward),
        "max_backward_s": seconds(max(backward, default=0)),
        "repeated_stamp_rows": len(rows) - distinct,
        "max_distinct_gap_s": seconds(max((delta for delta, _, _ in changes
                                           if delta > 0), default=0)),
        "gaps_at_least_timeout": gaps,
    }


def observe(run_dir, odom="arrival_odom.csv", truth="arrival_truth.csv",
            result="arrival_result.json"):
    root = Path(run_dir)
    odom_present, odom_rows = read_csv(root / odom)
    truth_present, truth_rows = read_csv(root / truth, truth=True)
    stamps = sorted(row[0] for row in odom_rows)
    truth_stamps = [row[0] for row in truth_rows]
    intervals, skipped = result_intervals(root / result)
    if not intervals:
        groups = {}
        for stamp, _, trial in truth_rows:
            if trial is not None:
                groups.setdefault(trial, []).append(stamp)
        intervals = [(trial, min(times), max(times)) for trial, times in groups.items()]
    return {
        "odom": summarize_odom(odom_present, odom_rows),
        "truth": {
            "present": truth_present,
            "rows": len(truth_rows),
            "range": coverage(min(truth_stamps), max(truth_stamps), stamps)
            if truth_stamps else None,
        },
        "trials": [dict(index=index, **coverage(start, end, stamps))
                   for index, start, end in intervals],
        "result_trial_diagnostics": skipped,
        "notes": [
            "Assumes the encoder_timeout default of 0.300 s and comparable clocks.",
            "First, last and span use receipt order. Stamp counts use global uniqueness.",
            "Gap checks collapse consecutive repeats in receipt order. The following "
            "stamp count includes the gap endpoint.",
            "A silent candidate can also reflect recording loss, a reset or stamp "
            "clamping. Short follow-up and terminal gaps are indeterminate.",
            "Absence of detected gaps in a covered interval is meaningful only under "
            "these assumptions and with a complete recording.",
        ],
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--odom", default="arrival_odom.csv")
    parser.add_argument("--truth", default="arrival_truth.csv")
    parser.add_argument("--result", default="arrival_result.json")
    args = parser.parse_args(argv)
    try:
        report = observe(args.run_dir, args.odom, args.truth, args.result)
    except ValueError as exc:
        parser.exit(2, f"{exc}\n")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
