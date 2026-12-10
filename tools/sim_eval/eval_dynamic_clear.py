"""Judge one dynamic_clear run (Issue #361).

The mapping and arrival criteria themselves stay where they are
(eval_mapping.py --scenario for the four outer walls,
verify_arrival.py for the G1/G2/G3 trials); this post-processor
only adds the dynamic validity conditions and combines the three
into one run record. It reads one run directory -- scenario.yaml,
phases.json, mapping_result.json, arrival_result.json, the mapping
phase's actor_<name>.csv and arrival_dynamic/actor_<name>.csv --
and writes <run>/dynamic_clear_result.json.

The actor's name, segment and speed come from scenario.yaml, not
from constants here. The declaration must keep this scenario's
shape (one pingpong actor starting at_start, two waypoints, one
speed, no dwell); anything else is an input error, because the
conditions below are written for that motion.

Each phase is checked over its own time window: mapping over
phases.json's run_start to run_end, arrival over the earliest
trial timing start_stamp_s to the latest end_stamp_s in
arrival_result.json (a trial without a usable timing makes the
phase invalid). Samples outside the window count for nothing.
Within the window, with the numbers fixed before the measurement:

- samples exist, the first is at most 0.5 s after the window
  start and the last at most 0.5 s before its end, and no sample
  interval exceeds 0.5 s;
- every sample is within 0.02 m of the declared segment;
- both waypoints are approached within 0.05 m;
- the recorded path length is 0.8 to 1.2 times
  speed * (last - first), so a parked or teleporting actor does
  not pass on coverage alone.

A missing required file, a failed validity condition or an
arrival overall.invalid of 1 or more makes the verdict
``invalid`` (no pass/fail is counted); a valid run is ``pass``
only when both existing judgements pass, and ``fail`` otherwise.
The output carries the validity record and copies of the mapping
and arrival summaries, nested: no top-level overall_pass, targets
or wall_reproduction, so the result summary converter does not
pick this file up. This run stays outside result_summary and the
suite aggregation.

CLI: python3 -m tools.sim_eval.eval_dynamic_clear RUN_DIR
Exit code 0 on pass, 1 on fail, 2 on invalid or input errors.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

from tools.sim_eval import scenario_def
from tools.sim_eval.eval_mapping import load_pose_csv

# Dynamic validity conditions (Issue #361), fixed before the
# measurement. Do not loosen them after a run.
MAX_EDGE_GAP_S = 0.5
MAX_SAMPLE_INTERVAL_S = 0.5
MAX_SEGMENT_DISTANCE_M = 0.02
MAX_WAYPOINT_DISTANCE_M = 0.05
PATH_LENGTH_RATIO = (0.8, 1.2)
EPS = 1e-9  # float-representation slack on the comparisons only


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _actor_declaration(doc, path):
    """(name, (start, end), speed) of the one declared actor."""
    errors = scenario_def.validate(doc)
    if errors:
        raise ValueError(f"{path}: " + "; ".join(errors))
    actors = doc.get("actors") or []
    if doc.get("scenario") != "dynamic_clear" or len(actors) != 1:
        raise ValueError(
            f"{path}: expected the dynamic_clear scenario with "
            "exactly one actor")
    actor = actors[0]
    points = []
    for waypoint in actor.get("waypoints") or []:
        if isinstance(waypoint, dict):
            if "dwell" in waypoint or "speed" in waypoint:
                raise ValueError(
                    f"{path}: a dwell or a per-waypoint speed is "
                    "outside this scenario's declared motion")
            waypoint = waypoint.get("at")
        points.append(tuple(float(value) for value in waypoint))
    if ("/" in actor["name"] or len(points) != 2
            or points[0] == points[1]
            or actor.get("mode") != "pingpong"
            or (actor.get("start") or {}).get("type") != "at_start"
            or not (_number(actor.get("speed"))
                    and actor["speed"] > 0)):
        raise ValueError(
            f"{path}: expected one pingpong actor starting "
            "at_start, with two distinct waypoints and a positive "
            "speed")
    return actor["name"], tuple(points), float(actor["speed"])


def _load_json(path):
    """A JSON mapping, or None when the file is not there."""
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except ValueError as exc:
        raise ValueError(f"{path}: cannot load JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a JSON mapping")
    return data


def _segment_distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    fraction = max(0.0, min(1.0, (
        (point[0] - start[0]) * dx + (point[1] - start[1]) * dy)
        / (dx * dx + dy * dy)))
    return math.hypot(point[0] - (start[0] + fraction * dx),
                      point[1] - (start[1] + fraction * dy))


def _phase(reasons, window=None, samples=None, measurements=None):
    return {"valid": not reasons,
            "window": ({"start": window[0], "end": window[1]}
                       if window else None),
            "sample_count": (len(samples)
                             if samples is not None else None),
            "measurements": measurements,
            "reasons": reasons}


def _check_phase(series, window, segment, speed):
    """The validity record of one phase's actor recording."""
    if any(not math.isfinite(value)
           for sample in series for value in sample):
        return _phase(["the actor recording holds a non-finite "
                       "sample"], window)
    start, end = window
    samples = [s for s in series if start <= s[0] <= end]
    if not samples:
        return _phase(["no actor samples inside the phase window"],
                      window, samples)
    first, last = samples[0][0], samples[-1][0]
    intervals = [b[0] - a[0] for a, b in zip(samples, samples[1:])]
    path_length = sum(math.hypot(b[1] - a[1], b[2] - a[2])
                      for a, b in zip(samples, samples[1:]))
    expected = speed * (last - first)
    measurements = {
        "first_sample_s": first,
        "last_sample_s": last,
        "start_gap_s": first - start,
        "end_gap_s": end - last,
        "max_sample_interval_s": max(intervals) if intervals else None,
        "max_segment_distance_m": max(
            _segment_distance(s[1:3], *segment) for s in samples),
        "waypoint_min_distances_m": [
            min(math.hypot(s[1] - point[0], s[2] - point[1])
                for s in samples) for point in segment],
        "path_length_m": path_length,
        "expected_path_length_m": expected,
    }
    reasons = []
    if measurements["start_gap_s"] > MAX_EDGE_GAP_S + EPS:
        reasons.append(
            f"first sample {measurements['start_gap_s']:.3f} s "
            f"after the window start (at most {MAX_EDGE_GAP_S} s)")
    if measurements["end_gap_s"] > MAX_EDGE_GAP_S + EPS:
        reasons.append(
            f"last sample {measurements['end_gap_s']:.3f} s "
            f"before the window end (at most {MAX_EDGE_GAP_S} s)")
    if (measurements["max_sample_interval_s"] is not None
            and measurements["max_sample_interval_s"]
            > MAX_SAMPLE_INTERVAL_S + EPS):
        reasons.append(
            "largest sample interval "
            f"{measurements['max_sample_interval_s']:.3f} s "
            f"(at most {MAX_SAMPLE_INTERVAL_S} s)")
    if measurements["max_segment_distance_m"] \
            > MAX_SEGMENT_DISTANCE_M + EPS:
        reasons.append(
            "a sample is "
            f"{measurements['max_segment_distance_m']:.3f} m from "
            f"the declared segment (at most "
            f"{MAX_SEGMENT_DISTANCE_M} m)")
    for point, distance in zip(
            segment, measurements["waypoint_min_distances_m"]):
        if distance > MAX_WAYPOINT_DISTANCE_M + EPS:
            reasons.append(
                f"waypoint {list(point)} approached only within "
                f"{distance:.3f} m (at most "
                f"{MAX_WAYPOINT_DISTANCE_M} m)")
    low, high = PATH_LENGTH_RATIO
    if not (low * expected - EPS <= path_length
            <= high * expected + EPS) or not expected:
        reasons.append(
            f"path length {path_length:.3f} m against speed * "
            f"(last - first) = {expected:.3f} m (ratio {low} to "
            f"{high})")
    return _phase(reasons, window, samples, measurements)


def _mapping_window(phases):
    start, end = phases.get("run_start"), phases.get("run_end")
    if not (_number(start) and _number(end) and end > start):
        return None, ["phases.json holds no usable run_start / "
                      "run_end window"]
    return (float(start), float(end)), []


def _arrival_window(result):
    trials = result.get("trials")
    if not isinstance(trials, list) or not trials:
        return None, ["arrival_result.json holds no trials"]
    starts, ends = [], []
    for trial in trials:
        timing = trial.get("timing") if isinstance(trial, dict) \
            else None
        if not isinstance(timing, dict) \
                or not _number(timing.get("start_stamp_s")) \
                or not _number(timing.get("end_stamp_s")) \
                or timing["end_stamp_s"] < timing["start_stamp_s"]:
            return None, ["a trial holds no usable timing "
                          "start_stamp_s / end_stamp_s"]
        starts.append(float(timing["start_stamp_s"]))
        ends.append(float(timing["end_stamp_s"]))
    if max(ends) <= min(starts):
        return None, ["the trial timings span no arrival window"]
    return (min(starts), max(ends)), []


def _recorded_phase(run, relative, window, window_reasons, actor):
    """One phase from its recording file and window, either absent."""
    reasons = list(window_reasons)
    if actor is None:
        reasons.append("scenario.yaml is missing, so the declared "
                       "actor is unknown")
        return _phase(reasons, window)
    path = run / relative
    if not path.is_file():
        reasons.append(f"{relative} is missing")
        return _phase(reasons, window)
    if window is None:
        return _phase(reasons)
    _name, segment, speed = actor
    return _check_phase(load_pose_csv(path), window, segment, speed)


def evaluate_run(run_dir):
    """The dynamic_clear_result.json payload of one run directory."""
    run = Path(run_dir)
    if not run.is_dir():
        raise ValueError(f"{run}: not a run directory")
    scenario_path = run / "scenario.yaml"
    actor = (_actor_declaration(scenario_def.load(scenario_path),
                                scenario_path)
             if scenario_path.is_file() else None)
    phases = _load_json(run / "phases.json")
    mapping = _load_json(run / "mapping_result.json")
    arrival = _load_json(run / "arrival_result.json")

    window, reasons = (_mapping_window(phases) if phases is not None
                       else (None, ["phases.json is missing"]))
    name = actor[0] if actor else "unknown"
    mapping_phase = _recorded_phase(
        run, f"actor_{name}.csv", window, reasons, actor)
    window, reasons = (_arrival_window(arrival)
                       if arrival is not None
                       else (None, ["arrival_result.json is missing"]))
    arrival_phase = _recorded_phase(
        run, f"arrival_dynamic/actor_{name}.csv", window, reasons,
        actor)

    extra = []
    if actor is None:
        extra.append("scenario.yaml is missing")
    if mapping is None:
        extra.append("mapping_result.json is missing")
    elif not isinstance(mapping.get("overall_pass"), bool):
        extra.append("mapping_result.json holds no overall_pass "
                     "judgement")
    overall = arrival.get("overall") if arrival else None
    if arrival is not None and not (
            isinstance(overall, dict)
            and isinstance(overall.get("ok"), bool)
            and type(overall.get("invalid")) is int
            and overall["invalid"] >= 0):
        extra.append("arrival_result.json holds no usable overall "
                     "judgement")
        overall = None
    elif overall and overall["invalid"] >= 1:
        extra.append(f"{overall['invalid']} arrival trial(s) "
                     "measurement-invalid")

    reasons = ([f"mapping: {reason}"
                for reason in mapping_phase["reasons"]]
               + [f"arrival: {reason}"
                  for reason in arrival_phase["reasons"]]
               + extra)
    valid = not reasons
    verdict = ("invalid" if not valid else
               "pass" if mapping["overall_pass"] and overall["ok"]
               else "fail")
    return {
        "scenario": "dynamic_clear",
        "actor": ({"name": actor[0],
                   "waypoints": [list(p) for p in actor[1]],
                   "speed": actor[2]} if actor else None),
        "validity": {"mapping": mapping_phase,
                     "arrival": arrival_phase,
                     "valid": valid,
                     "reasons": reasons},
        "mapping": ({key: mapping[key] for key in
                     ("scenario", "checks", "overall_pass",
                      "targets") if key in mapping}
                    if mapping is not None else None),
        "arrival": ({key: arrival[key]
                     for key in ("criteria", "overall")
                     if key in arrival}
                    if arrival is not None else None),
        "verdict": verdict,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Judge one dynamic_clear run (Issue #361).")
    parser.add_argument("run_dir")
    args = parser.parse_args(argv)
    try:
        result = evaluate_run(args.run_dir)
        out = Path(args.run_dir) / "dynamic_clear_result.json"
        out.write_text(json.dumps(result, indent=2) + "\n",
                       encoding="utf-8")
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    print(f"dynamic_clear: {result['verdict']}")
    for reason in result["validity"]["reasons"]:
        print(f"  {reason}")
    print(f"wrote {out}")
    return {"pass": 0, "fail": 1, "invalid": 2}[result["verdict"]]


if __name__ == "__main__":
    sys.exit(main())
