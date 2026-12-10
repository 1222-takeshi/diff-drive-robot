"""Summarize a dynamic scenario run's recordings (Issue #329).

Reads one run directory -- scenario.yaml, events.jsonl, the
actor_<name>.csv truth recordings, truth.csv, the saved synthetic
grid (synthetic_grid.pgm / .yaml) and sonar_stamps.csv -- and writes
dynamic_result.json with the numbers needed to see what the dynamic
features did: the firing times of every event, each actor's sample
count, first and last sample, movement and yaw ranges, sample
intervals and closest approach to its declared waypoints, the
smallest truth centre-to-centre distance between the ego and each
actor (Issue #333), and the grid's occupied cells overall, near
each actor's recorded path, in each doorway rect and in each
object's footprint (the ghosting observation of
docs/psim-lsim-dynamic-scenarios-plan.md section 2).

Observation only: the probe scenario has no registered criteria, so
nothing here judges the run and the output carries no verdict.
scenario.yaml is required (it declares what to look for); every
other file is optional, a missing one is named in missing_files and
its section is null, which stays distinct from a recording that is
present but empty. The centre distance compares the actor samples
inside the ego truth's time range, with the ego position linearly
interpolated to each actor sample time; it is a distance between
recorded centres only, with no contact, footprint or threshold
reading. --ego-truth names the ego recording explicitly instead of
RUN_DIR/truth.csv -- the arrival phase's arrival_probe_truth.csv
(trial,sec,nanosec,x,y,yaw) next to an arrival_dynamic/ directory,
for example -- and a named file that is not there is an input
error, not a missing optional recording. An actor's path
vicinity is the cells whose centre lies within the footprint's
half diagonal of a recorded sample: an over-approximation of the cells the actor can have
covered, whatever its yaw was. Yaw ranges are the recorded values
as they are, so a series crossing the +-pi wrap spans the wrap.

CLI: python3 -m tools.sim_eval.summarize_dynamic RUN_DIR [--out PATH]
     [--ego-truth PATH]
The default output is RUN_DIR/dynamic_result.json. Exit code 0 on
success, 2 on usage or input errors.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
from bisect import bisect_left
from pathlib import Path

from tools.sim_eval import scenario_def
from tools.sim_eval.eval_mapping import (load_pose_csv, parse_pgm,
                                         stamp_to_seconds)

# Saved-grid pixel values (the map_server / grid_core convention).
PIXELS = {"occupied": 0, "unknown": 128, "free": 254}
EPS = 1e-9  # cell-boundary comparisons, m


def _pose(sample):
    t, x, y, yaw = sample
    return {"sim_time": t, "x": x, "y": y, "yaw": yaw}


def series_summary(series):
    """Counts, ends, ranges and intervals of a pose series."""
    intervals = [b[0] - a[0] for a, b in zip(series, series[1:])]
    return {
        "sample_count": len(series),
        "first": _pose(series[0]) if series else None,
        "last": _pose(series[-1]) if series else None,
        **{f"{axis}_range": ([min(s[i] for s in series),
                              max(s[i] for s in series)]
                             if series else None)
           for axis, i in (("x", 1), ("y", 2), ("yaw", 3))},
        "path_length_m": sum(math.hypot(b[1] - a[1], b[2] - a[2])
                             for a, b in zip(series, series[1:])),
        "median_sample_interval_sec": (statistics.median(intervals)
                                       if intervals else None),
        "max_sample_interval_sec": max(intervals) if intervals else None,
    }


def actor_summary(actor, series):
    summary = series_summary(series)
    points = [w["at"] if isinstance(w, dict) else w
              for w in actor["waypoints"]]
    summary["waypoint_min_distances"] = [
        {"waypoint": list(point),
         "min_distance_m": (min(math.hypot(s[1] - point[0],
                                           s[2] - point[1])
                                for s in series) if series else None)}
        for point in points]
    return summary


def load_ego_truth_csv(path):
    """Load ego truth in either recorded shape into [(t, x, y, yaw)].

    The mapping phase's truth.csv is sec,nanosec,x,y,yaw; the
    arrival drivers add a leading trial index
    (arrival_probe_truth.csv), which only groups the samples, so
    the series is the samples in sim-time order either way.
    """
    with open(path, encoding="utf-8") as f:
        if f.readline().strip() != "trial,sec,nanosec,x,y,yaw":
            return load_pose_csv(path)
        series = []
        for line in f:
            parts = line.strip().split(",")
            if len(parts) != 6:
                continue
            trial, sec, nanosec, x, y, yaw = parts
            int(trial)
            series.append((stamp_to_seconds(sec, nanosec),
                           float(x), float(y), float(yaw)))
    series.sort(key=lambda row: row[0])
    return series


def _interpolated_position(series, times, sim_time):
    """The (x, y) of a series at a sim time inside its range, or None."""
    if not series or not times[0] <= sim_time <= times[-1]:
        return None
    index = bisect_left(times, sim_time)
    if index < len(series) and times[index] == sim_time:
        return series[index][1:3]
    before, after = series[index - 1], series[index]
    fraction = (sim_time - before[0]) / (after[0] - before[0])
    return tuple(before[axis] + fraction * (after[axis] - before[axis])
                 for axis in (1, 2))


def center_distance_summary(ego, actor):
    """The smallest truth centre-to-centre distance, observation only.

    Actor samples inside the ego truth's time range are compared,
    with the ego position linearly interpolated to each actor
    sample time. Recorded centres only: no contact check, no
    footprint reading and no threshold.
    """
    times = [sample[0] for sample in ego]
    compared = []
    for sim_time, x, y, _yaw in actor:
        ego_position = _interpolated_position(ego, times, sim_time)
        if ego_position is not None:
            compared.append((math.hypot(x - ego_position[0],
                                        y - ego_position[1]),
                             sim_time, ego_position, (x, y)))
    if not compared:
        return {"compared_sample_count": 0,
                "min_center_distance_m": None, "sim_time": None,
                "ego_position": None, "actor_position": None}
    distance, sim_time, ego_position, actor_position = min(
        compared, key=lambda entry: entry[0])
    return {"compared_sample_count": len(compared),
            "min_center_distance_m": distance, "sim_time": sim_time,
            "ego_position": {"x": ego_position[0],
                             "y": ego_position[1]},
            "actor_position": {"x": actor_position[0],
                               "y": actor_position[1]}}


def events_summary(doc, path):
    """Firing times by event name; declared events keep an entry."""
    times = {event["name"]: [] for event in doc.get("events") or []}
    undeclared = []
    count = 0
    for number, line in enumerate(
            Path(path).read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        try:
            record = json.loads(line)
            name, sim_time = record["name"], float(record["sim_time"])
        except (ValueError, KeyError, TypeError) as exc:
            raise ValueError(f"{path}:{number}: bad event record: {exc}")
        count += 1
        if name not in times:
            times[name] = []
            undeclared.append(name)
        times[name].append(sim_time)
    return {"record_count": count,
            "by_name": {name: {"count": len(fired), "sim_times": fired}
                        for name, fired in times.items()},
            "undeclared_names": undeclared}


def sonar_summary(path):
    with open(path, encoding="utf-8") as f:
        reader = csv.reader(f)
        header = next(reader, None)
        if header is None or [h.strip() for h in header[:4]] != [
                "topic", "stamp_sec", "range_m", "tf_fallback"]:
            raise ValueError(f"{path}: unexpected header {header!r}")
        rows = [row for row in reader if len(row) >= 4]
    stamps = [float(row[1]) for row in rows]
    ranges = [float(row[2]) for row in rows if row[2].strip()]
    finite = [value for value in ranges if math.isfinite(value)]
    topics = {}
    for row in rows:
        topics[row[0].strip()] = topics.get(row[0].strip(), 0) + 1
    return {"reading_count": len(rows),
            "first_stamp": min(stamps) if stamps else None,
            "last_stamp": max(stamps) if stamps else None,
            "topics": topics,
            "finite_range_count": len(finite),
            "range_m": [min(finite), max(finite)] if finite else None,
            "tf_fallback_count": sum(row[3].strip() not in ("", "0")
                                     for row in rows)}


def _cell_counts(pixels, width, cells):
    values = [pixels[row * width + col] for col, row in cells]
    counts = {"cell_count": len(values)}
    counts.update({name: values.count(value)
                   for name, value in PIXELS.items()})
    counts["other"] = len(values) - sum(counts[name] for name in PIXELS)
    return counts


def grid_summary(doc, series_by_actor, pgm_path, yaml_path):
    width, height, pixels = parse_pgm(Path(pgm_path).read_bytes())
    summary = {"width": width, "height": height, "resolution_m": None,
               "origin": None,
               "cells": _cell_counts(
                   pixels, width,
                   [(c, r) for r in range(height) for c in range(width)]),
               "actor_path_vicinity": None, "doorways": None,
               "objects": None}
    if yaml_path is None:
        return summary
    import yaml

    meta = yaml.safe_load(Path(yaml_path).read_text(encoding="utf-8"))
    resolution = float(meta["resolution"])
    origin_x, origin_y = (float(v) for v in meta["origin"][:2])
    summary["resolution_m"] = resolution
    summary["origin"] = [origin_x, origin_y]

    def center(col, row):
        return (origin_x + (col + 0.5) * resolution,
                origin_y + (height - row - 0.5) * resolution)

    def rect_cells(x0, y0, x1, y1):
        return [(c, r) for r in range(height) for c in range(width)
                if x0 - EPS <= center(c, r)[0] <= x1 + EPS
                and y0 - EPS <= center(c, r)[1] <= y1 + EPS]

    def vicinity(series, radius):
        cells = set()
        for _, x, y, _ in series:
            cols = range(max(0, math.floor((x - radius - origin_x)
                                           / resolution) - 1),
                         min(width, math.floor((x + radius - origin_x)
                                               / resolution) + 2))
            rows = range(max(0, height - 2 - math.floor(
                             (y + radius - origin_y) / resolution)),
                         min(height, height + 1 - math.floor(
                             (y - radius - origin_y) / resolution)))
            cells.update((c, r) for r in rows for c in cols
                         if math.hypot(center(c, r)[0] - x,
                                       center(c, r)[1] - y) <= radius + EPS)
        return cells

    vicinity_by_actor = {}
    for actor in doc.get("actors") or []:
        series = series_by_actor.get(actor["name"])
        if not series:
            vicinity_by_actor[actor["name"]] = None
            continue
        radius = math.hypot(*actor["size"]) / 2.0
        vicinity_by_actor[actor["name"]] = {
            "radius_m": radius,
            **_cell_counts(pixels, width, vicinity(series, radius))}
    summary["actor_path_vicinity"] = vicinity_by_actor
    summary["doorways"] = {
        door["name"]: {"rect": list(door["rect"]),
                       **_cell_counts(pixels, width,
                                      rect_cells(*door["rect"]))}
        for door in doc.get("doorways") or []}
    summary["objects"] = {
        obj["name"]: _cell_counts(
            pixels, width,
            rect_cells(obj["center"][0] - obj["size"][0] / 2.0,
                       obj["center"][1] - obj["size"][1] / 2.0,
                       obj["center"][0] + obj["size"][0] / 2.0,
                       obj["center"][1] + obj["size"][1] / 2.0))
        for obj in doc.get("objects") or []}
    return summary


def summarize(run_dir, ego_truth_path=None):
    """The dynamic_result mapping for one run directory.

    ego_truth_path names the ego recording explicitly; without it
    the run directory's optional truth.csv is the ego truth.
    """
    run_dir = Path(run_dir)
    scenario_path = run_dir / "scenario.yaml"
    if not scenario_path.is_file():
        raise ValueError(f"{scenario_path}: no scenario declaration")
    doc = scenario_def.load(scenario_path)
    errors = scenario_def.validate(doc)
    if errors:
        raise ValueError(f"{scenario_path}: " + "; ".join(errors))
    missing = []

    def optional(name):
        path = run_dir / name
        if path.is_file():
            return path
        missing.append(name)
        return None

    events_path = optional("events.jsonl")
    actors, series_by_actor = {}, {}
    for actor in doc.get("actors") or []:
        path = optional(f"actor_{actor['name']}.csv")
        series = load_pose_csv(path) if path else None
        series_by_actor[actor["name"]] = series
        actors[actor["name"]] = (actor_summary(actor, series)
                                 if series is not None else None)
    if ego_truth_path is None:
        truth_path = optional("truth.csv")
    else:
        truth_path = Path(ego_truth_path)
        if not truth_path.is_file():
            raise ValueError(f"{truth_path}: no ego truth recording")
    ego = load_ego_truth_csv(truth_path) if truth_path else None
    pgm_path = optional("synthetic_grid.pgm")
    grid_yaml_path = optional("synthetic_grid.yaml")
    sonar_path = optional("sonar_stamps.csv")
    declared = {f"actor_{name}.csv" for name in actors}
    return {
        "scenario": doc["scenario"],
        "dynamic_features": sorted(scenario_def.dynamic_features(doc)),
        "missing_files": missing,
        "undeclared_actor_files": sorted(
            path.name for path in run_dir.glob("actor_*.csv")
            if path.name not in declared),
        "events": (events_summary(doc, events_path)
                   if events_path else None),
        "actors": actors,
        "ego_truth_file": truth_path.name if truth_path else None,
        "ego_truth": series_summary(ego) if ego is not None else None,
        "ego_actor_center_distances": {
            name: (center_distance_summary(ego, series)
                   if ego is not None and series is not None else None)
            for name, series in series_by_actor.items()},
        "grid": (grid_summary(doc, series_by_actor, pgm_path,
                              grid_yaml_path) if pgm_path else None),
        "sonar": sonar_summary(sonar_path) if sonar_path else None,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Summarize a dynamic scenario run's recordings "
                    "into dynamic_result.json (observation only).")
    parser.add_argument("run_dir", help="run directory to summarize")
    parser.add_argument("--out", default=None,
                        help="output path (default "
                             "RUN_DIR/dynamic_result.json)")
    parser.add_argument("--ego-truth", default=None,
                        help="ego truth CSV instead of "
                             "RUN_DIR/truth.csv; the arrival "
                             "drivers' trial,sec,nanosec,x,y,yaw "
                             "shape is read too")
    args = parser.parse_args(argv)
    out = Path(args.out) if args.out else (
        Path(args.run_dir) / "dynamic_result.json")
    try:
        result = summarize(args.run_dir, args.ego_truth)
        out.write_text(json.dumps(result, indent=2) + "\n",
                       encoding="utf-8")
    except (ValueError, OSError, KeyError, TypeError) as exc:
        print(f"summarize_dynamic: {exc}", file=sys.stderr)
        return 2
    print(f"wrote {out}: scenario={result['scenario']} "
          f"missing={result['missing_files']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
