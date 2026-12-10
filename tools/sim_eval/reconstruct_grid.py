"""Reconstruct a recorded run's synthetic grid offline (Issue #297).

The synthetic grid of a mapping run is composed live by
ddr_navigation's synthetic_grid node from the RTAB-Map cloud, the
sonar readings placed at the corrected robot pose, and the carved
trajectory. Issue #198's diagnosis of the scenario-A reproduction
shortfall rebuilt that grid offline from the run's recordings --
with the placement pose taken from different sources (truth,
odometry, the recorded map pose) to separate how much of the result
each source explains -- but the rebuild was a one-off script that
was not kept. This tool makes the reconstruction a reusable part of
the standard re-evaluation flow (docs/sim-eval-reevaluation.md):

    python3 -m tools.sim_eval.reconstruct_grid RUN_DIR --out-dir DIR
        [--pose-source map|truth|odom]
        [--params synthetic_grid_params_sim.yaml]
        [--hit-weight W] [--boundary-tolerance M] [--max-range M]
        [--sonar sonar_stamps.csv] [--cloud-points points.csv]
        [--live-grid synthetic_grid.pgm] [--report report.json]

Inputs are the run's recorded log unit: the sonar placement record
(sonar_stamps.csv, the grid node's own record of the readings it
placed: topic, stamp, raw range, TF-fallback flag), one pose series
per --pose-source (odom: odom.csv composed with map_pose.csv's
map -> odom correction -- the live-equivalent source, because the
node placed readings with the online TF, which is that composition;
map: map_pose.csv's graph-optimized pose, a post-hoc series that
the live composition did not use; truth: truth.csv), and the grid
parameters (defaults: the simulator placement's
synthetic_grid_params_sim.yaml in this repository). The default
source is odom: on the recorded runs it reproduces the saved live
grid almost exactly (Issue #198's diagnosis found the same
equivalence), while map and truth serve the factor separation.

The composition itself is not reimplemented: it reuses
ddr_navigation's grid_core.SyntheticGrid and the node's placement
functions (sensor_pose, project_sonar_range), so the offline grid
is built by the same code as the live one. Readings are placed at
the pose interpolated at their stamp; readings whose stamp falls
outside the pose series are skipped and counted. The trajectory
carve steps through the chosen pose series at the configured
period, mirroring the node's carve timer (the phase difference
against the live carve is one of the known residuals, see the
Issue #198 diagnosis, section 7).

The sonar record can run past the mapping phase (the grid node
keeps recording into the arrival phase of a session), while the
run's saved grid is the mapping-end snapshot. --until STAMP
restricts the reconstruction to readings up to a stamp (the
mapping phase's run_end, for a like-for-like rebuild); the
readings past it are counted in the report, not silently dropped.

Two deliberate differences from the live composition:

- The cloud layer is not part of the recorded log unit (the
  assembled cloud is not written to the run directory), so the
  reconstruction covers the sonar and trajectory layers only,
  unless cloud points are supplied with --cloud-points (a CSV with
  an x,y,z header), in which case they are fed through the same
  height band as the node.
- The sonar record does not carry the Range messages' max range.
  --max-range defaults to 4.0 m, the simulator sonar's
  HC-SR04-class default (DiffDriveSonarMath.DefaultRangeMax in
  robots-unity-sim); a placement with a different profile value
  must pass it explicitly.

Outputs go to --out-dir (never into the recorded run directory):
synthetic_grid.pgm / synthetic_grid.yaml in map_server format and
a JSON report with the effective parameters, the placement counts
and, when a live grid is available (RUN_DIR/synthetic_grid.pgm by
default, --live-grid to override), the cell-by-cell comparison
against it (agreement and occupied-cell IoU). The report is the
input record of the re-evaluation; the recorded run's own files
and verdicts are not modified. Exit code 0 on success, 2 on usage
or input errors. The judgement criteria are not touched: feed the
reconstructed grid to eval_mapping.py (reevaluate_run.py does the
whole chain) to re-judge the run.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]
                       / "ros2_ws" / "src" / "ddr_navigation"))

from ddr_navigation.grid_core import (  # noqa: E402
    FREE, OCCUPIED, UNKNOWN, GridSpec, SyntheticGrid, load_pgm,
    values_from_pgm)
from ddr_navigation.synthetic_grid_node import (  # noqa: E402
    project_sonar_range, sensor_pose)

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_PARAMS = (REPO_ROOT / "ros2_ws" / "src" / "ddr_navigation"
                  / "config" / "synthetic_grid_params_sim.yaml")
DEFAULT_MAX_RANGE = 4.0  # DiffDriveSonarMath.DefaultRangeMax (sim)

POSE_SOURCES = ("map", "truth", "odom")

# Node defaults (synthetic_grid_node._declare_parameters); the
# params file overrides them key by key.
PARAM_DEFAULTS = {
    "sonar_topics": ["/sonar/front", "/sonar/front_left",
                     "/sonar/front_right"],
    "sonar_offset_x": [0.10, 0.10, 0.10],
    "sonar_offset_y": [0.0, 0.05, -0.05],
    "sonar_offset_yaw": [0.0, 0.7853981633974483, -0.7853981633974483],
    "sonar_offset_tilt": [0.0, 0.0, 0.0],
    "sonar_hit_weight": 1.0,
    "sonar_boundary_tolerance": 0.0,
    "resolution": 0.05,
    "grid_width": 100,
    "grid_height": 100,
    "origin_x": -2.5,
    "origin_y": -2.5,
    "cloud_z_min": 0.03,
    "cloud_z_max": 1.0,
    "trajectory_radius": 0.12,
    "trajectory_period_sec": 0.2,
}


# --- recorded CSV inputs -------------------------------------------------

def load_sonar_csv(path):
    """Load a sonar placement record into a list of readings.

    Each reading is {"topic", "stamp", "range_m", "fallback"} with
    range_m None for an empty field; a recorded infinity stays
    infinite (grid_core treats it as a no-return, as the node did).
    """
    readings = []
    with open(path, encoding="utf-8") as f:
        reader = csv.reader(f)
        header = next(reader, None)
        if header is None or [h.strip() for h in header[:4]] != [
                "topic", "stamp_sec", "range_m", "tf_fallback"]:
            raise ValueError(f"{path}: unexpected header {header!r}")
        for row in reader:
            if len(row) < 4:
                continue
            range_text = row[2].strip()
            readings.append({
                "topic": row[0].strip(),
                "stamp": float(row[1]),
                "range_m": (None if range_text == ""
                            else float(range_text)),
                "fallback": row[3].strip() not in ("", "0"),
            })
    return readings


def _stamp_seconds(sec, nanosec):
    return int(sec) + int(nanosec) / 1e9


def load_pose_csv(path):
    """Load a sec,nanosec,x,y,yaw CSV into [(t, x, y, yaw)]."""
    series = []
    with open(path, encoding="utf-8") as f:
        header = f.readline()
        if not header.startswith("sec,nanosec,x,y,yaw"):
            raise ValueError(f"{path}: unexpected header "
                             f"{header.strip()!r}")
        for line in f:
            parts = line.strip().split(",")
            if len(parts) != 5:
                continue
            series.append((_stamp_seconds(parts[0], parts[1]),
                           float(parts[2]), float(parts[3]),
                           float(parts[4])))
    series.sort(key=lambda row: row[0])
    return series


def load_map_pose_csv(path):
    """Load a record_map_pose CSV into (optimized, correction).

    The correction series holds only the rows whose corr_* fields
    are present.
    """
    optimized, correction = [], []
    with open(path, encoding="utf-8") as f:
        header = f.readline()
        if not header.startswith("sec,nanosec,opt_x"):
            raise ValueError(f"{path}: unexpected header "
                             f"{header.strip()!r}")
        for line in f:
            parts = line.strip().split(",")
            if len(parts) != 8:
                continue
            t = _stamp_seconds(parts[0], parts[1])
            optimized.append((t, float(parts[2]), float(parts[3]),
                              float(parts[4])))
            if parts[5] != "":
                correction.append((t, float(parts[5]),
                                   float(parts[6]), float(parts[7])))
    optimized.sort(key=lambda row: row[0])
    correction.sort(key=lambda row: row[0])
    return optimized, correction


def load_cloud_points_csv(path):
    """Load cloud points from a CSV with an x,y,z header."""
    points = []
    with open(path, encoding="utf-8") as f:
        reader = csv.reader(f)
        header = next(reader, None)
        if header is None or [h.strip() for h in header[:3]] != [
                "x", "y", "z"]:
            raise ValueError(f"{path}: unexpected header {header!r}")
        for row in reader:
            if len(row) < 3:
                continue
            points.append((float(row[0]), float(row[1]),
                           float(row[2])))
    return points


# --- grid parameters ------------------------------------------------------

_KEY_RE = re.compile(r"^\s*([a-z][a-z0-9_]*)\s*:\s*(.*)$")


def _parse_scalar(text):
    text = text.strip()
    if len(text) >= 2 and text[0] == text[-1] and text[0] in "\"'":
        return text[1:-1]
    try:
        return float(text)
    except ValueError:
        return text


def parse_params_text(text):
    """Parse the flat key/value subset the grid params files use.

    Only the keys of PARAM_DEFAULTS are returned. Values are scalars
    or flow lists ([a, b, ...]) that may wrap over several lines;
    comments and unrelated keys are ignored. This is deliberately a
    small reader for these known files, not a YAML implementation.
    """
    values = {}
    pending_key = None
    pending_parts = []
    for raw_line in text.splitlines():
        line = raw_line.split("#", 1)[0]
        if pending_key is not None:
            pending_parts.append(line.strip())
            joined = " ".join(pending_parts)
            if "]" in joined:
                values[pending_key] = joined[:joined.index("]") + 1]
                pending_key = None
                pending_parts = []
            continue
        match = _KEY_RE.match(line)
        if not match:
            continue
        key, value = match.group(1), match.group(2).strip()
        if key not in PARAM_DEFAULTS:
            continue
        if value.startswith("[") and "]" not in value:
            pending_key = key
            pending_parts = [value]
            continue
        values[key] = value
    parsed = {}
    for key, value in values.items():
        if isinstance(value, str) and value.startswith("["):
            inner = value[1:value.rindex("]")]
            parsed[key] = [_parse_scalar(part)
                           for part in inner.split(",") if part.strip()]
        else:
            parsed[key] = _parse_scalar(value)
    return parsed


def load_params(path):
    """Effective grid parameters: node defaults + the file's values."""
    params = {key: (list(value) if isinstance(value, list) else value)
              for key, value in PARAM_DEFAULTS.items()}
    if path is not None:
        with open(path, encoding="utf-8") as f:
            params.update(parse_params_text(f.read()))
    topics = params["sonar_topics"]
    for key in ("sonar_offset_x", "sonar_offset_y", "sonar_offset_yaw",
                "sonar_offset_tilt"):
        if len(params[key]) != len(topics):
            raise ValueError(
                f"{key} has {len(params[key])} entries for "
                f"{len(topics)} sonar topics")
    return params


# --- pose series handling --------------------------------------------------

def wrap_angle(angle):
    """Wrap an angle to (-pi, pi]."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


def interpolate_pose(series, times, t):
    """Pose of a sorted series at time t, or None outside its span.

    Positions interpolate linearly; yaw interpolates along the
    shortest arc.
    """
    if not series or t < times[0] or t > times[-1]:
        return None
    index = bisect.bisect_left(times, t)
    if index < len(series) and times[index] == t:
        row = series[index]
        return (row[1], row[2], row[3])
    (t0, x0, y0, yaw0), (t1, x1, y1, yaw1) = (
        series[index - 1], series[index])
    alpha = (t - t0) / (t1 - t0)
    return (x0 + alpha * (x1 - x0), y0 + alpha * (y1 - y0),
            wrap_angle(yaw0 + alpha * wrap_angle(yaw1 - yaw0)))


def compose_pose(correction, odom):
    """Map-frame pose: the map -> odom correction applied to odom."""
    cx, cy, cyaw = correction
    ox, oy, oyaw = odom
    cos_yaw = math.cos(cyaw)
    sin_yaw = math.sin(cyaw)
    return (cx + ox * cos_yaw - oy * sin_yaw,
            cy + ox * sin_yaw + oy * cos_yaw,
            wrap_angle(cyaw + oyaw))


def odom_in_map_series(odom_series, correction_series):
    """The odometry series expressed in the map frame.

    The correction is interpolated at each odometry stamp and
    clamped to its own span; with no correction samples the
    correction is the identity throughout.
    """
    if not correction_series:
        return list(odom_series)
    corr_times = [row[0] for row in correction_series]

    def correction_at(t):
        if t <= corr_times[0]:
            row = correction_series[0]
            return (row[1], row[2], row[3])
        if t >= corr_times[-1]:
            row = correction_series[-1]
            return (row[1], row[2], row[3])
        return interpolate_pose(correction_series, corr_times, t)

    composed = []
    for (t, x, y, yaw) in odom_series:
        mx, my, myaw = compose_pose(correction_at(t), (x, y, yaw))
        composed.append((t, mx, my, myaw))
    return composed


def pose_series_for(run_dir, source):
    """The placement pose series of one source (see module docstring)."""
    run_dir = Path(run_dir)
    if source == "map":
        optimized, _correction = load_map_pose_csv(
            run_dir / "map_pose.csv")
        return optimized
    if source == "truth":
        return load_pose_csv(run_dir / "truth.csv")
    if source == "odom":
        odom = load_pose_csv(run_dir / "odom.csv")
        _optimized, correction = load_map_pose_csv(
            run_dir / "map_pose.csv")
        return odom_in_map_series(odom, correction)
    raise ValueError(f"unknown pose source {source!r}")


# --- reconstruction ---------------------------------------------------------

def carve_series(grid, series, radius, period):
    """Carve the trajectory disk along a pose series; returns count.

    Mirrors the node's carve timer: the first sample carves, then a
    sample carves once the period has elapsed since the last carve.
    """
    carves = 0
    last = None
    for (t, x, y, _yaw) in series:
        if last is None or t - last >= period:
            grid.carve_trajectory(x, y, radius)
            carves += 1
            last = t
    return carves


def build_grid(readings, series, params, max_range,
               cloud_points=None):
    """Compose the grid; returns (grid, placement statistics)."""
    spec = GridSpec(resolution=params["resolution"],
                    width=int(params["grid_width"]),
                    height=int(params["grid_height"]),
                    origin_x=params["origin_x"],
                    origin_y=params["origin_y"])
    grid = SyntheticGrid(
        spec, hit_weight=params["sonar_hit_weight"],
        boundary_tolerance=params["sonar_boundary_tolerance"])
    cloud_cells = None
    if cloud_points is not None:
        cloud_cells = grid.set_cloud_points(
            cloud_points, params["cloud_z_min"], params["cloud_z_max"])
    configs = {topic: (params["sonar_offset_x"][i],
                       params["sonar_offset_y"][i],
                       params["sonar_offset_yaw"][i],
                       params["sonar_offset_tilt"][i])
               for i, topic in enumerate(params["sonar_topics"])}
    times = [row[0] for row in series]
    stats = {"total": len(readings), "placed": 0, "hits": 0,
             "skipped_no_pose": 0, "skipped_unknown_topic": 0,
             "fallback": 0}
    for reading in readings:
        if reading["fallback"]:
            stats["fallback"] += 1
        config = configs.get(reading["topic"])
        if config is None:
            stats["skipped_unknown_topic"] += 1
            continue
        pose = interpolate_pose(series, times, reading["stamp"])
        if pose is None:
            stats["skipped_no_pose"] += 1
            continue
        offset_x, offset_y, offset_yaw, tilt = config
        sx, sy, syaw = sensor_pose(pose, offset_x, offset_y, offset_yaw)
        range_m, projected_max = project_sonar_range(
            reading["range_m"], max_range, tilt)
        if grid.add_sonar_reading(sx, sy, syaw, range_m, projected_max):
            stats["hits"] += 1
        stats["placed"] += 1
    stats["carves"] = carve_series(
        grid, series, params["trajectory_radius"],
        params["trajectory_period_sec"])
    if cloud_cells is not None:
        stats["cloud_cells"] = cloud_cells
    return grid, stats


def compare_values(reconstructed, live):
    """Cell-by-cell comparison of two occupancy value lists."""
    if len(reconstructed) != len(live):
        raise ValueError("grid sizes differ: "
                         f"{len(reconstructed)} vs {len(live)}")
    equal = 0
    both_occupied = recon_occupied = live_occupied = 0
    for recon_value, live_value in zip(reconstructed, live):
        if recon_value == live_value:
            equal += 1
        if recon_value == OCCUPIED:
            recon_occupied += 1
            if live_value == OCCUPIED:
                both_occupied += 1
        if live_value == OCCUPIED:
            live_occupied += 1
    union = recon_occupied + live_occupied - both_occupied
    return {
        "cells": len(reconstructed),
        "equal": equal,
        "agreement": equal / len(reconstructed) if reconstructed else 0.0,
        "occupied_reconstructed": recon_occupied,
        "occupied_live": live_occupied,
        "occupied_both": both_occupied,
        "occupied_iou": (both_occupied / union) if union else 1.0,
    }


def reconstruct(run_dir, out_dir, pose_source="odom", params_path=None,
                hit_weight=None, boundary_tolerance=None,
                max_range=DEFAULT_MAX_RANGE, sonar_path=None,
                cloud_points_path=None, live_grid_path=None,
                until=None):
    """Run the reconstruction; returns the report dict."""
    run_dir = Path(run_dir)
    out_dir = Path(out_dir)
    params = load_params(params_path)
    if hit_weight is not None:
        params["sonar_hit_weight"] = hit_weight
    if boundary_tolerance is not None:
        params["sonar_boundary_tolerance"] = boundary_tolerance
    all_readings = load_sonar_csv(
        sonar_path if sonar_path is not None
        else run_dir / "sonar_stamps.csv")
    skipped_after_until = 0
    readings = all_readings
    if until is not None:
        readings = [row for row in all_readings
                    if row["stamp"] <= until]
        skipped_after_until = len(all_readings) - len(readings)
    series = pose_series_for(run_dir, pose_source)
    if not series:
        raise ValueError(f"empty pose series for source {pose_source!r}")
    cloud_points = (load_cloud_points_csv(cloud_points_path)
                    if cloud_points_path is not None else None)
    grid, stats = build_grid(readings, series, params, max_range,
                             cloud_points=cloud_points)
    out_dir.mkdir(parents=True, exist_ok=True)
    pgm_path = grid.write_map_files(str(out_dir), "synthetic_grid")
    occupied, free, unknown = grid.counts()
    comparison = None
    live_path = (Path(live_grid_path) if live_grid_path is not None
                 else run_dir / "synthetic_grid.pgm")
    if live_path.is_file():
        width, height, pixels = load_pgm(str(live_path))
        live_values = values_from_pgm(width, height, pixels)
        comparison = compare_values(grid.occupancy_data(), live_values)
        comparison["live_grid"] = str(live_path)
    return {
        "tool": "reconstruct_grid.py",
        "run_dir": str(run_dir),
        "pose_source": pose_source,
        "params_path": str(params_path) if params_path else None,
        "max_range": max_range,
        "effective_params": {
            "sonar_hit_weight": params["sonar_hit_weight"],
            "sonar_boundary_tolerance":
                params["sonar_boundary_tolerance"],
            "trajectory_radius": params["trajectory_radius"],
            "trajectory_period_sec": params["trajectory_period_sec"],
            "cloud_z_min": params["cloud_z_min"],
            "cloud_z_max": params["cloud_z_max"],
        },
        "until": until,
        "sonar": {**{key: stats[key] for key in (
            "total", "placed", "hits", "skipped_no_pose",
            "skipped_unknown_topic", "fallback")},
            "recorded_total": len(all_readings),
            "skipped_after_until": skipped_after_until},
        "carves": stats["carves"],
        "cloud": ({"points": len(cloud_points),
                   "cells": stats.get("cloud_cells")}
                  if cloud_points is not None else None),
        "grid": {"occupied": occupied, "free": free,
                 "unknown": unknown},
        "live_comparison": comparison,
        "outputs": {"pgm": pgm_path,
                    "yaml": str(out_dir / "synthetic_grid.yaml")},
    }


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Reconstruct a recorded run's synthetic grid "
                    "offline (see module docstring).")
    parser.add_argument("run_dir",
                        help="recorded run directory (the log unit)")
    parser.add_argument("--out-dir", required=True,
                        help="where the reconstructed grid and the "
                             "report are written (outside RUN_DIR)")
    parser.add_argument("--pose-source", choices=POSE_SOURCES,
                        default="odom",
                        help="placement pose series (default odom: "
                             "odometry composed with the recorded "
                             "correction, the live-equivalent source)")
    parser.add_argument("--params",
                        help="grid params YAML (default: the "
                             "simulator placement's "
                             "synthetic_grid_params_sim.yaml)")
    parser.add_argument("--hit-weight", type=float,
                        help="override sonar_hit_weight")
    parser.add_argument("--boundary-tolerance", type=float,
                        help="override sonar_boundary_tolerance [m]")
    parser.add_argument("--max-range", type=float,
                        default=DEFAULT_MAX_RANGE,
                        help="sonar max range of the recorded "
                             "placement [m] (default 4.0, the "
                             "simulator sonar's default)")
    parser.add_argument("--sonar",
                        help="sonar record CSV (default: "
                             "RUN_DIR/sonar_stamps.csv)")
    parser.add_argument("--cloud-points",
                        help="CSV (x,y,z header) of cloud points to "
                             "compose as the cloud layer")
    parser.add_argument("--live-grid",
                        help="live grid PGM to compare against "
                             "(default: RUN_DIR/synthetic_grid.pgm "
                             "when present)")
    parser.add_argument("--until", type=float,
                        help="only place readings stamped at or "
                             "before this time [s] (e.g. the mapping "
                             "phase's run_end)")
    parser.add_argument("--report",
                        help="report JSON path (default: "
                             "OUT_DIR/reconstruction.json)")
    args = parser.parse_args(argv)

    params_path = (Path(args.params) if args.params else DEFAULT_PARAMS)
    try:
        report = reconstruct(
            args.run_dir, args.out_dir, pose_source=args.pose_source,
            params_path=params_path, hit_weight=args.hit_weight,
            boundary_tolerance=args.boundary_tolerance,
            max_range=args.max_range, sonar_path=args.sonar,
            cloud_points_path=args.cloud_points,
            live_grid_path=args.live_grid, until=args.until)
    except (OSError, ValueError, KeyError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    report_path = (Path(args.report) if args.report
                   else Path(args.out_dir) / "reconstruction.json")
    with open(report_path, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    sonar = report["sonar"]
    print(f"sonar readings: total={sonar['total']} "
          f"placed={sonar['placed']} hits={sonar['hits']} "
          f"skipped_no_pose={sonar['skipped_no_pose']} "
          f"skipped_unknown_topic={sonar['skipped_unknown_topic']} "
          f"skipped_after_until={sonar['skipped_after_until']}")
    grid_counts = report["grid"]
    print(f"grid: occupied={grid_counts['occupied']} "
          f"free={grid_counts['free']} unknown={grid_counts['unknown']}")
    comparison = report["live_comparison"]
    if comparison is not None:
        print(f"live comparison: agreement="
              f"{comparison['agreement']:.4f} occupied IoU="
              f"{comparison['occupied_iou']:.4f}")
    print(f"report: {report_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
