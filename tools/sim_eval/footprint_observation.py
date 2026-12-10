"""Observe planar footprint overlap in a dynamic run (Issue #342).

The ego shape is the planar projection of the default DiffDrive
simulator colliders: the chassis box, the two wheel spheres and
the caster sphere.  Its chassis dimensions are exact simulator
declarations but provisional for the real robot; the wheel
diameter and separation are measured defaults, while representing
each wheel collider as a sphere is a simulator modelling choice.
An individual player profile can move the wheels without this
recording carrying the resolved geometry, so the caller must
explicitly select ``--vehicle-geometry sim-default`` and must not
use it for a profile-overridden run. The run and its parent are
checked for recorded profile inputs and wheel geometry overrides.

Actors are the boxes declared in scenario.yaml.  At each actor
truth sample inside the ego truth range, ego x/y are linearly
interpolated and ego yaw is interpolated along the shortest arc.
The result is therefore a sampled planar observation, not a
continuous check, physical-contact record, criterion or verdict.
Overlap, touching and gaps up to 1e-12 m have separation 0.
Height is ignored.

CLI: python3 -m tools.sim_eval.footprint_observation RUN_DIR
     --vehicle-geometry sim-default [--ego-truth PATH] [--out PATH]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from bisect import bisect_left
from pathlib import Path

from tools.sim_eval import scenario_def, write_run_manifest
from tools.sim_eval.eval_mapping import load_pose_csv
from tools.sim_eval.summarize_dynamic import load_ego_truth_csv

SIM_DEFAULT = {
    "chassis_length_m": 0.20,
    "chassis_width_m": 0.15,
    "wheel_diameter_m": 0.067183,
    "wheel_separation_m": 0.12873,
    "caster_radius_m": 0.015,
    "caster_forward_m": 0.08,
}
TOUCH_TOLERANCE_M = 1e-12
PROTECTED_OUTPUT_NAMES = {"dynamic_result.json", "result_summary.json"}


def _rotate(point, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * point[0] - s * point[1], s * point[0] + c * point[1])


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1])


def _rectangle(center, yaw, size):
    hx, hy = size[0] / 2.0, size[1] / 2.0
    return [_add(center, _rotate(p, yaw)) for p in
            ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy))]


def _edges(points):
    return list(zip(points, points[1:] + points[:1]))


def _point_segment_distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length2 = dx * dx + dy * dy
    if length2 == 0:
        return math.hypot(point[0] - start[0], point[1] - start[1])
    t = max(0.0, min(1.0, ((point[0] - start[0]) * dx
                           + (point[1] - start[1]) * dy) / length2))
    return math.hypot(point[0] - (start[0] + t * dx),
                      point[1] - (start[1] + t * dy))


def _rectangles_intersect(a, b):
    for points in (a, b):
        for start, end in _edges(points)[:2]:
            axis = (-(end[1] - start[1]), end[0] - start[0])
            pa = [p[0] * axis[0] + p[1] * axis[1] for p in a]
            pb = [p[0] * axis[0] + p[1] * axis[1] for p in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def _touch_separation(distance):
    return 0.0 if distance <= TOUCH_TOLERANCE_M else distance


def rectangle_separation(a, b):
    """Separation of two closed rectangles; 0 if they touch/overlap."""
    if _rectangles_intersect(a, b):
        return 0.0
    distance = min(_point_segment_distance(p, s, e)
                   for points, other in ((a, b), (b, a))
                   for p in points for s, e in _edges(other))
    return _touch_separation(distance)


def circle_rectangle_separation(center, radius, rect_center, yaw, size):
    local = _rotate((center[0] - rect_center[0],
                     center[1] - rect_center[1]), -yaw)
    dx = max(abs(local[0]) - size[0] / 2.0, 0.0)
    dy = max(abs(local[1]) - size[1] / 2.0, 0.0)
    return _touch_separation(math.hypot(dx, dy) - radius)


def interpolated_pose(series, sim_time):
    """Linear x/y and shortest-arc yaw at a time inside the series."""
    times = [sample[0] for sample in series]
    if not series or not times[0] <= sim_time <= times[-1]:
        return None
    index = bisect_left(times, sim_time)
    if index < len(series) and times[index] == sim_time:
        return series[index][1:]
    before, after = series[index - 1], series[index]
    fraction = (sim_time - before[0]) / (after[0] - before[0])
    yaw_delta = (after[3] - before[3] + math.pi) % (2 * math.pi) - math.pi
    return (before[1] + fraction * (after[1] - before[1]),
            before[2] + fraction * (after[2] - before[2]),
            before[3] + fraction * yaw_delta)


def ego_actor_separation(ego_pose, actor_pose, actor_size):
    """Minimum component separation and that component's name."""
    ego_center, ego_yaw = ego_pose[:2], ego_pose[2]
    actor_center, actor_yaw = actor_pose[:2], actor_pose[2]
    actor_rect = _rectangle(actor_center, actor_yaw, actor_size)
    values = [("chassis", rectangle_separation(
        _rectangle(ego_center, ego_yaw,
                   (SIM_DEFAULT["chassis_length_m"],
                    SIM_DEFAULT["chassis_width_m"])), actor_rect))]
    wheel_radius = SIM_DEFAULT["wheel_diameter_m"] / 2.0
    circles = (
        ("left_wheel", (0.0, SIM_DEFAULT["wheel_separation_m"] / 2.0),
         wheel_radius),
        ("right_wheel", (0.0, -SIM_DEFAULT["wheel_separation_m"] / 2.0),
         wheel_radius),
        ("caster", (SIM_DEFAULT["caster_forward_m"], 0.0),
         SIM_DEFAULT["caster_radius_m"]))
    for name, offset, radius in circles:
        center = _add(ego_center, _rotate(offset, ego_yaw))
        values.append((name, circle_rectangle_separation(
            center, radius, actor_center, actor_yaw, actor_size)))
    return min(values, key=lambda entry: entry[1])


def actor_observation(actor, ego, series):
    if actor.get("kind") != "box":
        raise ValueError(f"actor {actor.get('name')}: only box is supported")
    size = tuple(float(v) for v in actor["size"])
    if len(size) != 2 or not all(math.isfinite(v) and v > 0 for v in size):
        raise ValueError(f"actor {actor['name']}: size must be finite and positive")
    compared = []
    for sim_time, x, y, yaw in series:
        ego_pose = interpolated_pose(ego, sim_time)
        if ego_pose is not None:
            component, separation = ego_actor_separation(
                ego_pose, (x, y, yaw), size)
            compared.append((separation, sim_time, component,
                             ego_pose, (x, y, yaw)))
    if not compared:
        return {"declared_size_m": list(size), "compared_sample_count": 0,
                "overlap_or_touch_sample_count": 0,
                "min_separation_m": None, "sim_time": None,
                "ego_component": None, "ego_pose": None,
                "actor_pose": None}
    separation, sim_time, component, ego_pose, actor_pose = min(
        compared, key=lambda entry: (entry[0], entry[1]))
    pose = lambda p: {"x": p[0], "y": p[1], "yaw": p[2]}
    return {
        "declared_size_m": list(size),
        "compared_sample_count": len(compared),
        "overlap_or_touch_sample_count": sum(v[0] == 0.0 for v in compared),
        "min_separation_m": separation, "sim_time": sim_time,
        "ego_component": component, "ego_pose": pose(ego_pose),
        "actor_pose": pose(actor_pose)}


def _check_sim_default(run_dir):
    for directory in (run_dir, run_dir.parent):
        profile = directory / "params" / "profile.yaml"
        if profile.exists() or profile.is_symlink():
            raise ValueError(f"{profile}: supplied profile precludes sim-default")
        manifest = write_run_manifest.load_manifest(directory)
        sweep = manifest.get("sweep", {})
        parameters = sweep.get("parameters", {}) if isinstance(sweep, dict) else None
        manifest_path = directory / write_run_manifest.MANIFEST_NAME
        if not isinstance(parameters, dict):
            raise ValueError(f"{manifest_path}: invalid sweep metadata")
        for wheel in ("wheel_diameter_m", "wheel_separation_m"):
            key = f"profile.vehicle.{wheel}"
            if key in parameters and parameters[key] != SIM_DEFAULT[wheel]:
                raise ValueError(f"{manifest_path}: {key} differs from sim-default")


def _load_finite_truth(path, loader):
    samples = loader(path)
    for sim_time, x, y, yaw in samples:
        if not all(math.isfinite(v) for v in (sim_time, x, y, yaw)):
            raise ValueError(f"{path}: non-finite truth sample at time {sim_time}")
    return samples


def observe(run_dir, ego_truth_path=None):
    run_dir = Path(run_dir).resolve()
    _check_sim_default(run_dir)
    scenario_path = run_dir / "scenario.yaml"
    if not scenario_path.is_file():
        raise ValueError(f"{scenario_path}: no scenario declaration")
    doc = scenario_def.load(scenario_path)
    errors = scenario_def.validate(doc)
    if errors:
        raise ValueError(f"{scenario_path}: " + "; ".join(errors))
    truth_path = Path(ego_truth_path) if ego_truth_path else (
        run_dir / "truth.csv")
    if not truth_path.is_file():
        raise ValueError(f"{truth_path}: no ego truth recording")
    ego = _load_finite_truth(truth_path, load_ego_truth_csv)
    actors = {}
    for actor in doc.get("actors") or []:
        path = run_dir / f"actor_{actor['name']}.csv"
        actors[actor["name"]] = (actor_observation(
            actor, ego, _load_finite_truth(path, load_pose_csv))
            if path.is_file() else None)
    return {
        "scenario": doc["scenario"],
        "method": {
            "sample_times": "actor truth samples inside ego truth range",
            "ego_interpolation": "linear x/y; shortest-arc yaw",
            "plane": "map x/y projection; height ignored",
            "boundary": "overlap or gap at most 1e-12 m has separation 0",
            "limits": "sampled observation only; not continuous, "
                      "physical contact, a criterion or a verdict"},
        "vehicle_geometry": {
            "selection": "sim-default", **SIM_DEFAULT,
            "provenance": "default simulator colliders; chassis and "
                          "caster are provisional for the real robot, "
                          "wheel diameter/separation are measured "
                          "defaults, wheel spheres are simulator "
                          "modelling; do not use for profile overrides"},
        "ego_truth_file": truth_path.name, "actors": actors}


def _output_path(out, run_dir):
    resolved = out.resolve()
    run = Path(run_dir).resolve()
    protected = {(directory / name).resolve()
                 for directory in (run, run.parent)
                 for name in PROTECTED_OUTPUT_NAMES}
    if {out.name, resolved.name} & PROTECTED_OUTPUT_NAMES or resolved in protected:
        raise ValueError(f"{out}: output would replace a protected result")
    try:
        links = resolved.stat().st_nlink
    except FileNotFoundError:
        return resolved
    if links > 1:
        raise ValueError(f"{out}: output has multiple hard links")
    return resolved


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Observe sampled planar footprint separation "
                    "without judging the run.")
    parser.add_argument("run_dir")
    parser.add_argument("--vehicle-geometry", required=True,
                        choices=("sim-default",))
    parser.add_argument("--ego-truth", default=None)
    parser.add_argument("--out", default=None)
    args = parser.parse_args(argv)
    out = Path(args.out) if args.out else (
        Path(args.run_dir) / "footprint_observation.json")
    try:
        resolved_out = _output_path(out, args.run_dir)
        result = observe(args.run_dir, args.ego_truth)
        resolved_out.write_text(json.dumps(result, indent=2, allow_nan=False)
                                + "\n", encoding="utf-8")
    except (ValueError, OSError, KeyError, TypeError, OverflowError) as exc:
        print(f"footprint_observation: {exc}", file=sys.stderr)
        return 2
    print(f"wrote {out}: scenario={result['scenario']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
