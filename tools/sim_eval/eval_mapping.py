"""Judge a Sim Cam mapping run against the pre-registered criteria.

Reads the recordings of one mapping run (see drive_mapping.py for
how the run is produced) and judges them against the criteria fixed
in docs/roadmap.md ("Sim Cam verification pre-registration", fixed
2026-11-28 before any result was seen; this tool does not loosen
them):

1. Loop closure: at least one loop closure is accepted during
   lap 2, and no misclosure occurs during lap 2. Acceptance and
   misclosure use the truth-comparison definition fixed for
   Issue #145's final verdict (docs/sim-cam-loop-verification.md):
   an accepted pair is an Info update with loop_closure_id > 0,
   attributed to the lap of the newer node's time (the update's
   own stamp; lap 2 starts at the phases' lap2_start), and a pair
   is a misclosure when the ground-truth poses at the two node
   times differ by more than 0.5 m in position or 0.6 rad in yaw.
   A pair whose partner node time is not among the recorded
   updates, or without a truth sample near either node time, is
   unjudgeable and does not count either way. Misclosures in
   lap 1 are recorded but not judged.
2. Final pose: at the end of the run, the graph-optimized pose
   differs from ground truth by at most 0.15 m and 0.20 rad.
3. Wall reproduction: in the synthetic occupancy grid, at least
   80% of the true wall cells of every wall (all four) are
   reproduced as occupied. True wall cells are the cells whose
   centres fall in the wall band of the known room geometry (the
   same rasterization as ddr_navigation's generate_sim_map.py:
   max(|x|, |y|) in [2.0, 2.05) on the 0.05 m grid over
   [-2.5, 2.5]^2).
4. RTAB-Map processing time is recorded (median and max), not
   judged.

With --scenario <name|path>, a run of one of the additional
scenarios registered in docs/sim-cam-extra-scenarios.md (Issue
#182, fixed 2026-11-29 before any result was seen) is judged
instead: the verdict is the reproduction rate only, generalized
from the four walls to every registered target -- the outer
walls (the definition above, unchanged) plus, for each inner
object, the footprint perimeter cells on the faces with at
least 0.35 m of enterable space beyond them (a corner cell
qualifies through either adjoining face). Loop closures, final
pose and processing time are still computed and recorded, but
they do not enter the scenario verdict; the recorded misclosure
count there keeps the before/after-worsening definition (see
judge_misclosures), unchanged.

Inputs (all produced by the record_* tools and drive_mapping):

    --truth truth.csv        record_truth.py output
    --odom odom.csv          record_odom.py output
    --map-pose map_pose.csv  record_map_pose.py output
    --info info              record_rtabmap_info.py output base
                             (info.csv and info_stats.json)
    --grid synthetic_grid.pgm  saved synthetic grid
    --phases phases.json     drive_mapping.py output

Prints the measurements and a PASS/FAIL line per criterion, writes
a JSON summary with --out, and exits 0 (PASS), 1 (FAIL) or 2
(usage or input error). The judgement core does not depend on ROS.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import statistics
import sys

# Pre-registered criteria (docs/roadmap.md). Do not loosen.
MIN_LAP2_CLOSURES = 1
MAX_MISCLOSURES = 0
MAX_FINAL_POS_ERROR = 0.15    # m
MAX_FINAL_YAW_ERROR = 0.20    # rad
MIN_WALL_RATE = 0.80

# Truth-comparison misclosure thresholds, fixed for Issue #145's
# final verdict (docs/sim-cam-loop-verification.md). Do not loosen.
MAX_PAIR_DISTANCE = 0.5    # m
MAX_PAIR_YAW_DIFF = 0.6    # rad

# Grid geometry, shared with the simulator maps.
RESOLUTION = 0.05
SIZE = 100
ORIGIN_X = -2.5
ORIGIN_Y = -2.5
WALL_INNER = 2.0
WALL_OUTER = 2.05

# How far from an event / phase boundary a pose sample may be.
POSE_TOLERANCE = 1.5  # s


def wrap_angle(angle):
    """Wrap an angle to (-pi, pi]."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


def stamp_to_seconds(sec, nanosec):
    return int(sec) + int(nanosec) / 1e9


def load_pose_csv(path):
    """Load a sec,nanosec,x,y,yaw CSV into [(t, x, y, yaw)]."""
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


def load_map_pose_csv(path):
    """Load a record_map_pose CSV into (optimized, correction) series."""
    optimized, correction = [], []
    with open(path, encoding="utf-8") as f:
        header = f.readline()
        if not header.startswith("sec,nanosec,opt_x"):
            raise ValueError(f"{path}: unexpected header {header.strip()!r}")
        for line in f:
            parts = line.strip().split(",")
            if len(parts) != 8:
                continue
            t = stamp_to_seconds(parts[0], parts[1])
            optimized.append((t, float(parts[2]), float(parts[3]),
                              float(parts[4])))
            if parts[5] != "":
                correction.append((t, float(parts[5]), float(parts[6]),
                                   float(parts[7])))
    optimized.sort(key=lambda row: row[0])
    correction.sort(key=lambda row: row[0])
    return optimized, correction


def load_info_csv(path):
    """Load a record_rtabmap_info CSV into [(t, ref_id, loop_closure_id)]."""
    rows = []
    with open(path, encoding="utf-8") as f:
        header = f.readline()
        if not header.startswith("sec,nanosec,ref_id,loop_closure_id"):
            raise ValueError(f"{path}: unexpected header {header.strip()!r}")
        for line in f:
            parts = line.strip().split(",")
            if len(parts) != 4:
                continue
            rows.append((stamp_to_seconds(parts[0], parts[1]),
                         int(parts[2]), int(parts[3])))
    rows.sort(key=lambda row: row[0])
    return rows


def nearest_pose(series, t, tolerance=POSE_TOLERANCE):
    """The sample closest to `t`, or None when farther than `tolerance`."""
    best = None
    best_gap = None
    for sample in series:
        gap = abs(sample[0] - t)
        if best_gap is None or gap < best_gap:
            best = sample
            best_gap = gap
    if best is None or best_gap > tolerance:
        return None
    return best


def pose_error(estimate, truth):
    """(position error [m], yaw error [rad]) of estimate vs truth poses."""
    pos = math.hypot(estimate[1] - truth[1], estimate[2] - truth[2])
    yaw = abs(wrap_angle(estimate[3] - truth[3]))
    return pos, yaw


def closure_events(info_rows):
    """Loop closure event times: one per Info update with an id > 0."""
    return [t for (t, _ref_id, loop_id) in info_rows if loop_id > 0]


def judge_misclosures(events, optimized, truth,
                      before_offset=2.0, after_offset=3.0):
    """Judge each loop closure event against ground truth.

    For every event, the optimized pose error is measured shortly
    before the event and shortly after it (once the graph
    optimization triggered by the event has settled). An event whose
    error grew in position or in yaw counts as a misclosure, per the
    pre-registered definition. Events without samples on both sides
    are reported as unjudgeable and do not count either way.
    """
    judged = []
    for t in events:
        opt_before = nearest_pose(optimized, t - before_offset)
        truth_before = nearest_pose(truth, t - before_offset)
        opt_after = nearest_pose(optimized, t + after_offset)
        truth_after = nearest_pose(truth, t + after_offset)
        entry = {"t": t}
        if None in (opt_before, truth_before, opt_after, truth_after):
            entry["judgeable"] = False
            judged.append(entry)
            continue
        pos_before, yaw_before = pose_error(opt_before, truth_before)
        pos_after, yaw_after = pose_error(opt_after, truth_after)
        entry.update({
            "judgeable": True,
            "pos_before": pos_before, "yaw_before": yaw_before,
            "pos_after": pos_after, "yaw_after": yaw_after,
            "worsened": pos_after > pos_before or yaw_after > yaw_before,
        })
        judged.append(entry)
    return judged


def accepted_pairs(info_rows):
    """Accepted loop closure pairs: [(t, ref_id, loop_closure_id)].

    One entry per Info update that accepted a loop closure
    (loop_closure_id > 0). The update's own node is ref_id,
    created at t; loop_closure_id is the older node it matched.
    """
    return [(t, ref_id, loop_id)
            for (t, ref_id, loop_id) in info_rows if loop_id > 0]


def node_times(info_rows):
    """Node creation times: {ref_id: t} over all Info updates.

    The first update carrying a ref_id is the one that created
    the node, so the first occurrence wins.
    """
    times = {}
    for (t, ref_id, _loop_id) in info_rows:
        times.setdefault(ref_id, t)
    return times


def judge_loop_pairs(info_rows, truth, lap2_start):
    """Judge accepted loop closure pairs against ground truth.

    The truth-comparison definition fixed for Issue #145's final
    verdict (docs/sim-cam-loop-verification.md): a pair is
    attributed to the lap of its newer node's time (lap 2 from
    lap2_start on), and it is a misclosure when the ground-truth
    poses at the two node times differ by more than
    MAX_PAIR_DISTANCE in position or MAX_PAIR_YAW_DIFF in yaw.
    A pair whose partner node time is not among the recorded
    updates, or without a truth sample near either node time, is
    unjudgeable and does not count either way.
    """
    times = node_times(info_rows)
    judged = []
    for (t, ref_id, loop_id) in accepted_pairs(info_rows):
        partner_t = times.get(loop_id)
        entry = {"t": t, "ref_id": ref_id, "loop_closure_id": loop_id,
                 "partner_t": partner_t, "lap2": t >= lap2_start}
        truth_new = (nearest_pose(truth, t)
                     if partner_t is not None else None)
        truth_old = (nearest_pose(truth, partner_t)
                     if partner_t is not None else None)
        if truth_new is None or truth_old is None:
            entry["judgeable"] = False
            judged.append(entry)
            continue
        distance, yaw_diff = pose_error(truth_new, truth_old)
        entry.update({
            "judgeable": True,
            "distance": distance,
            "yaw_diff": yaw_diff,
            "misclosure": (distance > MAX_PAIR_DISTANCE
                           or yaw_diff > MAX_PAIR_YAW_DIFF),
        })
        judged.append(entry)
    return judged


def parse_pgm(data):
    """Parse binary PGM (P5) bytes into (width, height, pixel bytes)."""
    tokens = []
    index = 0
    while len(tokens) < 4:
        # Skip whitespace and comments.
        while index < len(data) and data[index:index + 1].isspace():
            index += 1
        if data[index:index + 1] == b"#":
            while index < len(data) and data[index:index + 1] != b"\n":
                index += 1
            continue
        start = index
        while index < len(data) and not data[index:index + 1].isspace():
            index += 1
        tokens.append(data[start:index])
    index += 1  # single whitespace after maxval
    if tokens[0] != b"P5":
        raise ValueError("not a binary PGM (P5)")
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval != 255:
        raise ValueError(f"unsupported PGM maxval {maxval}")
    pixels = data[index:index + width * height]
    if len(pixels) != width * height:
        raise ValueError("PGM pixel data is truncated")
    return width, height, pixels


def cell_center(col, row, size=SIZE):
    """Map coordinates of a cell centre. Row 0 is the top row (max y)."""
    x = ORIGIN_X + (col + 0.5) * RESOLUTION
    y = ORIGIN_Y + (size - row - 0.5) * RESOLUTION
    return x, y


def wall_cells():
    """True wall cells per wall: {name: [(col, row), ...]}.

    A cell belongs to a wall when its centre lies in the wall band
    on that side and within the room's extent on the other axis
    (corner cells belong to both adjoining walls).
    """
    walls = {"east": [], "west": [], "north": [], "south": []}
    for row in range(SIZE):
        for col in range(SIZE):
            x, y = cell_center(col, row)
            if max(abs(x), abs(y)) < WALL_INNER or max(abs(x), abs(y)) >= WALL_OUTER:
                continue
            if x > 0 and abs(x) >= WALL_INNER and abs(y) <= WALL_OUTER:
                walls["east"].append((col, row))
            if x < 0 and abs(x) >= WALL_INNER and abs(y) <= WALL_OUTER:
                walls["west"].append((col, row))
            if y > 0 and abs(y) >= WALL_INNER and abs(x) <= WALL_OUTER:
                walls["north"].append((col, row))
            if y < 0 and abs(y) >= WALL_INNER and abs(x) <= WALL_OUTER:
                walls["south"].append((col, row))
    return walls


def wall_reproduction(pixels, width, height):
    """Per-wall fraction of true wall cells reproduced as occupied.

    Occupied in the saved PGM is pixel value 0 (the map_server /
    grid_core convention: 0 occupied, 128 unknown, 254 free).
    """
    if (width, height) != (SIZE, SIZE):
        raise ValueError(f"grid is {width}x{height}, expected {SIZE}x{SIZE}")
    rates = {}
    for name, cells in wall_cells().items():
        occupied = sum(
            1 for (col, row) in cells if pixels[row * width + col] == 0)
        rates[name] = occupied / len(cells) if cells else 0.0
    return rates


def extract_processing_time(stats):
    """Processing time [s] from an Info statistics map, or None.

    RTAB-Map reports its per-update totals in milliseconds under
    "Timing/Total/ms" (core) and "RtabmapROS/TimeTotal/ms" (ROS wrapper);
    prefer those exact keys and fall back to a name heuristic.
    """
    for key in ("Timing/Total/ms", "RtabmapROS/TimeTotal/ms"):
        if key in stats:
            return float(stats[key]) / 1000.0
    for key, value in stats.items():
        lowered = key.lower()
        if "processing" in lowered and "time" in lowered:
            return float(value)
    return None


def processing_time_summary(stats_list):
    """(median, max, count) of the per-update processing times."""
    times = []
    for stats in stats_list:
        value = extract_processing_time(stats)
        if value is not None:
            times.append(value)
    if not times:
        return None
    return {
        "median": statistics.median(times),
        "max": max(times),
        "count": len(times),
    }


def final_pose_records(truth, odom, optimized, correction, t_end):
    """Final-pose record entries at `t_end` (shared by both judgements).

    Optimized and raw-odometry errors against ground truth, the
    final map->odom correction, and the worst optimized position
    error over the whole run (context, not a criterion).
    """
    opt_final = nearest_pose(optimized, t_end)
    truth_final = nearest_pose(truth, t_end)
    odom_final = nearest_pose(odom, t_end)
    final = {}
    if None not in (opt_final, truth_final):
        pos, yaw = pose_error(opt_final, truth_final)
        final["optimized_pos_error"] = pos
        final["optimized_yaw_error"] = yaw
    if None not in (odom_final, truth_final):
        pos, yaw = pose_error(odom_final, truth_final)
        final["odom_pos_error"] = pos
        final["odom_yaw_error"] = yaw
    corr_final = nearest_pose(correction, t_end) if correction else None
    if corr_final is not None:
        final["correction_translation"] = math.hypot(
            corr_final[1], corr_final[2])
        final["correction_yaw"] = abs(wrap_angle(corr_final[3]))

    worst_pos = 0.0
    for sample in optimized:
        truth_sample = nearest_pose(truth, sample[0], tolerance=0.5)
        if truth_sample is not None:
            pos, _yaw = pose_error(sample, truth_sample)
            worst_pos = max(worst_pos, pos)
    final["optimized_worst_pos_error"] = worst_pos
    return final


def judge_mapping(truth, odom, optimized, correction, info_rows,
                  stats_list, pixels, width, height, phases):
    """Assemble the full judgement as a dict (see module docstring)."""
    t_end = phases["run_end"]
    lap2_start = phases["lap2_start"]

    pairs = judge_loop_pairs(info_rows, truth, lap2_start)
    lap2_pairs = [entry for entry in pairs if entry["lap2"]]
    lap2_misclosure_count = sum(
        1 for entry in lap2_pairs
        if entry.get("judgeable") and entry["misclosure"])
    lap1_misclosure_count = sum(
        1 for entry in pairs
        if entry.get("judgeable") and entry["misclosure"]
        and not entry["lap2"])
    unjudgeable = sum(1 for entry in pairs if not entry.get("judgeable"))

    final = final_pose_records(truth, odom, optimized, correction,
                                t_end)

    walls = wall_reproduction(pixels, width, height)
    processing = processing_time_summary(stats_list)

    checks = {
        "lap2_loop_closures": len(lap2_pairs) >= MIN_LAP2_CLOSURES,
        "no_misclosures": lap2_misclosure_count <= MAX_MISCLOSURES,
        "final_pose": (
            final.get("optimized_pos_error", math.inf) <= MAX_FINAL_POS_ERROR
            and final.get("optimized_yaw_error", math.inf) <= MAX_FINAL_YAW_ERROR),
        "wall_reproduction": all(
            rate >= MIN_WALL_RATE for rate in walls.values()),
    }
    return {
        "checks": checks,
        "overall_pass": all(checks.values()),
        "loop_closures": {
            "total": len(pairs),
            "lap2": len(lap2_pairs),
            "lap2_times": [entry["t"] for entry in lap2_pairs],
            "misclosures": lap2_misclosure_count,
            "misclosures_lap1": lap1_misclosure_count,
            "unjudgeable": unjudgeable,
            "events": pairs,
        },
        "final_pose": final,
        "wall_reproduction": walls,
        "processing_time": processing,
    }


# --- Additional scenarios (docs/sim-cam-extra-scenarios.md) ------
#
# The target-cell definition below is the one registered for
# Issue #182; the registered counts it produces (outer walls 82
# per side, A1/A2 28, A3/A4/A5 16, P1a 88, P1b 36, P2 36, P3 30)
# are pinned by the unit tests.

# A face of an inner object is evaluated only when the enterable
# space beyond it is at least this wide (registered definition).
MIN_FACE_CLEARANCE_M = 0.35


def load_scenario(path):
    """Load a scenario definition YAML (tools/sim_eval/scenarios/)."""
    import yaml

    try:
        with open(path, encoding="utf-8") as f:
            scenario = yaml.safe_load(f)
    except yaml.YAMLError as exc:
        raise ValueError(f"{path}: invalid YAML: {exc}") from exc
    if not isinstance(scenario, dict) or "scenario" not in scenario:
        raise ValueError(f"{path}: not a scenario definition")
    return scenario


def scenario_file(name_or_path):
    """Resolve a scenario name or path to its YAML file.

    A path that exists is used as-is; otherwise the name is
    looked up in the scenarios directory next to this file.
    """
    if os.path.exists(name_or_path):
        return name_or_path
    filename = (name_or_path if name_or_path.endswith(".yaml")
                else name_or_path + ".yaml")
    candidate = os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "scenarios",
        filename)
    if os.path.exists(candidate):
        return candidate
    raise ValueError(f"scenario not found: {name_or_path}")


def object_rect(obj):
    """(x0, y0, x1, y1) of an object's footprint rectangle."""
    cx, cy = obj["center"]
    sx, sy = obj["size"]
    return (cx - sx / 2.0, cy - sy / 2.0, cx + sx / 2.0, cy + sy / 2.0)


def rect_cells(rect):
    """Cells whose centres lie in the rectangle (x0, y0, x1, y1)."""
    x0, y0, x1, y1 = rect
    cells = []
    for row in range(SIZE):
        for col in range(SIZE):
            x, y = cell_center(col, row)
            if (x0 - 1e-9 <= x <= x1 + 1e-9
                    and y0 - 1e-9 <= y <= y1 + 1e-9):
                cells.append((col, row))
    return cells


def footprint_cells(obj):
    """All cells whose centres lie in an object's footprint."""
    return set(rect_cells(object_rect(obj)))


def _outside_directions(cell, cells):
    """Faces of a footprint a cell touches from inside.

    The set of directions (E/W/N/S) in which the cell's
    4-neighbour leaves the footprint; a perimeter cell has at
    least one, a corner cell has two.
    """
    col, row = cell
    directions = set()
    if (col + 1, row) not in cells:
        directions.add("E")
    if (col - 1, row) not in cells:
        directions.add("W")
    if (col, row - 1) not in cells:
        directions.add("N")
    if (col, row + 1) not in cells:
        directions.add("S")
    return directions


def face_clearance(obj, face, objects):
    """Free width [m] beyond one face of an object.

    Measured from the face to the room's inner wall (at
    +-WALL_INNER) or to the nearest other object whose span
    overlaps the face's span, whichever comes first.
    """
    x0, y0, x1, y1 = object_rect(obj)
    others = [object_rect(other) for other in objects
              if other is not obj]
    if face == "E":
        best = WALL_INNER - x1
        for (a, b, _c, d) in others:
            if a >= x1 and min(y1, d) - max(y0, b) > 1e-9:
                best = min(best, a - x1)
    elif face == "W":
        best = x0 + WALL_INNER
        for (_a, b, c, d) in others:
            if c <= x0 and min(y1, d) - max(y0, b) > 1e-9:
                best = min(best, x0 - c)
    elif face == "N":
        best = WALL_INNER - y1
        for (a, b, c, _d) in others:
            if b >= y1 and min(x1, c) - max(x0, a) > 1e-9:
                best = min(best, b - y1)
    elif face == "S":
        best = y0 + WALL_INNER
        for (a, _b, c, d) in others:
            if d <= y0 and min(x1, c) - max(x0, a) > 1e-9:
                best = min(best, y0 - d)
    else:
        raise ValueError(f"unknown face {face!r}")
    return best


def evaluated_faces(obj, objects):
    """Faces of an object whose reproduction is judged.

    A face qualifies when the enterable space beyond it is at
    least MIN_FACE_CLEARANCE_M wide; a face 0.25 m from a wall
    (A3 east, A4 west, A5 north in the registered scenarios)
    does not.
    """
    return {face for face in ("E", "W", "N", "S")
            if face_clearance(obj, face, objects)
            >= MIN_FACE_CLEARANCE_M - 1e-9}


def object_target_cells(obj, objects):
    """Judged cells of one inner object (registered definition).

    The footprint's perimeter cells -- cells with a 4-neighbour
    outside the footprint, since sonar endpoints only land on
    faces -- restricted to cells touching at least one evaluated
    face. A corner cell qualifies through either adjoining face,
    so only the middle cells of an unevaluated face drop out.
    """
    cells = footprint_cells(obj)
    faces = evaluated_faces(obj, objects)
    return sorted(
        cell for cell in cells
        if _outside_directions(cell, cells) & faces)


def scenario_targets(scenario):
    """All judged cells: the outer walls plus the scenario's objects."""
    targets = dict(wall_cells())
    objects = scenario.get("objects") or []
    for obj in objects:
        targets[obj["name"]] = object_target_cells(obj, objects)
    return targets


def reproduction_counts(pixels, width, height, targets):
    """{name: (occupied, total)} of the target cells in a grid.

    Occupied is pixel value 0, the same convention as
    wall_reproduction.
    """
    if (width, height) != (SIZE, SIZE):
        raise ValueError(f"grid is {width}x{height}, expected {SIZE}x{SIZE}")
    counts = {}
    for name, cells in targets.items():
        occupied = sum(
            1 for (col, row) in cells if pixels[row * width + col] == 0)
        counts[name] = (occupied, len(cells))
    return counts


def doorway_occupied_counts(pixels, width, height, scenario):
    """Occupied cell counts inside the doorway rects (record only)."""
    if (width, height) != (SIZE, SIZE):
        raise ValueError(f"grid is {width}x{height}, expected {SIZE}x{SIZE}")
    counts = {}
    for doorway in scenario.get("doorways") or []:
        cells = rect_cells(tuple(doorway["rect"]))
        counts[doorway["name"]] = sum(
            1 for (col, row) in cells if pixels[row * width + col] == 0)
    return counts


def judge_scenario_mapping(truth, odom, optimized, correction,
                           info_rows, stats_list, pixels, width,
                           height, phases, scenario):
    """Judge a scenario mapping run (see the module docstring).

    The verdict is the reproduction rate over all registered
    targets; loop closures, final pose and processing time are
    assembled with the same definitions as judge_mapping and
    returned under "records", unjudged.
    """
    t_end = phases["run_end"]
    lap2_start = phases["lap2_start"]

    events = closure_events(info_rows)
    lap2_events = [t for t in events if lap2_start <= t <= t_end]
    misclosures = judge_misclosures(events, optimized, truth)
    misclosure_count = sum(
        1 for entry in misclosures
        if entry.get("judgeable") and entry["worsened"])
    unjudgeable = sum(1 for entry in misclosures if not entry.get("judgeable"))

    counts = reproduction_counts(
        pixels, width, height, scenario_targets(scenario))
    targets = {
        name: {"occupied": occupied, "total": total,
               "rate": occupied / total if total else 0.0}
        for name, (occupied, total) in counts.items()}
    reproduction = all(
        entry["rate"] >= MIN_WALL_RATE for entry in targets.values())

    return {
        "scenario": scenario["scenario"],
        "checks": {"reproduction": reproduction},
        "overall_pass": reproduction,
        "targets": targets,
        "records": {
            "loop_closures": {
                "total": len(events),
                "lap2": len(lap2_events),
                "lap2_times": lap2_events,
                "misclosures": misclosure_count,
                "unjudgeable": unjudgeable,
                "events": misclosures,
            },
            "final_pose": final_pose_records(
                truth, odom, optimized, correction, t_end),
            "processing_time": processing_time_summary(stats_list),
            "doorway_occupied": doorway_occupied_counts(
                pixels, width, height, scenario),
        },
    }


def _report_scenario(result, args):
    """Print a scenario judgement and write --out; returns the exit code."""
    print(f"scenario: {result['scenario']}")
    for name in sorted(result["targets"]):
        entry = result["targets"][name]
        print(f"target reproduction {name}: {entry['rate']:.3f} "
              f"({entry['occupied']}/{entry['total']})")
    records = result["records"]
    closures = records["loop_closures"]
    print(f"record loop closures: total={closures['total']} "
          f"lap2={closures['lap2']} misclosures={closures['misclosures']} "
          f"unjudgeable={closures['unjudgeable']}")
    final = records["final_pose"]
    if "optimized_pos_error" in final:
        print(f"record final pose error (optimized): "
              f"pos={final['optimized_pos_error']:.3f} m "
              f"yaw={final['optimized_yaw_error']:.3f} rad")
    if "odom_pos_error" in final:
        print(f"record final pose error (raw odometry): "
              f"pos={final['odom_pos_error']:.3f} m "
              f"yaw={final['odom_yaw_error']:.3f} rad")
    processing = records["processing_time"]
    if processing:
        print(f"record rtabmap processing time: "
              f"median={processing['median']:.4f} s "
              f"max={processing['max']:.4f} s n={processing['count']}")
    for name, count in sorted(records["doorway_occupied"].items()):
        print(f"record doorway occupied cells {name}: {count}")
    passed = result["checks"]["reproduction"]
    print(f"check reproduction: {'PASS' if passed else 'FAIL'}")
    print("OVERALL:", "PASS" if result["overall_pass"] else "FAIL")

    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(result, f, indent=2)
    return 0 if result["overall_pass"] else 1


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Judge a Sim Cam mapping run (see module docstring).")
    parser.add_argument("--truth", required=True)
    parser.add_argument("--odom", required=True)
    parser.add_argument("--map-pose", required=True)
    parser.add_argument("--info", required=True,
                        help="record_rtabmap_info output base "
                             "(<base>.csv and <base>_stats.json)")
    parser.add_argument("--grid", required=True)
    parser.add_argument("--phases", required=True)
    parser.add_argument("--scenario",
                        help="additional scenario to judge (name in "
                             "tools/sim_eval/scenarios/ or YAML path); "
                             "the verdict is then the reproduction "
                             "rate only (docs/sim-cam-extra-scenarios.md)")
    parser.add_argument("--out")
    args = parser.parse_args(argv)

    try:
        truth = load_pose_csv(args.truth)
        odom = load_pose_csv(args.odom)
        optimized, correction = load_map_pose_csv(args.map_pose)
        info_rows = load_info_csv(args.info + ".csv")
        with open(args.info + "_stats.json", encoding="utf-8") as f:
            stats_list = json.load(f)
        with open(args.grid, "rb") as f:
            width, height, pixels = parse_pgm(f.read())
        with open(args.phases, encoding="utf-8") as f:
            phases = json.load(f)
        if not truth or not optimized:
            raise ValueError("empty truth or map-pose recording")
        if args.scenario:
            scenario = load_scenario(scenario_file(args.scenario))
            result = judge_scenario_mapping(
                truth, odom, optimized, correction, info_rows,
                stats_list, pixels, width, height, phases, scenario)
        else:
            result = judge_mapping(truth, odom, optimized, correction,
                                   info_rows, stats_list, pixels, width,
                                   height, phases)
    except (OSError, ValueError, KeyError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    if args.scenario:
        return _report_scenario(result, args)

    closures = result["loop_closures"]
    print(f"loop closures: total={closures['total']} "
          f"lap2={closures['lap2']} misclosures={closures['misclosures']} "
          f"misclosures_lap1={closures['misclosures_lap1']} "
          f"unjudgeable={closures['unjudgeable']}")
    final = result["final_pose"]
    if "optimized_pos_error" in final:
        print(f"final pose error (optimized): "
              f"pos={final['optimized_pos_error']:.3f} m "
              f"yaw={final['optimized_yaw_error']:.3f} rad")
    if "odom_pos_error" in final:
        print(f"final pose error (raw odometry): "
              f"pos={final['odom_pos_error']:.3f} m "
              f"yaw={final['odom_yaw_error']:.3f} rad")
    if "correction_translation" in final:
        print(f"final correction (map->odom): "
              f"translation={final['correction_translation']:.3f} m "
              f"yaw={final['correction_yaw']:.3f} rad")
    for name, rate in sorted(result["wall_reproduction"].items()):
        print(f"wall reproduction {name}: {rate:.3f}")
    processing = result["processing_time"]
    if processing:
        print(f"rtabmap processing time: median={processing['median']:.4f} s "
              f"max={processing['max']:.4f} s n={processing['count']}")
    for name, passed in result["checks"].items():
        print(f"check {name}: {'PASS' if passed else 'FAIL'}")
    print("OVERALL:", "PASS" if result["overall_pass"] else "FAIL")

    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(result, f, indent=2)
    return 0 if result["overall_pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
