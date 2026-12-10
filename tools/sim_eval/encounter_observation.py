"""Aggregate encounter observations without defining an encounter (#350).

Candidate B (an actor crossing the arrival path) has no approved
criteria yet. This tool only lines up what a probe run already
recorded, so a later registration cannot quietly choose its
anchors after seeing a convenient result:

- declared anchors: actors (shape, waypoints, speed, mode, start),
  events (trigger and actions) and arrival-probe goals;
- observations: event firings, actor truth motion, sampled
  ego/actor centre distances, arrival trials with controller
  state history and, when recorded, state-transition observed
  times, and the separate footprint observation;
- alignments: raw sim times plus offsets from each event firing
  to the actor samples, closest sampled centre distance,
  footprint minimum, trial ends and state transitions.

There is deliberately no proximity threshold, no
encounter-established boolean and no verdict. Still undecided,
and therefore absent, are any proximity or validity definition,
denominator or retry rule, session count, and whether footprint
separation would be a condition or only a recorded item. Centre
distances compare actor samples with the ego position linearly
interpolated to those times. Transition times are the latest
truth stamp received before the status callback, not exact
internal transition times or a stop cause. The footprint section
keeps its own limits: a sampled planar simulator-collider
projection including a provisional chassis, not continuous
checking, physical contact, the real robot or a criterion.
A missing file, an empty trial list and an old record without
transition times stay distinct.

CLI: python3 -m tools.sim_eval.encounter_observation RUN_DIR
     [--out PATH]
The default output is RUN_DIR/encounter_observation.json.
Exit code 0 on success, 2 on usage or input errors.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from copy import deepcopy
from pathlib import Path

from tools.sim_eval import scenario_def, summarize_dynamic

PROTECTED_OUTPUT_NAMES = {
    "dynamic_result.json", "result_summary.json",
    "footprint_observation.json", "arrival_probe_result.json"}
ACTOR_KEYS = ("name", "kind", "size", "height", "waypoints",
              "speed", "mode", "start", "face_motion", "initial_yaw")


def _finite(value, path):
    if isinstance(value, float) and not math.isfinite(value):
        raise ValueError(f"{path}: non-finite number")
    if isinstance(value, dict):
        for item in value.values():
            _finite(item, path)
    elif isinstance(value, list):
        for item in value:
            _finite(item, path)
    return value


def _load_json(path):
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        raise ValueError(f"{path}: invalid JSON: {exc}") from exc
    if not isinstance(value, dict):
        raise ValueError(f"{path}: expected a JSON object")
    return _finite(value, path)


def _declared(doc):
    probe = doc.get("arrival_probe") or {}
    return {
        "scenario": doc["scenario"],
        "actors": [{key: deepcopy(actor[key]) for key in ACTOR_KEYS
                    if key in actor}
                   for actor in doc.get("actors") or []],
        "events": deepcopy(doc.get("events") or []),
        "arrival_probe_goals": deepcopy(probe.get("goals") or []),
    }


def _trials(probe):
    if probe is None:
        return None
    trials = probe.get("trials")
    if not isinstance(trials, list):
        raise ValueError("arrival_probe_result.json: trials must be a list")
    result = []
    for trial in trials:
        if not isinstance(trial, dict):
            raise ValueError("arrival_probe_result.json: trial must be an object")
        trial = deepcopy(trial)
        unavailable = []
        if "controller_status_transitions" not in trial:
            trial["controller_status_transitions"] = None
            unavailable.append("controller_status_transitions")
        trial["unavailable_items"] = unavailable
        result.append(trial)
    return result


def _time(section, *keys):
    for key in keys:
        if not isinstance(section, dict):
            return None
        section = section.get(key)
    return section if isinstance(section, (int, float)) else None


def _offset(value, event_time):
    return value - event_time if isinstance(value, (int, float)) else None


def _alignments(dynamic, footprint, trials):
    if not dynamic or not dynamic.get("events"):
        return []
    alignments = []
    trial_list = trials if trials else [None]
    for event, fired in dynamic["events"]["by_name"].items():
        for firing_index, event_time in enumerate(fired["sim_times"], 1):
            for actor, motion in dynamic["actors"].items():
                centre = dynamic["ego_actor_center_distances"].get(actor)
                foot = ((footprint or {}).get("actors") or {}).get(actor)
                for trial in trial_list:
                    transitions = (trial or {}).get(
                        "controller_status_transitions")
                    alignments.append({
                        "event": event,
                        "firing_index": firing_index,
                        "event_sim_time": event_time,
                        "actor": actor,
                        "trial_index": (trial or {}).get("index"),
                        "offsets_sec": {
                            "actor_first_sample": _offset(
                                _time(motion, "first", "sim_time"),
                                event_time),
                            "actor_last_sample": _offset(
                                _time(motion, "last", "sim_time"),
                                event_time),
                            "min_center_distance": _offset(
                                _time(centre, "sim_time"), event_time),
                            "footprint_min_separation": _offset(
                                _time(foot, "sim_time"), event_time),
                            "trial_start": _offset(
                                _time(trial, "start_sim_time"), event_time),
                            "trial_end": _offset(
                                _time(trial, "end_sim_time"), event_time),
                        },
                        "status_transition_offsets": (
                            [{"state": item.get("state"),
                              "sim_time": item.get("sim_time"),
                              "offset_sec": _offset(
                                  item.get("sim_time"), event_time)}
                             for item in transitions]
                            if transitions is not None else None),
                    })
    return alignments


def observe(run_dir):
    run_dir = Path(run_dir).resolve()
    dynamic_dir = run_dir / "arrival_dynamic"
    scenario_path = dynamic_dir / "scenario.yaml"
    if not scenario_path.is_file():
        scenario_path = run_dir / "scenario.yaml"
    if not scenario_path.is_file():
        raise ValueError(f"{run_dir}: no scenario declaration")
    doc = scenario_def.load(scenario_path)
    errors = scenario_def.validate(doc)
    if errors:
        raise ValueError(f"{scenario_path}: " + "; ".join(errors))

    missing = []

    def optional(path, label):
        if path.is_file():
            return path
        missing.append(label)
        return None

    truth = optional(run_dir / "arrival_probe_truth.csv",
                     "arrival_probe_truth.csv")
    dynamic = None
    if (dynamic_dir / "scenario.yaml").is_file():
        summary = summarize_dynamic.summarize(dynamic_dir, truth)
        dynamic = {key: summary[key] for key in (
            "missing_files", "undeclared_actor_files", "events",
            "actors", "ego_truth_file", "ego_truth",
            "ego_actor_center_distances")}
    else:
        missing.append("arrival_dynamic/scenario.yaml")
    probe_path = optional(run_dir / "arrival_probe_result.json",
                          "arrival_probe_result.json")
    probe = _load_json(probe_path) if probe_path else None
    footprint_path = optional(
        dynamic_dir / "footprint_observation.json",
        "arrival_dynamic/footprint_observation.json")
    footprint = _load_json(footprint_path) if footprint_path else None
    trials = _trials(probe)
    return {
        "scenario": doc["scenario"],
        "observation_only": True,
        "declared": _declared(doc),
        "observed": {
            "dynamic": dynamic,
            "arrival_probe": {
                "record_present": probe is not None,
                "trials": trials,
                "errors": (probe or {}).get("errors"),
            },
            "footprint": footprint,
        },
        "alignments": _alignments(dynamic, footprint, trials),
        "missing_files": missing,
        "limits": {
            "definition": "no proximity threshold, encounter boolean, "
                          "validity, denominator or verdict",
            "center_distance": "actor samples with ego position "
                               "linearly interpolated; sampled only",
            "status_transitions": "observed times from the latest "
                                  "truth stamp before the status "
                                  "callback; not exact internal "
                                  "times or a stop cause",
            "footprint": "sampled planar simulator-collider "
                         "projection including a provisional chassis; "
                         "not continuous, physical contact, the real "
                         "robot or a criterion",
            "missing": "missing files, empty trials and records "
                       "without transition times are distinct",
        },
    }


def _output_path(out, run_dir):
    resolved = out.resolve()
    run = Path(run_dir).resolve()
    protected = {(directory / name).resolve()
                 for directory in (run, run / "arrival_dynamic")
                 for name in PROTECTED_OUTPUT_NAMES}
    if {out.name, resolved.name} & PROTECTED_OUTPUT_NAMES \
            or resolved in protected:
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
        description="Aggregate encounter observations without "
                    "defining or judging an encounter.")
    parser.add_argument("run_dir")
    parser.add_argument("--out", default=None)
    args = parser.parse_args(argv)
    out = Path(args.out) if args.out else (
        Path(args.run_dir) / "encounter_observation.json")
    try:
        resolved_out = _output_path(out, args.run_dir)
        result = observe(args.run_dir)
        resolved_out.write_text(
            json.dumps(result, indent=2, allow_nan=False) + "\n",
            encoding="utf-8")
    except (ValueError, OSError, KeyError, TypeError,
            OverflowError) as exc:
        print(f"encounter_observation: {exc}", file=sys.stderr)
        return 2
    print(f"wrote {out}: scenario={result['scenario']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
