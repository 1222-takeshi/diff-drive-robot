"""Convert run result files into the common result summary format.

Implements the 2-wheel side converter for the result summary format
version 1 (robots-unity-sim ``docs/sim2real/result_summary_format.md``,
status confirmed 2026-12-06; Issue #251, parent Issue #244). The
converter only reads the result files the judgement tools already
wrote into a run directory (RUN_DIR) and emits one summary document
(``format: result-summary``, ``version: 1``) whose entries carry each
evaluation's verdict mapped onto the common status vocabulary. The
judgement tools themselves are not changed: this is the read side
("reading adapter") designed in docs/psim-lsim-1p1a-design.md.

Mapping rules (decided 2026-12-06, 1-P1a alignment decision record):

- Status vocabulary: ``pass`` / ``fail`` / ``invalid`` / ``unjudged``
  / ``error``. The verdict always follows the result JSON, never the
  tool exit code; a recorded exit code is copied to the entry's
  ``exit_code`` as auxiliary information only.
- verify_arrival (kind ``arrival``): case A, invalid first.
  ``overall.invalid`` >= 1 -> ``invalid`` (regardless of
  ``overall.ok``); ``overall.ok`` true and invalid 0 -> ``pass``;
  ``overall.ok`` false and invalid 0 -> ``fail``. The invalid count
  is always copied to ``metrics.invalid``.
- eval_mapping / eval_odom (kinds ``mapping`` / ``odometry``):
  ``overall_pass`` true -> ``pass``, false -> ``fail``,
  null -> ``unjudged``. eval_mapping's two result shapes (plain room:
  top-level ``wall_reproduction``; scenario: ``targets`` under no
  top-level walls) are absorbed here: the common layer reads
  ``overall_pass`` and ``checks``, and the metrics layer copies the
  reproduction rates of whichever shape is present, including the
  minimum rate.
- Canonical file per kind (which entry cross-run aggregation
  counts): (1) the file the run manifest's ``phase_results`` points
  to, (2) the fixed name (``arrival_result.json`` /
  ``mapping_result.json`` / ``odom_result.json``), (3) the name
  established by past runs (``eval_result.json`` for mapping).
  Derived names (``eval_result2.json`` etc.) rank below the fixed
  name itself. When no canonical file can be determined, every
  entry is kept but none is marked canonical, so none is counted.
  Each entry carries the outcome as its ``canonical`` flag.
- A phase with no result file produces no entry. Until the run
  manifest (Issue #250) lands, a missing result JSON is not turned
  into an ``error`` entry: the format requires ``verdict.source``
  to point at an original record. The manifest seam is kept in
  ``load_manifest`` / ``manifest_phase_index``: once a manifest
  exists, its ``phase_results`` supplies the canonical file and the
  exit code per phase, and run identification (run_id, scenario,
  subject commit, started_at) is taken from it.

verify_nav2 results (``nav2_result.json``) are out of scope for
stage 1 (shelved line, see the design doc) and are not converted.

Usage:

    python3 -m tools.sim_eval.convert_result_summary RUN_DIR \\
        [--out result_summary.json] [--stdout]

With a single RUN_DIR and no --out, the summary is written to
RUN_DIR/result_summary.json. Several RUN_DIRs can be given; their
entries are combined into one summary, which then needs --out or
--stdout. Exit code 0 on success, 2 on usage / input errors.
"""

import argparse
import json
import os
import sys
from datetime import datetime

FORMAT_NAME = "result-summary"
FORMAT_VERSION = 1
FORMAT_STATUS = "confirmed"
GENERATOR_NAME = "convert_result_summary.py"
GENERATOR_VERSION = "1"
ROBOT = "diffdrive"
REPO = "diff-drive-robot"
TOOL_REPO = "diff-drive-robot"

# Fixed result-file names per kind (the naming convention going
# forward) and names established by past runs.
FIXED_NAMES = {
    "arrival": "arrival_result.json",
    "mapping": "mapping_result.json",
    "odometry": "odom_result.json",
}
ESTABLISHED_NAMES = {
    "mapping": "eval_result.json",
}
TOOL_NAMES = {
    "arrival": "verify_arrival.py",
    "mapping": "eval_mapping.py",
    "odometry": "eval_odom.py",
}
DEFAULT_PHASES = {
    "arrival": "arrival",
    "mapping": "mapping",
    "odometry": "odometry",
}
# Manifest phase labels -> summary kinds (Issue #250 seam).
PHASE_TO_KIND = {
    "arrival": "arrival",
    "mapping": "mapping",
    "odom": "odometry",
    "odometry": "odometry",
}
TOOL_TO_KIND = {
    "verify_arrival.py": "arrival",
    "eval_mapping.py": "mapping",
    "eval_odom.py": "odometry",
}
MANIFEST_NAME = "run_manifest.json"
SUMMARY_NAME = "result_summary.json"


def classify_payload(data):
    """Classify one parsed JSON payload by its judgement shape.

    Returns "verify" for the verify_arrival / verify_nav2 shape,
    "mapping" or "odometry" for the eval shapes, or None when the
    payload carries no judgement this converter handles.
    """
    if not isinstance(data, dict):
        return None
    overall = data.get("overall")
    if isinstance(overall, dict) and ("ok" in overall or "invalid" in overall):
        return "verify"
    if "overall_pass" in data:
        if "wall_reproduction" in data or "targets" in data:
            return "mapping"
        if "errors" in data:
            return "odometry"
    return None


def load_result_files(run_dir):
    """Read the candidate result files of one run directory.

    Returns {kind: [(filename, payload), ...]} with the files of
    each kind in name order. Files that do not parse or carry no
    handled judgement shape are ignored, as is nav2_result.json
    (verify shape, but the shelved Nav2 line is out of scope).
    """
    found = {"arrival": [], "mapping": [], "odometry": []}
    for name in sorted(os.listdir(run_dir)):
        if not name.endswith(".json") or name in (MANIFEST_NAME, SUMMARY_NAME):
            continue
        path = os.path.join(run_dir, name)
        if not os.path.isfile(path):
            continue
        try:
            with open(path, encoding="utf-8") as handle:
                data = json.load(handle)
        except (OSError, ValueError):
            continue
        shape = classify_payload(data)
        if shape == "verify":
            if name != FIXED_NAMES["arrival"]:
                continue
            found["arrival"].append((name, data))
        elif shape in ("mapping", "odometry"):
            found[shape].append((name, data))
    return found


def load_manifest(run_dir):
    """Load RUN_DIR/run_manifest.json when present (Issue #250 seam)."""
    path = os.path.join(run_dir, MANIFEST_NAME)
    if not os.path.isfile(path):
        return None
    try:
        with open(path, encoding="utf-8") as handle:
            data = json.load(handle)
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def manifest_phase_index(manifest):
    """Index the manifest's phase_results by summary kind.

    Returns {kind: {"file": basename, "exit_code": int}} with either
    key present only when the manifest records it. Accepts a list of
    per-phase records or a mapping of phase name to record; phases
    are matched by their phase/kind label or by tool name.
    """
    index = {}
    if not manifest:
        return index
    phase_results = manifest.get("phase_results")
    entries = []
    if isinstance(phase_results, list):
        entries = [entry for entry in phase_results if isinstance(entry, dict)]
    elif isinstance(phase_results, dict):
        entries = [dict(entry, phase=phase)
                   for phase, entry in phase_results.items()
                   if isinstance(entry, dict)]
    for entry in entries:
        label = str(entry.get("phase") or entry.get("kind") or "").lower()
        kind = PHASE_TO_KIND.get(label)
        if kind is None:
            kind = TOOL_TO_KIND.get(str(entry.get("tool") or ""))
        if kind is None:
            continue
        record = {}
        file_ref = entry.get("result_file") or entry.get("file") \
            or entry.get("path")
        if file_ref:
            record["file"] = os.path.basename(str(file_ref))
        if isinstance(entry.get("exit_code"), int):
            record["exit_code"] = entry["exit_code"]
        if record:
            index[kind] = record
    return index


def choose_canonical(kind, filenames, phase_index):
    """Pick the canonical file of one kind, or None when undecided.

    Priority: the manifest's phase_results, then the fixed name,
    then the name established by past runs. Derived names never win
    over the fixed name itself.
    """
    record = phase_index.get(kind) or {}
    if record.get("file") in filenames:
        return record["file"]
    if FIXED_NAMES[kind] in filenames:
        return FIXED_NAMES[kind]
    established = ESTABLISHED_NAMES.get(kind)
    if established in filenames:
        return established
    return None


def arrival_status(overall):
    """Map a verify_arrival overall block to (status, source field).

    Case A: invalid first, regardless of ok. Returns None when the
    block carries neither ok nor a positive invalid count.
    """
    invalid = overall.get("invalid") or 0
    if invalid >= 1:
        return "invalid", "overall.invalid"
    if overall.get("ok") is True:
        return "pass", "overall.ok"
    if overall.get("ok") is False:
        return "fail", "overall.ok"
    return None


def arrival_metrics(payload):
    overall = payload.get("overall") or {}
    metrics = {
        "successes": overall.get("successes"),
        "trials": overall.get("trials"),
        "contacts": overall.get("contacts"),
        "invalid": overall.get("invalid") or 0,
        "min_successes_recorded": overall.get("min_successes"),
    }
    constraint = [trial.get("constraint_established")
                  for trial in payload.get("trials") or []
                  if isinstance(trial, dict) and trial.get("constraint")]
    constraint = [value for value in constraint if value is not None]
    if constraint:
        metrics["constraint_established"] = all(constraint)
    return metrics


def eval_status(payload):
    """Map an eval overall_pass value onto the status vocabulary."""
    value = payload.get("overall_pass")
    if value is True:
        return "pass"
    if value is False:
        return "fail"
    return "unjudged"


def mapping_metrics(payload):
    metrics = {}
    if "checks" in payload:
        metrics["checks"] = payload["checks"]
    walls = payload.get("wall_reproduction")
    if isinstance(walls, dict) and walls:
        metrics["wall_reproduction"] = walls
        metrics["wall_reproduction_min"] = min(walls.values())
    targets = payload.get("targets")
    if isinstance(targets, dict) and targets:
        metrics["targets"] = targets
        rates = [entry["rate"] for entry in targets.values()
                 if isinstance(entry, dict) and "rate" in entry]
        if rates:
            metrics["targets_rate_min"] = min(rates)
    return metrics


def odometry_metrics(payload):
    metrics = {}
    errors = payload.get("errors")
    if isinstance(errors, dict):
        metrics["errors"] = {
            key: errors.get(key)
            for key in ("pos_max", "pos_rms", "final_pos",
                        "yaw_max", "yaw_rms", "final_yaw")
        }
    if payload.get("checks"):
        metrics["checks"] = payload["checks"]
    return metrics


def artifacts_for(run_dir, filename):
    """The source file plus its text sidecar when one exists."""
    artifacts = [filename]
    sidecar = os.path.splitext(filename)[0] + ".txt"
    if os.path.isfile(os.path.join(run_dir, sidecar)):
        artifacts.append(sidecar)
    return artifacts


def build_entry(run_block, kind, filename, payload, canonical, exit_code,
                run_dir):
    """Build one summary entry, or None when no verdict can be read."""
    evaluation = {
        "kind": kind,
        "tool": {"name": TOOL_NAMES[kind], "repo": TOOL_REPO},
    }
    if kind == "arrival":
        mapped = arrival_status(payload.get("overall") or {})
        if mapped is None:
            return None
        status, field = mapped
        setup = payload.get("setup") or {}
        if setup.get("phase"):
            evaluation["phase"] = setup["phase"]
        else:
            evaluation["phase"] = DEFAULT_PHASES[kind]
        verdict = {
            "status": status,
            "source": {"file": filename, "field": field},
            "criterion_ref": {
                "document": None,
                "embedded_values": payload.get("criteria"),
            },
            "reasons": (payload.get("overall") or {}).get("reasons", []),
        }
        metrics = arrival_metrics(payload)
    else:
        evaluation["phase"] = DEFAULT_PHASES[kind]
        verdict = {
            "status": eval_status(payload),
            "source": {"file": filename, "field": "overall_pass"},
            "criterion_ref": {"document": None, "embedded_values": None},
        }
        metrics = mapping_metrics(payload) if kind == "mapping" \
            else odometry_metrics(payload)
    return {
        "run": run_block,
        "evaluation": evaluation,
        "verdict": verdict,
        "metrics": metrics,
        "exit_code": exit_code,
        "artifacts": artifacts_for(run_dir, filename),
        "canonical": canonical,
    }


def scenario_name(run_dir, manifest, found):
    """Resolve the scenario name from the manifest or the records.

    Order: manifest, result files, scenario.txt, then (manual S01-S04
    trial dirs) the scenario field of drive_scenario's scenario_record.json.
    """
    if manifest:
        scenario = manifest.get("scenario")
        if isinstance(scenario, dict) and scenario.get("name"):
            return scenario["name"]
        if isinstance(scenario, str) and scenario:
            return scenario
    for _name, payload in found["arrival"]:
        setup = payload.get("setup") or {}
        if setup.get("scenario"):
            return setup["scenario"]
    for _name, payload in found["mapping"]:
        if payload.get("scenario"):
            return payload["scenario"]
    path = os.path.join(run_dir, "scenario.txt")
    if os.path.isfile(path):
        with open(path, encoding="utf-8") as handle:
            text = handle.read().strip()
        if text:
            return text
    # Manual S01-S04 trial dirs hold drive_scenario's record, not scenario.txt.
    try:
        with open(os.path.join(run_dir, "scenario_record.json"),
                  encoding="utf-8") as handle:
            record = json.load(handle)
    except (OSError, ValueError):
        return None
    name = record.get("scenario") if isinstance(record, dict) else None
    return name if isinstance(name, str) and name else None


def build_run(run_dir):
    """Build (run_block, entries) for one run directory."""
    manifest = load_manifest(run_dir)
    found = load_result_files(run_dir)
    phase_index = manifest_phase_index(manifest)

    run_block = {"run_id": os.path.basename(os.path.abspath(run_dir)),
                 "robot": ROBOT, "repo": REPO, "mode": None,
                 "started_at": None}
    if manifest:
        if manifest.get("run_id"):
            run_block["run_id"] = manifest["run_id"]
        if manifest.get("started_at"):
            run_block["started_at"] = manifest["started_at"]
        target = manifest.get("target")
        git_sha = target.get("commit") if isinstance(target, dict) else None
    else:
        git_sha = None
    name = scenario_name(run_dir, manifest, found)
    if name:
        run_block["scenario"] = {"name": name}
    run_block["subject"] = {"git_sha": git_sha}
    run_block["path"] = os.path.abspath(run_dir)

    entries = []
    for kind in ("arrival", "mapping", "odometry"):
        candidates = found[kind]
        if not candidates:
            continue
        canonical = choose_canonical(
            kind, [name for name, _payload in candidates], phase_index)
        exit_code = (phase_index.get(kind) or {}).get("exit_code")
        for filename, payload in candidates:
            entry = build_entry(run_block, kind, filename, payload,
                                filename == canonical, exit_code, run_dir)
            if entry is not None:
                entries.append(entry)
    return run_block, entries


def build_summary(run_dirs, generated_at=None):
    """Build the full summary document for one or more run dirs."""
    entries = []
    for run_dir in run_dirs:
        _run_block, run_entries = build_run(run_dir)
        entries.extend(run_entries)
    if generated_at is None:
        generated_at = datetime.now().astimezone().isoformat(timespec="seconds")
    return {
        "format": FORMAT_NAME,
        "version": FORMAT_VERSION,
        "status": FORMAT_STATUS,
        "generated_at": generated_at,
        "generator": {"name": GENERATOR_NAME, "version": GENERATOR_VERSION},
        "entries": entries,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Convert run result files into the result summary "
                    "format (version 1).")
    parser.add_argument("run_dirs", nargs="+",
                        help="run directories (RUN_DIR) to convert")
    parser.add_argument("--out", default=None,
                        help="output path (default: RUN_DIR/result_summary.json "
                             "for a single run directory)")
    parser.add_argument("--stdout", action="store_true",
                        help="print the summary instead of writing a file")
    args = parser.parse_args(argv)

    for run_dir in args.run_dirs:
        if not os.path.isdir(run_dir):
            print(f"error: not a directory: {run_dir}", file=sys.stderr)
            return 2
    summary = build_summary(args.run_dirs)
    if not summary["entries"]:
        print("warning: no result files converted", file=sys.stderr)
    text = json.dumps(summary, indent=2, ensure_ascii=False) + "\n"
    if args.stdout:
        sys.stdout.write(text)
        return 0
    out = args.out
    if out is None:
        if len(args.run_dirs) != 1:
            print("error: --out or --stdout is required for several "
                  "run directories", file=sys.stderr)
            return 2
        out = os.path.join(args.run_dirs[0], SUMMARY_NAME)
    with open(out, "w", encoding="utf-8") as handle:
        handle.write(text)
    print(f"wrote {out} ({len(summary['entries'])} entries)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
