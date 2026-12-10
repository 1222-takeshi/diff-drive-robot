"""Observation-only inventory of simulator and ROS records (Issues #352, #354).

Records facts only: file/directory presence, manifest identity fields,
phase_results entries, result_summary structural metadata, and separately
supplied references. No verdict, quality judgement, or criteria are
emitted, and verdict status, metrics, and embedded criterion values are
never copied. Record types come from file and directory signatures.
``missing_files`` lists factual absences for simulator runs and is null
for other records.
``supplied_reference`` is external input kept apart from in-run data.
Inventoried runs stay untouched; ``--out`` inside any run is refused.

CLI: python3 -m tools.sim_eval.record_inventory RUN_DIR [RUN_DIR ...]
     --out PATH [--reference RUN_ID=URL ...]  (exit 0 ok, 2 input error)
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from collections import Counter
from pathlib import Path

NOTE = ("Observation-only inventory of existing run records; no verdict, "
        "quality judgement, or criteria. missing_files reflects factual "
        "absence for simulator runs and is null for other records.")
PRESENCE_DIRS = {"params", "arrival_dynamic"}
PRESENCE_NAMES = (
    "run_manifest.json", "phase_results.json", "phases.json",
    "result_summary.json", "scenario.yaml", "scenario.txt", "params",
    "mapping_result.json", "arrival_result.json", "arrival_probe_result.json",
    "events.jsonl", "arrival_dynamic", "dynamic_result.json",
    "footprint_observation.json", "encounter_observation.json",
    "truth.csv", "odom.csv", "rtabmap.db",
)
SPECIFIC_SIGNATURES = (
    ("reevaluation", "reeval_result.json",
     ("run_manifest.json", "result_summary.json", "mapping_result.json")),
    ("loop_report", "loop-report.json", ("loop.yaml", "baseline.json", "loop-summary.md")),
    ("ros_scenario_collection", "deploy_record.json", ("run",)),
    ("ros_scenario_trial", "scenario_record.json",
     ("odom_result.json", "odom.csv", "truth.csv", "reset.json")),
)


def _classify_record(path: Path, files: dict[str, bool]):
    has_run_dir = (path / "run").is_dir()
    for record_type, marker, related in SPECIFIC_SIGNATURES:
        if (path / marker).is_file() and (record_type != "ros_scenario_collection" or has_run_dir):
            present = [name for name in related
                       if (has_run_dir if name == "run" else (path / name).is_file())]
            return record_type, sorted([marker, *present])
    signatures = [name for name in ("phase_results.json", "run_manifest.json") if files[name]]
    return ("sim_run" if signatures else "unknown"), signatures


def _get_str(obj, *keys):
    for key in keys:
        if not isinstance(obj, dict):
            return None
        obj = obj.get(key)
    return obj if isinstance(obj, str) else None


def _no_nan(tok: str):
    raise ValueError(f"non-finite JSON constant: {tok}")


def _load_json(path: Path, expected_type):
    if not path.is_file():
        return None, None
    try:
        data = json.loads(path.read_text(encoding="utf-8"), parse_constant=_no_nan)
        if not isinstance(data, expected_type):
            raise ValueError(f"expected a JSON {expected_type.__name__}")
    except (OSError, ValueError) as exc:
        return None, str(exc)
    return data, None


def _read_manifest(path: Path):
    data, err = _load_json(path, dict)
    if data is None:
        return None, err
    scen = data.get("scenario")
    return {
        "run_id": _get_str(data, "run_id"),
        "scenario_name": _get_str(scen, "name") if isinstance(scen, dict) else _get_str(scen),
        "scenario_definition": _get_str(scen, "definition"),
        "target_commit": _get_str(data, "target", "commit"),
        "player_commit": _get_str(data, "player", "commit"),
        "player_unity_version": _get_str(data, "player", "unity_version"),
        "started_at": _get_str(data, "started_at"),
        "finished_at": _get_str(data, "finished_at"),
        "has_suite": isinstance(data.get("suite"), dict),
        "has_sweep": isinstance(data.get("sweep"), dict),
        "environment_container": _get_str(data, "environment", "container"),
    }, None


def _read_phase_results(path: Path, run_dir: Path):
    data, err = _load_json(path, list)
    if data is None:
        return None, err
    if not all(isinstance(x, dict) for x in data):
        return None, "expected a JSON list of objects"
    out = []
    for entry in data:
        ref = _get_str(entry, "result_file")
        if ref and ref.strip():
            base = ref.strip().replace("\\", "/").rsplit("/", 1)[-1]
            present = (run_dir / base).is_file() if base not in ("", ".", "..") else False
        else:
            present = None
        ec = entry.get("exit_code")
        out.append({
            "phase": _get_str(entry, "phase"),
            "exit_code": ec if isinstance(ec, int) and not isinstance(ec, bool) else None,
            "result_file": ref, "result_file_present": present,
        })
    return out, None


def _read_result_summary(path: Path):
    data, err = _load_json(path, dict)
    if data is None:
        return None, err
    entries = [] if data.get("entries") is None else data.get("entries")
    if not isinstance(entries, list) or not all(isinstance(x, dict) for x in entries):
        return None, "entries must be a JSON list of objects"
    ver = data.get("version")
    return {
        "version": ver if isinstance(ver, (int, str)) and not isinstance(ver, bool) else None,
        "status": _get_str(data, "status"), "entries_count": len(entries),
        "entry_kinds": sorted(
            k for e in entries if (k := _get_str(e, "evaluation", "kind")) is not None),
        "criterion_ref_documents": [
            _get_str(e, "verdict", "criterion_ref", "document") for e in entries],
    }, None


def parse_references(items) -> dict[str, str]:
    refs: dict[str, str] = {}
    for item in items or ():
        run_id, sep, url = item.partition("=")
        run_id, url = run_id.strip(), url.strip()
        if not sep or not run_id or not url:
            raise ValueError(f"malformed --reference {item!r}: expected RUN_ID=URL")
        if run_id in refs:
            raise ValueError(f"duplicate --reference run id: {run_id!r}")
        refs[run_id] = url
    return refs


def inspect_run(run_dir: Path, references: dict[str, str]):
    rp = Path(run_dir).resolve()
    files = {n: (rp / n).is_dir() if n in PRESENCE_DIRS else (rp / n).is_file()
             for n in PRESENCE_NAMES}
    record_type, signature_files = _classify_record(rp, files)
    is_sim_run = record_type == "sim_run"
    dyn = rp / "arrival_dynamic"
    manifest, m_err = _read_manifest(rp / "run_manifest.json")
    phases, p_err = _read_phase_results(rp / "phase_results.json", rp)
    summary, s_err = _read_result_summary(rp / "result_summary.json")
    rid = manifest["run_id"] if manifest else None
    supplied = references[rid] if rid and rid in references else references.get(rp.name)
    return {
        "run_dir": rp.name, "supplied_reference": supplied, "files": files,
        "record_type": record_type, "signature_files": signature_files,
        "inventory_scope": "sim_run" if is_sim_run else "not_applicable",
        "actor_csv_files": sorted(p.name for p in rp.glob("actor_*.csv") if p.is_file()),
        "arrival_dynamic_files": sorted(p.name for p in dyn.iterdir()) if dyn.is_dir() else None,
        "missing_files": sorted(n for n, present in files.items() if not present)
        if is_sim_run else None,
        "manifest": manifest, "manifest_error": m_err,
        "phase_results": phases, "phase_results_error": p_err,
        "result_summary": summary, "result_summary_error": s_err,
    }


def build_inventory(run_dirs, references: dict[str, str] | None = None):
    refs, runs = references or {}, []
    for raw in run_dirs:
        path = Path(raw).resolve()
        if not path.is_dir():
            raise ValueError(f"{raw}: not an existing directory")
        runs.append(inspect_run(path, refs))
    counts = {
        "runs": len(runs),
        "by_record_type": dict(sorted(Counter(r["record_type"] for r in runs).items())),
        **{f"with_{k}": sum(r[k] is not None for r in runs)
           for k in ("manifest", "phase_results", "result_summary", "supplied_reference")},
        "result_summary_entries_total": sum(
            r["result_summary"]["entries_count"] for r in runs if r["result_summary"]),
    }
    return {"kind": "record_inventory", "note": NOTE, "runs": runs, "counts": counts}


def _validate_out(out: Path, run_dirs) -> Path:
    resolved, lexical, parent = out.resolve(), Path(os.path.abspath(out)), out.parent.resolve()
    for raw in run_dirs:
        rr, rl = Path(raw).resolve(), Path(os.path.abspath(raw))
        if resolved.is_relative_to(rr) or parent.is_relative_to(rr) or lexical.is_relative_to(rl):
            raise ValueError(f"{out}: refuses to write inside run directory {raw}")
    if resolved.is_dir():
        raise ValueError(f"{out}: output path is a directory")
    if resolved.exists() and resolved.stat().st_nlink > 1:
        raise ValueError(f"{out}: output has multiple hard links")
    return resolved


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description="Build an observation-only inventory of simulator and ROS records.")
    parser.add_argument("run_dirs", nargs="+", metavar="RUN_DIR")
    parser.add_argument("--out", required=True, metavar="PATH")
    parser.add_argument("--reference", action="append", default=[], metavar="RUN_ID=URL")
    args = parser.parse_args(argv)
    try:
        result = build_inventory(args.run_dirs, parse_references(args.reference))
        out_path = _validate_out(Path(args.out), args.run_dirs)
        out_path.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    except (ValueError, OSError, TypeError, OverflowError) as exc:
        print(f"record_inventory: {exc}", file=sys.stderr)
        return 2
    print(f"wrote {args.out}: runs={result['counts']['runs']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
