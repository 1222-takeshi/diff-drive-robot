"""Re-evaluate a recorded mapping run by the standard flow (Issue #297).

The standard re-evaluation of a recorded mapping run, as one
command (docs/sim-eval-reevaluation.md):

    python3 -m tools.sim_eval.reevaluate_run RUN_DIR --out-dir DIR
        [--pose-source map|truth|odom]
        [--hit-weight W] [--boundary-tolerance M] [--max-range M]
        [--params ...] [--cloud-points ...] [--scenario NAME|PATH]

1. reconstruct_grid.py rebuilds the run's synthetic grid offline
   into OUT_DIR (with the chosen placement pose source and any
   parameter overrides -- this is the "re-process with changed
   parameters" step). The reconstruction is restricted to the
   readings up to the mapping phase's run_end in phases.json,
   because the run's saved grid is the mapping-end snapshot while
   the sonar record continues into the arrival phase;
2. eval_mapping.py re-judges the run from its recorded CSVs and
   the reconstructed grid, writing OUT_DIR/mapping_result.json --
   the registered criteria are applied unchanged;
3. a run manifest for the re-evaluation is written to OUT_DIR
   (identification plus the mapping phase record, with a
   "reevaluation" block carrying the provenance), and
   convert_result_summary.py turns the outcome into
   OUT_DIR/result_summary.json in the common result summary
   format version 1.

Everything is written to OUT_DIR, which must not be the recorded
run directory or inside it: a re-evaluation is a new record and
never rewrites the recorded run's own files or verdicts. The
re-evaluation's own record is OUT_DIR/reeval_result.json (source
run, settings, the eval exit code and the re-judged verdict).

The scenario is taken from --scenario when given, else from the
run's scenario.txt: "plain" (or a missing file) judges the plain
room; a registered additional scenario (obstacles, house, ...)
passes its name to eval_mapping, falling back to the run's own
scenario.yaml when the name is not registered on this side.

Exit code 0 when the flow completed (the re-judged verdict itself
is in the records; a FAIL verdict is a completed re-evaluation),
2 when a step failed procedurally. Re-evaluation covers the
estimation / perception side only (S0 decision, item 6); control
is not re-executed.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from datetime import datetime
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SCENARIOS_DIR = Path(__file__).resolve().parent / "scenarios"


def now_iso():
    """Current wall-clock time, ISO 8601 with timezone."""
    return datetime.now().astimezone().isoformat(timespec="seconds")


def resolve_scenario(run_dir, requested):
    """The eval_mapping --scenario value for a run, or None (plain).

    `requested` (the CLI value) wins. Otherwise the run's
    scenario.txt decides: no file or "plain" means the plain room;
    a name registered in tools/sim_eval/scenarios passes as-is;
    any other name falls back to the run's scenario.yaml when it
    exists, else passes as-is (eval_mapping will report it).
    """
    if requested:
        return requested
    run_dir = Path(run_dir)
    scenario_file = run_dir / "scenario.txt"
    if not scenario_file.is_file():
        return None
    name = scenario_file.read_text(encoding="utf-8").strip()
    if not name or name == "plain":
        return None
    if (SCENARIOS_DIR / f"{name}.yaml").is_file():
        return name
    own = run_dir / "scenario.yaml"
    if own.is_file():
        return str(own)
    return name


def check_out_dir(run_dir, out_dir):
    """Reject an out dir that is the recorded run or inside it."""
    run_resolved = Path(run_dir).resolve()
    out_resolved = Path(out_dir).resolve()
    if out_resolved == run_resolved or run_resolved in (
            out_resolved.parents):
        raise ValueError(
            f"--out-dir {out_dir} is the recorded run directory or "
            "inside it; a re-evaluation writes a new record elsewhere")


def build_manifest(run_dir, out_dir, scenario, eval_command,
                   eval_exit_code, started_at, finished_at):
    """The run manifest of the re-evaluation (write_run_manifest shape)."""
    return {
        "run_id": Path(out_dir).name,
        "scenario": {"name": scenario if scenario else "plain",
                     "definition": None},
        "phases": [{"name": "mapping"}],
        "target": {"commit": None},
        "player": {"scenario": scenario if scenario else "plain",
                   "commit": None, "unity_version": None,
                   "built_at": None},
        "environment": {"host": None, "container": None,
                        "ros_domain_id": None},
        "started_at": started_at,
        "finished_at": finished_at,
        "phase_results": [{
            "phase": "mapping",
            "tool": "eval_mapping.py",
            "command": eval_command,
            "exit_code": eval_exit_code,
            "result_file": "mapping_result.json",
        }],
        "reevaluation": {
            "source_run_dir": str(run_dir),
            "source_run_id": Path(run_dir).name,
        },
    }


def mapping_run_end(run_dir):
    """The mapping phase's run_end from phases.json, or None."""
    try:
        with open(Path(run_dir) / "phases.json", encoding="utf-8") as f:
            phases = json.load(f)
        run_end = phases.get("run_end")
        return float(run_end) if run_end is not None else None
    except (OSError, ValueError, TypeError):
        return None


def run_step(command):
    """Run one step of the flow, forwarding its output; returns its exit code."""
    print("+ " + " ".join(str(part) for part in command), flush=True)
    completed = subprocess.run([str(part) for part in command],
                               cwd=REPO_ROOT)
    return completed.returncode


def reevaluate(run_dir, out_dir, pose_source="odom", params=None,
               hit_weight=None, boundary_tolerance=None,
               max_range=None, cloud_points=None, scenario=None):
    """Run the standard re-evaluation flow; returns the record dict."""
    run_dir = Path(run_dir)
    out_dir = Path(out_dir)
    check_out_dir(run_dir, out_dir)
    for name in ("truth.csv", "odom.csv", "map_pose.csv", "info.csv",
                 "info_stats.json", "phases.json", "sonar_stamps.csv"):
        if not (run_dir / name).is_file():
            raise ValueError(f"{run_dir}: missing recorded input {name}")
    out_dir.mkdir(parents=True, exist_ok=True)
    started_at = now_iso()
    resolved_scenario = resolve_scenario(run_dir, scenario)
    until = mapping_run_end(run_dir)

    reconstruct_command = [
        sys.executable, "-m", "tools.sim_eval.reconstruct_grid",
        str(run_dir), "--out-dir", str(out_dir),
        "--pose-source", pose_source]
    if until is not None:
        reconstruct_command += ["--until", str(until)]
    if params:
        reconstruct_command += ["--params", str(params)]
    if hit_weight is not None:
        reconstruct_command += ["--hit-weight", str(hit_weight)]
    if boundary_tolerance is not None:
        reconstruct_command += ["--boundary-tolerance",
                                str(boundary_tolerance)]
    if max_range is not None:
        reconstruct_command += ["--max-range", str(max_range)]
    if cloud_points:
        reconstruct_command += ["--cloud-points", str(cloud_points)]
    if run_step(reconstruct_command) != 0:
        raise ValueError("reconstruct_grid.py failed; see its output")

    eval_command = [
        sys.executable, "-m", "tools.sim_eval.eval_mapping",
        "--truth", str(run_dir / "truth.csv"),
        "--odom", str(run_dir / "odom.csv"),
        "--map-pose", str(run_dir / "map_pose.csv"),
        "--info", str(run_dir / "info"),
        "--grid", str(out_dir / "synthetic_grid.pgm"),
        "--phases", str(run_dir / "phases.json"),
        "--out", str(out_dir / "mapping_result.json")]
    if resolved_scenario:
        eval_command += ["--scenario", resolved_scenario]
    eval_exit_code = run_step(eval_command)
    if eval_exit_code not in (0, 1):
        raise ValueError(
            f"eval_mapping.py failed with exit code {eval_exit_code}")

    overall_pass = None
    result_path = out_dir / "mapping_result.json"
    if result_path.is_file():
        with open(result_path, encoding="utf-8") as f:
            overall_pass = json.load(f).get("overall_pass")

    finished_at = now_iso()
    manifest = build_manifest(run_dir, out_dir, resolved_scenario,
                              [str(part) for part in eval_command],
                              eval_exit_code, started_at, finished_at)
    manifest["reevaluation"].update({
        "pose_source": pose_source,
        "params": str(params) if params else None,
        "hit_weight": hit_weight,
        "boundary_tolerance": boundary_tolerance,
        "max_range": max_range,
        "cloud_points": str(cloud_points) if cloud_points else None,
        "until": until,
    })
    with open(out_dir / "run_manifest.json", "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)

    convert_command = [
        sys.executable, "-m", "tools.sim_eval.convert_result_summary",
        str(out_dir), "--out", str(out_dir / "result_summary.json")]
    if run_step(convert_command) != 0:
        raise ValueError("convert_result_summary.py failed; see its output")

    record = {
        "tool": "reevaluate_run.py",
        "source_run_dir": str(run_dir),
        "source_run_id": run_dir.name,
        "out_dir": str(out_dir),
        "started_at": started_at,
        "finished_at": finished_at,
        "scenario": resolved_scenario if resolved_scenario else "plain",
        "pose_source": pose_source,
        "until": until,
        "eval_exit_code": eval_exit_code,
        "overall_pass": overall_pass,
        "files": {
            "grid": "synthetic_grid.pgm",
            "reconstruction": "reconstruction.json",
            "mapping_result": "mapping_result.json",
            "run_manifest": "run_manifest.json",
            "result_summary": "result_summary.json",
        },
    }
    with open(out_dir / "reeval_result.json", "w", encoding="utf-8") as f:
        json.dump(record, f, indent=2)
    return record


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Re-evaluate a recorded mapping run by the "
                    "standard flow (see module docstring).")
    parser.add_argument("run_dir",
                        help="recorded run directory (the log unit)")
    parser.add_argument("--out-dir", required=True,
                        help="where the re-evaluation record is "
                             "written (outside RUN_DIR)")
    parser.add_argument("--pose-source",
                        choices=("map", "truth", "odom"), default="odom",
                        help="placement pose series for the grid "
                             "reconstruction (default odom, the "
                             "live-equivalent source)")
    parser.add_argument("--params",
                        help="grid params YAML for the reconstruction")
    parser.add_argument("--hit-weight", type=float,
                        help="override sonar_hit_weight")
    parser.add_argument("--boundary-tolerance", type=float,
                        help="override sonar_boundary_tolerance [m]")
    parser.add_argument("--max-range", type=float,
                        help="sonar max range of the recorded "
                             "placement [m]")
    parser.add_argument("--cloud-points",
                        help="CSV (x,y,z header) of cloud points "
                             "for the reconstruction's cloud layer")
    parser.add_argument("--scenario",
                        help="eval_mapping scenario (name or YAML "
                             "path); default: the run's scenario.txt")
    args = parser.parse_args(argv)

    try:
        record = reevaluate(
            args.run_dir, args.out_dir, pose_source=args.pose_source,
            params=args.params, hit_weight=args.hit_weight,
            boundary_tolerance=args.boundary_tolerance,
            max_range=args.max_range, cloud_points=args.cloud_points,
            scenario=args.scenario)
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    verdict = ("PASS" if record["overall_pass"] else
               "FAIL" if record["overall_pass"] is not None
               else "UNKNOWN")
    print(f"re-evaluation of {record['source_run_id']}: {verdict} "
          f"(record: {Path(args.out_dir) / 'reeval_result.json'})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
