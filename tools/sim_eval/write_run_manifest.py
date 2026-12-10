"""Write the run manifest (run_manifest.json) for a run (Issue #250).

The run scripts (run_mapping.sh / run_arrival.sh) call this module
when a phase finishes, (re)writing run_manifest.json in the run
directory. The manifest gathers the run's identity metadata in one
file, so aggregation can identify and compare runs without hunting
through the scattered records (the 1-P1a design,
docs/psim-lsim-1p1a-design.md, open item 4):

    {"run_id": "i145-run-20261206",
     "scenario": {"name": "obstacles", "definition": "scenario.yaml"},
     "phases": [{"name": "drive", "detail_file": "phases.json"},
                {"name": "arrival"}],
     "target": {"commit": "<diff-drive-robot commit>"},
     "player": {"scenario": "obstacles", "commit": null,
                "unity_version": null, "built_at": null},
     "environment": {"host": null, "container": "rus-ros-jazzy",
                     "ros_domain_id": 20},
     "started_at": "2026-12-06T13:00:00+09:00",
     "finished_at": "2026-12-06T13:10:00+09:00",
     "phase_results": [<records from phase_results.json>]}

phase_results adopts the records of phase_results.json verbatim
(the shape Issue #249 records: phase / tool / command / exit_code /
result_file). phase_results.json stays the live record the run
scripts append to; the manifest embeds a snapshot of it at write
time, so the two never diverge in shape. Per the alignment decision
(item 2), the manifest's phase_results is the top-priority source
for deciding which of several same-kind result files is canonical,
and (item 5) a phase recorded there whose result JSON is missing
can become an error entry sourced from phase_results. The phase
state is deliberately not stored: the converter derives it from the
result JSON.

Fields that cannot be obtained where the scripts run are null, not
guessed: the player runs on the host, outside the container the run
scripts execute in, so player.commit / unity_version / built_at
stay null unless the operator supplies them (the PLAYER_* / the
matching --player-* options). player.scenario defaults to the run's
scenario, which the registered flow requires to match the player's
build scenario. environment.host is likewise null unless supplied
(DDR_RUN_HOST / --host): the container cannot see the host's name.
target.commit is the explicit value when given, else the commit of
the checkout this module runs from, else null.

scenario.txt stays written alongside the manifest during the
migration period, and phases.json is not replaced: the drive
phase's entry references it as detail_file, because it holds
simulation-time segment marks, a different kind of information
from this manifest's wall-clock identity metadata.

A run that is a retry of an earlier run (stage-2 design 6, Issue
#266) carries one more top-level item, ``retry``:

    "retry": {"of_run_id": "i187-run-20261206",
              "root_run_id": "i187-run-20261206",
              "reason": "invalid", "attempt": 1}

``of_run_id`` is the run this one retries, ``root_run_id`` the
first run of the chain, ``reason`` the state-vocabulary value
that made the earlier run eligible (``error`` or ``invalid``),
and ``attempt`` the retry's ordinal in the chain (1 for the
first retry). The block is present only on retry runs; an
original run's manifest has no ``retry`` key. The values come
from the retry directive (format_version 2) through the runner's
environment (DDR_RETRY_OF_RUN_ID / DDR_RETRY_ROOT_RUN_ID /
DDR_RETRY_REASON / DDR_RETRY_ATTEMPT), from this module's
--retry-* options, or from the existing manifest, which a
refresh preserves. The retry limit itself is a yardstick fixed
by the F-4 pre-registration and is never recorded here.

A run executed as one element of a suite (stage-3 design 1,
Issue #290) carries one more top-level item, ``suite``:

    "suite": {"id": "i290-suite-20261210", "index": 0}

``id`` is the suite directive's identifier and ``index`` the
element's zero-based position in the suite's session list. The
block is present only on suite runs; a standalone session's
manifest has no ``suite`` key. The values come from the suite
runner through the session runner's environment (DDR_SUITE_ID /
DDR_SUITE_INDEX), from this module's --suite-* options, or from
the existing manifest, which a refresh preserves. This is a
2-wheel-side record only: it does not change the result summary
format (version 1), whose canonical keys the converter reads are
unaffected.

A run executed as one grid point of a parameter sweep (stage-3
design 2, Issue #293) carries one more top-level item, ``sweep``:

    "sweep": {"id": "i293-sweep-20261210", "point": "g2",
              "parameters": {"profile.vehicle.wheel_diameter_m":
                             0.063824}}

``id`` is the sweep's identifier, ``point`` the grid point's
identifier (also the suffix of the run_id), and ``parameters``
the point's parameter values -- the record of which values the
run ran with, which the substituted files in the run directory's
params/ folder corroborate. The block is present only on sweep
runs. The values come from the suite runner through the session
runner's environment (DDR_SWEEP_ID / DDR_SWEEP_POINT /
DDR_SWEEP_PARAMETERS, the last a JSON object), from this
module's --sweep-* options, or from the existing manifest, which
a refresh preserves. The grid's values are yardsticks fixed by
the sweep's pre-registration; they are recorded here, never
decided here. Like the suite block, this is a 2-wheel-side
record only and does not change the result summary format.
"""

import argparse
import json
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path

MANIFEST_NAME = "run_manifest.json"
PHASE_RESULTS_NAME = "phase_results.json"
SCENARIO_NAME_FILE = "scenario.txt"
SCENARIO_DEFINITION_FILE = "scenario.yaml"
PHASES_DETAIL_FILE = "phases.json"
DEFAULT_CONTAINER = "rus-ros-jazzy"


def now_iso():
    """Current wall-clock time, ISO 8601 with timezone."""
    return datetime.now().astimezone().isoformat(timespec="seconds")


def _clean(value):
    """Treat empty strings from the shell as 'not supplied'."""
    if isinstance(value, str) and not value.strip():
        return None
    return value


def load_manifest(run_dir):
    """Existing manifest in run_dir ({} when absent)."""
    path = Path(run_dir) / MANIFEST_NAME
    if not path.exists():
        return {}
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a JSON object")
    return data


def read_phase_results(run_dir):
    """Records of phase_results.json in run_dir ([] when absent)."""
    path = Path(run_dir) / PHASE_RESULTS_NAME
    if not path.exists():
        return []
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, list):
        raise ValueError(f"{path}: expected a JSON list of phase records")
    return data


def read_scenario_name(run_dir):
    """Scenario name recorded in scenario.txt (None when absent)."""
    path = Path(run_dir) / SCENARIO_NAME_FILE
    if not path.exists():
        return None
    return _clean(path.read_text(encoding="utf-8").strip())


def detect_target_commit(repo_dir):
    """HEAD commit of the checkout at repo_dir (None when unknown)."""
    try:
        out = subprocess.run(
            ["git", "-C", str(repo_dir), "rev-parse", "HEAD"],
            capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.SubprocessError):
        return None
    if out.returncode != 0:
        return None
    return _clean(out.stdout.strip())


def _phase_entry(run_dir, name):
    entry = {"name": name}
    if name == "drive" and (Path(run_dir) / PHASES_DETAIL_FILE).exists():
        entry["detail_file"] = PHASES_DETAIL_FILE
    return entry


def _merge_phases(run_dir, existing, new_names):
    """Phase entries in execution order, new names appended."""
    entries = []
    seen = set()
    for entry in existing.get("phases") or []:
        name = entry.get("name") if isinstance(entry, dict) else entry
        if name and name not in seen:
            seen.add(name)
            entries.append(_phase_entry(run_dir, name))
    for name in new_names or []:
        if name not in seen:
            seen.add(name)
            entries.append(_phase_entry(run_dir, name))
    return entries


def _first(*values):
    for value in values:
        value = _clean(value)
        if value is not None:
            return value
    return None


RETRY_REASONS = ("error", "invalid")


def _retry_block(value):
    """Normalize a retry lineage block (None when not a retry).

    Keeps the four recorded keys; anything that does not name
    the run being retried is not a lineage record and is dropped.
    """
    if not isinstance(value, dict):
        return None
    of_run_id = _clean(value.get("of_run_id"))
    if of_run_id is None:
        return None
    attempt = value.get("attempt")
    if isinstance(attempt, bool) or not isinstance(attempt, int) \
            or attempt < 1:
        attempt = None
    reason = _clean(value.get("reason"))
    if reason not in RETRY_REASONS:
        reason = None
    return {
        "of_run_id": of_run_id,
        "root_run_id": _first(value.get("root_run_id"), of_run_id),
        "reason": reason,
        "attempt": attempt,
    }


def _retry_from_env():
    """The retry block the runner supplies through the environment."""
    of_run_id = os.environ.get("DDR_RETRY_OF_RUN_ID")
    if _clean(of_run_id) is None:
        return None
    attempt = os.environ.get("DDR_RETRY_ATTEMPT")
    try:
        attempt = int(attempt) if attempt is not None else None
    except ValueError:
        attempt = None
    return _retry_block({
        "of_run_id": of_run_id,
        "root_run_id": os.environ.get("DDR_RETRY_ROOT_RUN_ID"),
        "reason": os.environ.get("DDR_RETRY_REASON"),
        "attempt": attempt,
    })


def _suite_block(value):
    """Normalize a suite membership block (None when not a suite run).

    Keeps the two recorded keys; anything that does not name the
    suite is not a membership record and is dropped. ``index`` is
    the element's zero-based position in the suite's session
    list; a missing or malformed index makes the record unusable
    (the position is the point of the record), so it is dropped
    too.
    """
    if not isinstance(value, dict):
        return None
    suite_id = _clean(value.get("id"))
    if suite_id is None:
        return None
    index = value.get("index")
    if isinstance(index, bool) or not isinstance(index, int) \
            or index < 0:
        return None
    return {"id": suite_id, "index": index}


def _suite_from_env():
    """The suite block the suite runner supplies via the environment."""
    suite_id = os.environ.get("DDR_SUITE_ID")
    if _clean(suite_id) is None:
        return None
    index = os.environ.get("DDR_SUITE_INDEX")
    try:
        index = int(index) if index is not None else None
    except ValueError:
        index = None
    return _suite_block({"id": suite_id, "index": index})


def _sweep_block(value):
    """Normalize a sweep block (None when not a sweep run).

    Keeps the three recorded keys; a block that does not name
    the sweep and the grid point, or whose parameters are not a
    mapping of names to scalar values, is not a sweep record
    and is dropped.
    """
    if not isinstance(value, dict):
        return None
    sweep_id = _clean(value.get("id"))
    point = _clean(value.get("point"))
    parameters = value.get("parameters")
    if sweep_id is None or point is None \
            or not isinstance(parameters, dict) or not parameters:
        return None
    cleaned = {}
    for name, item in parameters.items():
        if isinstance(item, bool) \
                or isinstance(item, (int, float, str)):
            cleaned[name] = item
        else:
            return None
    return {"id": sweep_id, "point": point, "parameters": cleaned}


def _sweep_from_env():
    """The sweep block the runner supplies through the environment."""
    sweep_id = os.environ.get("DDR_SWEEP_ID")
    if _clean(sweep_id) is None:
        return None
    raw = os.environ.get("DDR_SWEEP_PARAMETERS")
    try:
        parameters = json.loads(raw) if raw is not None else None
    except ValueError:
        parameters = None
    return _sweep_block({"id": sweep_id,
                         "point": os.environ.get("DDR_SWEEP_POINT"),
                         "parameters": parameters})


def build_manifest(run_dir, scenario=None, phases=(), started_at=None,
                   finished_at=None, target_commit=None, player=None,
                   environment=None, existing=None, repo_dir=None,
                   retry=None, suite=None, sweep=None):
    """Assemble the manifest dict for run_dir.

    Explicit arguments win, then values already in the existing
    manifest, then what the run directory itself records. Anything
    still unknown stays None. The retry lineage block follows the
    same order (explicit argument, the runner's environment, the
    existing manifest) and is included only for a retry run. The
    suite membership block follows the same order again and is
    included only for a suite run. The sweep block follows the
    same order once more and is included only for a sweep run.
    """
    run_dir = Path(run_dir)
    existing = existing if existing is not None else load_manifest(run_dir)
    player = player or {}
    environment = environment or {}
    old_player = existing.get("player") or {}
    old_env = existing.get("environment") or {}
    old_scenario = existing.get("scenario") or {}
    old_target = existing.get("target") or {}

    scenario_name = _first(scenario, read_scenario_name(run_dir),
                           old_scenario.get("name"))
    if (run_dir / SCENARIO_DEFINITION_FILE).exists():
        definition = SCENARIO_DEFINITION_FILE
    else:
        definition = old_scenario.get("definition")

    if target_commit is None:
        target_commit = os.environ.get("DDR_TARGET_COMMIT")
    if target_commit is None and repo_dir is not None:
        target_commit = detect_target_commit(repo_dir)
    target_commit = _first(target_commit, old_target.get("commit"))

    domain = environment.get("ros_domain_id")
    if domain is None:
        domain = os.environ.get("ROS_DOMAIN_ID")
    if domain is None:
        domain = old_env.get("ros_domain_id")
    if domain is not None:
        try:
            domain = int(domain)
        except (TypeError, ValueError):
            domain = None

    retry_block = _retry_block(retry) or _retry_from_env() \
        or _retry_block(existing.get("retry"))

    suite_block = _suite_block(suite) or _suite_from_env() \
        or _suite_block(existing.get("suite"))

    sweep_block = _sweep_block(sweep) or _sweep_from_env() \
        or _sweep_block(existing.get("sweep"))

    manifest = {
        "run_id": run_dir.name,
        "scenario": {"name": scenario_name, "definition": definition},
        "phases": _merge_phases(run_dir, existing, phases),
        "target": {"commit": target_commit},
        "player": {
            "scenario": _first(player.get("scenario"),
                               os.environ.get("PLAYER_SCENARIO"),
                               old_player.get("scenario"), scenario_name),
            "commit": _first(player.get("commit"),
                             os.environ.get("PLAYER_COMMIT"),
                             old_player.get("commit")),
            "unity_version": _first(player.get("unity_version"),
                                    os.environ.get("PLAYER_UNITY_VERSION"),
                                    old_player.get("unity_version")),
            "built_at": _first(player.get("built_at"),
                               os.environ.get("PLAYER_BUILT_AT"),
                               old_player.get("built_at")),
        },
        "environment": {
            "host": _first(environment.get("host"),
                           os.environ.get("DDR_RUN_HOST"),
                           old_env.get("host")),
            "container": _first(environment.get("container"),
                                os.environ.get("DDR_CONTAINER"),
                                old_env.get("container"), DEFAULT_CONTAINER),
            "ros_domain_id": domain,
        },
        "started_at": _first(started_at, existing.get("started_at"),
                             finished_at) or now_iso(),
        "finished_at": _clean(finished_at) or now_iso(),
        "phase_results": read_phase_results(run_dir),
    }
    if retry_block is not None:
        manifest["retry"] = retry_block
    if suite_block is not None:
        manifest["suite"] = suite_block
    if sweep_block is not None:
        manifest["sweep"] = sweep_block
    return manifest


def write_manifest(run_dir, **kwargs):
    """(Re)write run_manifest.json in run_dir; return the manifest."""
    manifest = build_manifest(run_dir, **kwargs)
    path = Path(run_dir) / MANIFEST_NAME
    path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
                    encoding="utf-8")
    return manifest


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Write or refresh run_manifest.json in a run "
                    "directory from the records the run produced.")
    parser.add_argument("run_dir", help="the run directory (RUN_DIR)")
    parser.add_argument("--scenario",
                        help="scenario name (default: scenario.txt)")
    parser.add_argument("--phase", action="append", default=[],
                        help="a phase this run executed, in order; "
                             "repeatable")
    parser.add_argument("--started-at",
                        help="run start, ISO 8601 (default: the "
                             "existing manifest's value, else now)")
    parser.add_argument("--finished-at",
                        help="run finish, ISO 8601 (default: now)")
    parser.add_argument("--target-commit",
                        help="diff-drive-robot commit under test "
                             "(default: DDR_TARGET_COMMIT, else the "
                             "checkout's HEAD, else null)")
    parser.add_argument("--player-scenario")
    parser.add_argument("--player-commit")
    parser.add_argument("--player-unity-version")
    parser.add_argument("--player-built-at")
    parser.add_argument("--host", help="execution host (default: "
                                       "DDR_RUN_HOST, else null)")
    parser.add_argument("--container",
                        help="execution container (default: "
                             "DDR_CONTAINER, else rus-ros-jazzy)")
    parser.add_argument("--ros-domain-id", type=int,
                        help="ROS_DOMAIN_ID (default: the environment's)")
    parser.add_argument("--retry-of",
                        help="run_id this run retries (Issue #266; "
                             "default: DDR_RETRY_OF_RUN_ID, else the "
                             "existing manifest's value)")
    parser.add_argument("--retry-root",
                        help="first run_id of the retry chain "
                             "(default: the --retry-of value)")
    parser.add_argument("--retry-reason",
                        help="state value that made the earlier run "
                             "eligible: error or invalid")
    parser.add_argument("--retry-attempt", type=int,
                        help="this retry's ordinal in the chain "
                             "(1 for the first retry)")
    parser.add_argument("--suite-id",
                        help="identifier of the suite this run is an "
                             "element of (Issue #290; default: "
                             "DDR_SUITE_ID, else the existing "
                             "manifest's value)")
    parser.add_argument("--suite-index", type=int,
                        help="this element's zero-based position in "
                             "the suite's session list (default: "
                             "DDR_SUITE_INDEX, else the existing "
                             "manifest's value)")
    parser.add_argument("--sweep-id",
                        help="identifier of the sweep this run is a "
                             "grid point of (Issue #293; default: "
                             "DDR_SWEEP_ID, else the existing "
                             "manifest's value)")
    parser.add_argument("--sweep-point",
                        help="the grid point's identifier (default: "
                             "DDR_SWEEP_POINT, else the existing "
                             "manifest's value)")
    parser.add_argument("--sweep-parameters",
                        help="the grid point's parameter values as "
                             "a JSON object (default: "
                             "DDR_SWEEP_PARAMETERS, else the "
                             "existing manifest's value)")
    args = parser.parse_args(argv)
    player = {"scenario": args.player_scenario, "commit": args.player_commit,
              "unity_version": args.player_unity_version,
              "built_at": args.player_built_at}
    environment = {"host": args.host, "container": args.container,
                   "ros_domain_id": args.ros_domain_id}
    retry = None
    if args.retry_of is not None:
        retry = {"of_run_id": args.retry_of,
                 "root_run_id": args.retry_root,
                 "reason": args.retry_reason,
                 "attempt": args.retry_attempt}
    suite = None
    if args.suite_id is not None:
        suite = {"id": args.suite_id, "index": args.suite_index}
    sweep = None
    if args.sweep_id is not None:
        parameters = None
        if args.sweep_parameters is not None:
            try:
                parameters = json.loads(args.sweep_parameters)
            except ValueError:
                parameters = None
        sweep = {"id": args.sweep_id, "point": args.sweep_point,
                 "parameters": parameters}
    try:
        write_manifest(args.run_dir, scenario=args.scenario,
                       phases=args.phase, started_at=args.started_at,
                       finished_at=args.finished_at,
                       target_commit=args.target_commit, player=player,
                       environment=environment, repo_dir=Path.cwd(),
                       retry=retry, suite=suite, sweep=sweep)
    except (OSError, ValueError) as e:
        print(f"write_run_manifest: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
