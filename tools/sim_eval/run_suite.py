"""Suite runner: run a declared list of sessions in order (Issue #290).

Stage-3 design 1 (docs/psim-lsim-stage3-design.md): on top of the
stage-2 session runner (run_session.py), a suite is a declared
list of sessions executed one after another by this Mac-side
orchestrator, so a multi-scenario run or a version comparison no
longer needs manual sequencing. The suite runner stays outside
the sessions: each element is handed to run_session.run_session
unchanged, and the per-session records (RUN_DIR,
phase_results.json, run_manifest.json, result JSONs,
result_summary.json in format version 1) are exactly the stage-2
records. The suite aggregation table and the version-comparison
table are a separate split item (Issue #291); this runner's own
record is the suite report described below.

The suite directive is a YAML file (format_version 1, the only
version; the finalized form is recorded in the stage-3 design,
which is the format's canonical document):

    format_version: 1
    suite_id: i290-suite-20261210        # optional
    memo: "all registered scenarios"     # optional, not judged
    defaults:                            # optional base values
      target: {commit: <diff-drive-robot commit>}
      player: {commit: <robots-unity-sim commit>}
    sessions:                            # required, non-empty
      - scenario: plain
        player: {scenario: plain}
        run_id: i290-suite-20261210-p1
      - directive: directives/house.yaml # a session directive file
        memo: "house with a new target"  #   ... with overrides
        target: {commit: <another commit>}

Each element is a session directive (the stage-2 execution
directive, format_version 1 or 2) assembled by merging, in
increasing precedence: the suite's ``defaults``, the element's
referenced ``directive`` file, and the element's own keys. The
``target`` and ``player`` mappings merge key by key (so an
element can override target.commit alone); every other key is
replaced as a whole. ``directive`` paths are read relative to
the suite file's directory. An element that does not state a
format_version is read as format_version 1 (the plain session
form); a retry element states format_version 2 and its
``retry`` block explicitly, as in a standalone directive. All
elements are validated with the session runner's own validation
before anything runs, so a malformed element fails the suite up
front rather than midway; the resolved run_ids are written back
into the elements, and two elements resolving to the same
run_id are refused.

suite_id defaults to the session runner's naming practice:
<prefix>-suite-<YYYYMMDD>, the prefix taken from a #<issue>
reference in the memo when present, else "suite", with a numeric
suffix when the name is already used as an archived run's name.
Each element's run_manifest.json carries the suite membership
({"suite": {"id": ..., "index": ...}}, index zero-based) through
the session runner's environment supply (DDR_SUITE_*); the
result summary format is unchanged.

Occupancy stays per session (stage-3 design 1): the suite never
holds the container across elements, so another session may run
in a gap. A failed element does not stop the suite -- the
remaining elements still run -- except under the abort
conditions fixed here (the stage-3 design's open item 7):

- an element is refused because the container is occupied: the
  remaining elements would be refused the same way, so the
  suite stops;
- two consecutive elements end in an infrastructure failure
  (the session report's failure_class, i.e. the player build /
  launch or the target deployment failed): the same cause would
  very likely fail the rest, so the suite stops.

Elements not run because of an abort are recorded as
``not_run`` in the suite report. Retries follow the stage-2
policy (retry_policy.py): when --max-retries supplies the limit
fixed by the F-4 pre-registration, each element's finished run
is classified from its archived records and, while the decision
allows, re-run as an ordinary retry session (a format_version 2
directive with the lineage block), keeping the same suite
membership. A fail is never retried. Without --max-retries no
retry is attempted: this runner holds no limit of its own.

Exit codes: 0 every element's final session completed with exit
code 0; 1 aborted (an element was refused: the container is
occupied); 2 the suite directive is invalid; 3 aborted (two
consecutive infrastructure failures); 4 the suite ran its course
but at least one element's final session returned non-zero.
"""

import argparse
import json
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from tools.sim_eval import player_control
from tools.sim_eval import retry_policy
from tools.sim_eval import run_session as rs
from tools.sim_eval import sim_occupancy

FORMAT_VERSION = 1
KNOWN_FORMAT_VERSIONS = (1,)
MERGED_MAPPING_KEYS = ("target", "player")
INFRA_ABORT_STREAK = 2

EXIT_OK = 0
EXIT_REFUSED = 1
EXIT_INVALID = 2
EXIT_INFRA_ABORT = 3
EXIT_ELEMENT_FAILED = 4


class SuiteError(ValueError):
    """The suite directive is invalid; no element runs."""


@dataclass
class Suite:
    """A validated suite: the id and the merged element directives.

    `elements` are raw session-directive dicts, already merged
    and validated; each carries its final run_id.
    """

    format_version: int
    suite_id: str
    memo: str
    elements: list


# --- Loading and merging ----------------------------------------------


def load_suite(path):
    """Read a suite directive YAML file into a dict."""
    try:
        text = Path(path).read_text(encoding="utf-8")
    except OSError as e:
        raise SuiteError(f"cannot read suite directive {path}: {e}")
    return _parse_suite_yaml(text, str(path))


def _parse_suite_yaml(text, where):
    import yaml

    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as e:
        raise SuiteError(f"{where}: invalid YAML: {e}")
    if not isinstance(data, dict):
        raise SuiteError(f"{where}: not a suite directive "
                         "(expected a mapping)")
    return data


def _load_referenced_directive(ref, base_dir, where):
    """Load the session directive YAML an element references."""
    path = Path(ref)
    if not path.is_absolute():
        path = Path(base_dir) / path
    try:
        return rs.load_directive(path)
    except rs.DirectiveError as e:
        raise SuiteError(f"{where}: {e}")


def merge_element(base, override):
    """Merge one layer of an element over the layers below it.

    The ``target`` and ``player`` mappings merge key by key;
    every other key is replaced as a whole. Neither input is
    modified.
    """
    merged = dict(base)
    for key, value in override.items():
        if key in MERGED_MAPPING_KEYS \
                and isinstance(merged.get(key), dict) \
                and isinstance(value, dict):
            combined = dict(merged[key])
            combined.update(value)
            merged[key] = combined
        else:
            merged[key] = value
    return merged


def build_elements(raw, base_dir):
    """The merged raw session directive of every element.

    Layers, in increasing precedence: the suite's ``defaults``,
    the element's referenced ``directive`` file, the element's
    own keys (everything except ``directive`` itself).
    """
    defaults = raw.get("defaults")
    if defaults is None:
        defaults = {}
    if not isinstance(defaults, dict):
        raise SuiteError("defaults: must be a mapping of execution "
                         "directive fields")
    sessions = raw.get("sessions")
    if not isinstance(sessions, list) or not sessions:
        raise SuiteError("sessions: required, a non-empty list of "
                         "session elements")
    elements = []
    for index, element in enumerate(sessions):
        where = f"sessions[{index}]"
        if not isinstance(element, dict):
            raise SuiteError(f"{where}: must be a mapping (a session "
                             "directive, or a directive reference "
                             "with overrides)")
        merged = dict(defaults)
        ref = element.get("directive")
        if ref is not None:
            if not isinstance(ref, str) or not ref.strip():
                raise SuiteError(f"{where}.directive: a path to a "
                                 "session directive YAML file")
            merged = merge_element(
                merged, _load_referenced_directive(ref, base_dir, where))
        own = {key: value for key, value in element.items()
               if key != "directive"}
        merged = merge_element(merged, own)
        if "format_version" not in merged:
            # An element written inline in the suite file is a
            # plain session directive; format_version 2 (the
            # retry form) is always stated explicitly.
            merged["format_version"] = 1
        elements.append(merged)
    return elements


def generate_suite_id(memo, exists, today=None):
    """The default suite_id: the session runner's naming practice.

    <prefix>-suite-<YYYYMMDD>, where the prefix is i<issue
    number> when the memo names an issue (#290 style), else
    "suite". A name that is already used gets a numeric suffix.
    `exists(suite_id)` reports names already taken.
    """
    today = today or datetime.now().astimezone()
    prefix = "suite"
    if memo:
        match = rs._ISSUE_REF_RE.search(str(memo))
        if match:
            prefix = f"i{match.group(1)}"
    base = f"{prefix}-suite-{today.strftime('%Y%m%d')}"
    candidate = base
    suffix = 2
    while exists(candidate):
        candidate = f"{base}-{suffix}"
        suffix += 1
    return candidate


def validate_suite(raw, components, base_dir="."):
    """Validate a raw suite directive; return a Suite.

    Every element is validated with the session runner's own
    validation (commits resolve, the player checkout matches,
    run_ids are final), so an invalid element fails the suite
    before anything runs. Two elements with the same run_id are
    refused: their records would collide in the archive.
    """
    version = raw.get("format_version")
    if isinstance(version, bool) or not isinstance(version, int):
        raise SuiteError(
            f"format_version: required, an integer (known: "
            f"{list(KNOWN_FORMAT_VERSIONS)}); got {version!r}")
    if version not in KNOWN_FORMAT_VERSIONS:
        raise SuiteError(
            f"format_version: unknown version {version} (known: "
            f"{list(KNOWN_FORMAT_VERSIONS)}); refusing to "
            "reinterpret it")
    memo = raw.get("memo")
    elements = []
    seen_run_ids = {}
    for index, element_raw in enumerate(build_elements(raw, base_dir)):
        try:
            directive = rs.validate_directive(element_raw, components)
        except rs.DirectiveError as e:
            raise SuiteError(f"sessions[{index}]: {e}")
        if directive.run_id in seen_run_ids:
            raise SuiteError(
                f"sessions[{index}]: run_id {directive.run_id!r} is "
                f"also used by sessions[{seen_run_ids[directive.run_id]}];"
                " the elements' records would collide")
        seen_run_ids[directive.run_id] = index
        element_raw["run_id"] = directive.run_id
        elements.append(element_raw)
    suite_id = raw.get("suite_id")
    if suite_id is not None:
        try:
            suite_id = rs._validate_run_id(suite_id)
        except rs.DirectiveError as e:
            raise SuiteError(str(e).replace("run_id", "suite_id", 1))
        if suite_id in seen_run_ids:
            raise SuiteError(
                f"suite_id {suite_id!r} is also an element's run_id; "
                "the suite and its runs must stay distinguishable")
    else:
        suite_id = generate_suite_id(
            memo, lambda candidate: components.run_id_exists(candidate))
    return Suite(format_version=version, suite_id=suite_id,
                 memo=memo, elements=elements)


# --- Execution ----------------------------------------------------------


def _default_session_runner(raw, components, mapping_eval_hook=None,
                            archive_hook=None, expected_minutes=None,
                            suite=None):
    return rs.run_session(raw, components,
                          mapping_eval_hook=mapping_eval_hook,
                          archive_hook=archive_hook,
                          expected_minutes=expected_minutes,
                          suite=suite)


def _run_one(raw, components, suite_membership, expected_minutes,
             session_runner, log):
    """Run one session (an element or one of its retries)."""
    scenario = raw.get("scenario")
    hook = None
    if isinstance(scenario, str):
        hook = rs.make_mapping_eval_hook(components, scenario)
    return session_runner(raw, components, mapping_eval_hook=hook,
                          archive_hook=components.archive,
                          expected_minutes=expected_minutes,
                          suite=suite_membership)


def _archived(run_id, archive_root):
    """Whether run_id's records are in the archive (retry input)."""
    return (Path(archive_root) / run_id).is_dir()


def run_suite(raw_suite, components, base_dir=".",
              max_retries=None,
              expected_minutes=rs.DEFAULT_EXPECTED_MINUTES,
              archive_root=None, session_runner=None,
              decide_retry=None, build_retry=None, log=None):
    """Run a suite; return (exit_code, report).

    `max_retries` is the retry limit fixed by the F-4
    pre-registration, or None for no retries (this runner holds
    no limit of its own). `session_runner`, `decide_retry` and
    `build_retry` are the connection points the unit tests
    substitute; they default to run_session.run_session and
    retry_policy's decision and directive building.
    """
    log = log or (lambda line: print(line, file=sys.stderr))
    session_runner = session_runner or _default_session_runner
    decide_retry = decide_retry or retry_policy.decide
    build_retry = build_retry or retry_policy.build_retry_directive
    if archive_root is None:
        archive_root = getattr(components, "archive_root",
                               rs.DEFAULT_ARCHIVE_ROOT)
    report = {"tool": "tools.sim_eval.run_suite",
              "started_at": rs.now_iso(), "result": None,
              "abort": None, "elements": []}
    if max_retries is not None and (
            isinstance(max_retries, bool)
            or not isinstance(max_retries, int) or max_retries < 0):
        report["result"] = "invalid"
        report["detail"] = (f"max_retries: a non-negative integer "
                            f"(the F-4 registered limit) or None; "
                            f"got {max_retries!r}")
        report["finished_at"] = rs.now_iso()
        return EXIT_INVALID, report
    report["max_retries"] = max_retries
    try:
        suite = validate_suite(raw_suite, components,
                               base_dir=base_dir)
    except SuiteError as e:
        report["result"] = "invalid"
        report["detail"] = str(e)
        report["finished_at"] = rs.now_iso()
        return EXIT_INVALID, report
    report["suite_id"] = suite.suite_id
    if suite.memo is not None:
        report["memo"] = suite.memo
    log(f"run_suite: suite_id={suite.suite_id} "
        f"elements={len(suite.elements)}")

    infra_streak = 0
    abort = None
    any_element_failed = False
    for index, element_raw in enumerate(suite.elements):
        if abort is not None:
            report["elements"].append({
                "index": index,
                "run_id": element_raw.get("run_id"),
                "scenario": element_raw.get("scenario"),
                "status": "not_run",
                "detail": f"suite aborted before this element: "
                          f"{abort['reason']}"})
            continue
        membership = {"id": suite.suite_id, "index": index}
        exit_code, session_report = _run_one(
            element_raw, components, membership, expected_minutes,
            session_runner, log)
        entry = {"index": index,
                 "run_id": session_report.get("run_id"),
                 "scenario": session_report.get("scenario"),
                 "exit_code": exit_code,
                 "result": session_report.get("result"),
                 "failure_class": session_report.get("failure_class"),
                 "session": session_report, "retries": []}
        # Retries of this element (stage-2 policy): classify the
        # archived run and re-run while the decision allows. The
        # retry sessions keep the element's suite membership.
        current_raw = element_raw
        current_exit = exit_code
        current_report = session_report
        while max_retries is not None:
            run_id = current_report.get("run_id")
            if run_id is None or not _archived(run_id, archive_root):
                break
            try:
                decision = decide_retry(Path(archive_root) / run_id,
                                        max_retries)
            except Exception as e:
                entry["retries"].append(
                    {"of_run_id": run_id, "decision_error": str(e)})
                break
            record = {"of_run_id": run_id,
                      "state": decision.get("state"),
                      "allowed": decision.get("allowed"),
                      "blocked_by": decision.get("blocked_by")}
            if not decision.get("allowed"):
                entry["retries"].append(record)
                break
            try:
                retry_raw = build_retry(current_raw, decision)
            except Exception as e:
                record["build_error"] = str(e)
                entry["retries"].append(record)
                break
            if components.run_id_exists(decision["new_run_id"]):
                record["build_error"] = (
                    f"run_id {decision['new_run_id']} is already "
                    "taken; refusing to rename a retry")
                entry["retries"].append(record)
                break
            current_exit, current_report = _run_one(
                retry_raw, components, membership, expected_minutes,
                session_runner, log)
            record.update({
                "new_run_id": decision["new_run_id"],
                "exit_code": current_exit,
                "result": current_report.get("result"),
                "failure_class": current_report.get("failure_class"),
                "session": current_report})
            entry["retries"].append(record)
            current_raw = retry_raw
        # The element's outcome is its final session's (the last
        # retry when retried): that is the run a reader follows.
        entry["final_run_id"] = current_report.get("run_id")
        entry["final_exit_code"] = current_exit
        entry["final_result"] = current_report.get("result")
        entry["final_failure_class"] = current_report.get(
            "failure_class")
        report["elements"].append(entry)
        if current_exit != rs.EXIT_OK:
            any_element_failed = True
        if current_exit == rs.EXIT_REFUSED:
            abort = {"reason": "refused",
                     "detail": "an element was refused (the "
                               "container is occupied); the "
                               "remaining elements would be "
                               "refused the same way",
                     "at_index": index}
        elif current_report.get("failure_class") == "infrastructure":
            infra_streak += 1
            if infra_streak >= INFRA_ABORT_STREAK:
                abort = {"reason": "infrastructure_streak",
                         "detail": f"{INFRA_ABORT_STREAK} consecutive "
                                   "elements ended in an "
                                   "infrastructure failure; the same "
                                   "cause would very likely fail "
                                   "the rest",
                         "at_index": index}
        else:
            infra_streak = 0
    report["abort"] = abort
    report["finished_at"] = rs.now_iso()
    if abort is not None:
        report["result"] = "aborted"
        if abort["reason"] == "refused":
            return EXIT_REFUSED, report
        return EXIT_INFRA_ABORT, report
    report["result"] = "completed"
    if any_element_failed:
        return EXIT_ELEMENT_FAILED, report
    return EXIT_OK, report


# --- CLI ------------------------------------------------------------------


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Run a suite of registered sim sessions from "
                    "a suite directive (stage-3 design 1, Issue "
                    "#290).")
    parser.add_argument("suite",
                        help="suite directive YAML (format_version 1)")
    parser.add_argument("--max-retries", type=int, default=None,
                        help="retry limit per element, as fixed "
                             "by the F-4 pre-registration; without "
                             "it, no element is retried")
    parser.add_argument("--container", default=rs.DEFAULT_CONTAINER,
                        help=f"container name (default "
                             f"{rs.DEFAULT_CONTAINER})")
    parser.add_argument("--target-repo", default=None,
                        help="host checkout of diff-drive-robot "
                             "(default: the checkout this tool is in)")
    parser.add_argument("--player-repo", default=rs.DEFAULT_PLAYER_REPO,
                        help="robots-unity-sim clone "
                             f"(default {rs.DEFAULT_PLAYER_REPO})")
    parser.add_argument("--occupancy-file",
                        default=str(sim_occupancy.DEFAULT_FILE),
                        help="occupancy record file (default "
                             f"{sim_occupancy.DEFAULT_FILE})")
    parser.add_argument("--archive-root",
                        default=str(rs.DEFAULT_ARCHIVE_ROOT),
                        help="run archive root (default "
                             f"{rs.DEFAULT_ARCHIVE_ROOT})")
    parser.add_argument("--expected-minutes", type=float,
                        default=rs.DEFAULT_EXPECTED_MINUTES,
                        help="expected session duration recorded "
                             "in each element's occupancy "
                             f"(default {rs.DEFAULT_EXPECTED_MINUTES})")
    parser.add_argument("--settle-sec", type=float,
                        default=player_control.DEFAULT_SETTLE_SEC,
                        help="player settle wait after launch "
                             f"(default "
                             f"{player_control.DEFAULT_SETTLE_SEC})")
    parser.add_argument("--docker-bin", default="docker",
                        help="docker command (default docker)")
    parser.add_argument("--report", default=None,
                        help="also write the suite report JSON to "
                             "this path")
    args = parser.parse_args(argv)
    components = rs.RealComponents(
        target_repo=Path(args.target_repo) if args.target_repo
        else rs.default_target_repo(),
        player_repo=Path(args.player_repo).expanduser(),
        container=args.container, docker_bin=args.docker_bin,
        occupancy_file=args.occupancy_file,
        archive_root=Path(args.archive_root).expanduser(),
        settle_sec=args.settle_sec)
    try:
        raw = load_suite(args.suite)
    except SuiteError as e:
        report = {"tool": "tools.sim_eval.run_suite",
                  "result": "invalid", "detail": str(e)}
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return EXIT_INVALID
    exit_code, report = run_suite(
        raw, components, base_dir=str(Path(args.suite).parent),
        max_retries=args.max_retries,
        expected_minutes=args.expected_minutes)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if args.report:
        Path(args.report).write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
