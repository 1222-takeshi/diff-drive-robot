"""Retry policy for error and invalid runs (Issue #266).

Stage-2 design 6 (docs/psim-lsim-stage2-design.md): when a
session's run ends in an environment error (``error``) or an
invalid measurement (``invalid``), the run may be executed again;
a ``fail`` (the subject did not meet the criteria) is never
retried -- it is a result, not an execution failure, and if a
re-run changed it, that change would be measurement instability,
to be handled as such. A retry never overwrites the original
RUN_DIR: it is a new session with a new RUN_DIR, and the lineage
(the run it retries, the chain's root, the reason, the attempt
ordinal) is recorded in the new run's run_manifest.json ``retry``
block (Issue #250's manifest, extended by this issue) and in the
retry directive itself.

Classification reads only the original run's records, with the
stage-1 rules unchanged:

- Per-evaluation states come from the result JSONs through the
  converter's mapping (convert_result_summary): the verdict
  always follows the result JSON, never a tool exit code (an exit
  code is ambiguous -- verify_arrival's 2 means both a usage /
  environment error and an invalid measurement; Issue #249).
  The canonical entry of each kind decides; an ``invalid`` entry
  decides its kind regardless of canonicity.
- A judgement phase that phase_results records but whose result
  file is missing produced no verdict at all: that is an
  environment error, and the run's state is ``error`` (the same
  reading the alignment decision gives a missing result file).
- The scenario-A constraint check C1 is distinguished from a
  normal timeout: C1's expected result is to stay blocked until
  the controller's timeout (120 s), recorded in the result JSON
  as a ``constraint`` trial with ``constraint_established``. It
  is unscored, never enters the overall verdict, and its timeout
  is not an error signal for this policy. A scored trial's
  timeout is part of a ``fail`` verdict, likewise not an error.

Run-level state: ``invalid`` when any evaluation is invalid,
else ``error`` when a judgement phase's result is missing or an
evaluation is an error, else ``pass`` / ``fail`` from the
evaluations, else ``unjudged``. Only ``error`` and ``invalid``
are eligible. For a registered verification, the registered
document's handling takes precedence over this policy; the tool
runs only on an operator's explicit invocation, never on its
own, and a retry session is an ordinary runner session, so the
registered order of the flow is unchanged.

The retry limit is a yardstick: it is fixed by the base side's
F-4 pre-registration, and this module holds no number of its
own. As of this implementation the F-4 registration document
does not exist yet (checked in ~/workspace/.s2r on 2026-12-06:
F-4 appears only as a planned split item), so the limit is a
required parameter -- --max-retries on the CLI -- to be given
the registered value once the registration is in place. Until
then the mechanism (classification, lineage, the limit check)
is complete and unit-tested with supplied values, and no retry
is run under an invented limit.

Usage:

    python3 -m tools.sim_eval.retry_policy RUN_DIR \\
        --max-retries <registered limit> \\
        [--directive <original directive.yaml>] [--dry-run] \\
        [runner options, same as run_session]

Without --directive the tool only reports the decision. With
--directive it builds the format_version 2 retry directive and,
unless --dry-run, runs it through the session runner. Exit
codes: 0 the decision allows a retry and (for a real run) the
retry session completed; 1 the run is not retried (not eligible,
the limit is reached, or the new run_id is taken); 2 input
errors; a failed retry session propagates the runner's exit
code.
"""

import argparse
import copy
import json
import sys
from pathlib import Path

from tools.sim_eval import convert_result_summary as csr
from tools.sim_eval import run_session as rs
from tools.sim_eval import write_run_manifest
from tools.sim_eval.run_id import validate_run_id

RETRYABLE_STATES = ("error", "invalid")
STATE_VOCABULARY = ("pass", "fail", "invalid", "unjudged", "error")
KINDS = ("arrival", "mapping", "odometry")

EXIT_OK = 0
EXIT_NOT_ALLOWED = 1
EXIT_INPUT = 2

REGISTERED_PRIORITY_NOTE = (
    "for a registered verification, the registered document's "
    "handling takes precedence over this policy; this tool runs "
    "only on an operator's explicit invocation, with the limit "
    "fixed by the F-4 pre-registration")


class RetryError(ValueError):
    """The retry cannot be prepared from the given inputs."""


# --- Classification ---------------------------------------------------


def _phase_records(run_dir, manifest):
    """phase_results records: the manifest's copy, else the file."""
    if manifest and isinstance(manifest.get("phase_results"), list):
        return [record for record in manifest["phase_results"]
                if isinstance(record, dict)]
    try:
        return write_run_manifest.read_phase_results(run_dir)
    except (OSError, ValueError):
        return []


def _missing_result_phases(run_dir, manifest):
    """Judgement phases recorded as run whose result file is absent.

    A phase in phase_results whose tool judges (verify_arrival /
    eval_mapping / eval_odom) but whose result file is not in the
    run directory produced no verdict: an environment error, not
    a measurement outcome. Non-judgement phases (the drive, whose
    result is phases.json) are not considered.
    """
    missing = []
    seen = set()
    for record in _phase_records(run_dir, manifest):
        label = str(record.get("phase") or "").lower()
        kind = csr.PHASE_TO_KIND.get(label) \
            or csr.TOOL_TO_KIND.get(str(record.get("tool") or ""))
        if kind is None or kind in seen:
            continue
        result_file = record.get("result_file")
        exit_code = record.get("exit_code")
        if result_file:
            present = (Path(run_dir) / str(result_file)).is_file()
            unproductive = not present
        else:
            unproductive = isinstance(exit_code, int) and exit_code != 0
        if unproductive:
            missing.append({"phase": record.get("phase"),
                            "kind": kind,
                            "tool": record.get("tool"),
                            "result_file": result_file,
                            "exit_code": exit_code})
            seen.add(kind)
    return missing


def _kind_statuses(entries):
    """Per-kind states from the converter's entries.

    The canonical entry decides its kind; an invalid entry
    decides its kind regardless of canonicity (an invalid
    measurement is a fact about the run whichever file aggregation
    would count). Several non-canonical entries with no invalid
    leave the kind unjudged rather than guessed.
    """
    statuses = {}
    for kind in KINDS:
        candidates = [entry for entry in entries
                      if entry["evaluation"]["kind"] == kind]
        if not candidates:
            continue
        if any(entry["verdict"]["status"] == "invalid"
               for entry in candidates):
            statuses[kind] = "invalid"
            continue
        canonical = [entry for entry in candidates
                     if entry.get("canonical")]
        if canonical:
            statuses[kind] = canonical[0]["verdict"]["status"]
        elif len(candidates) == 1:
            statuses[kind] = candidates[0]["verdict"]["status"]
        else:
            statuses[kind] = "unjudged"
    return statuses


def _constraint_info(run_dir):
    """The scenario-A constraint check (C1), read from the trials.

    C1 is recorded as a trial with ``constraint`` true; its
    expected result is to stay blocked until the controller's
    timeout, with ``constraint_established`` true. The block is
    reported so the classification shows the distinction was
    applied: the constraint trial's timeout is never read as an
    error or as a scored timeout.
    """
    found = csr.load_result_files(run_dir)
    info = None
    for _name, payload in found["arrival"]:
        trials = [trial for trial in payload.get("trials") or []
                  if isinstance(trial, dict) and trial.get("constraint")]
        if not trials:
            continue
        values = [trial.get("constraint_established")
                  for trial in trials]
        established = all(values) \
            if values and all(value is not None for value in values) \
            else None
        info = {
            "present": True,
            "established": established,
            "final_statuses": [trial.get("status") for trial in trials],
            "expected_timeout": all(
                trial.get("status") == "timeout" for trial in trials),
        }
    return info


def _lineage(manifest):
    """The manifest's retry block, normalized (None: original run)."""
    if not manifest:
        return None
    block = manifest.get("retry")
    if not isinstance(block, dict) or not block.get("of_run_id"):
        return None
    attempt = block.get("attempt")
    if isinstance(attempt, bool) or not isinstance(attempt, int) \
            or attempt < 1:
        attempt = 1
    return {"of_run_id": block["of_run_id"],
            "root_run_id": block.get("root_run_id")
            or block["of_run_id"],
            "reason": block.get("reason"),
            "attempt": attempt}


def classify_run(run_dir):
    """Classify one finished run from its records.

    Returns the per-kind states, the missing-result phases, the
    constraint-check reading, the run-level state, whether the
    run is eligible for a retry (state error or invalid), the
    reason (the state value) and the run's own lineage (its
    attempt ordinal in its chain; 0 for an original run).
    """
    run_dir = Path(run_dir)
    manifest = csr.load_manifest(run_dir)
    run_block, entries = csr.build_run(run_dir)
    statuses = _kind_statuses(entries)
    missing = _missing_result_phases(run_dir, manifest)
    lineage = _lineage(manifest)

    if any(status == "invalid" for status in statuses.values()):
        state = "invalid"
    elif missing or any(status == "error"
                        for status in statuses.values()):
        state = "error"
    elif statuses and all(status == "pass"
                          for status in statuses.values()):
        state = "pass"
    elif any(status == "fail" for status in statuses.values()):
        state = "fail"
    else:
        state = "unjudged"

    eligible = state in RETRYABLE_STATES
    return {
        "run_id": run_block["run_id"],
        "scenario": (run_block.get("scenario") or {}).get("name"),
        "evaluations": statuses,
        "missing_result_phases": missing,
        "constraint": _constraint_info(run_dir),
        "state": state,
        "eligible": eligible,
        "reason": state if eligible else None,
        "lineage": lineage,
        "attempt": lineage["attempt"] if lineage else 0,
    }


# --- Decision -----------------------------------------------------------


def _validate_ids(decision):
    """Refuse a decision carrying an ID outside the run_id grammar.

    The IDs come from the run's records and end up in paths, the
    report and the retry directive. new_run_id exists only when
    the retry is allowed.
    """
    validate_run_id(decision["run_id"], RetryError)
    lineage = decision.get("lineage") or {}
    if "of_run_id" in lineage:
        validate_run_id(lineage["of_run_id"], RetryError)
    validate_run_id(lineage.get("root_run_id") or decision["run_id"],
                    RetryError)
    if decision["allowed"]:
        validate_run_id(decision["new_run_id"], RetryError)


def decide(run_dir, max_retries):
    """The retry decision for one run under a supplied limit.

    `max_retries` is the limit fixed by the F-4 pre-registration
    (the maximum number of retries in one chain). It is required:
    this policy holds no number of its own, so an absent or
    malformed value is an input error, never a default.
    """
    if isinstance(max_retries, bool) \
            or not isinstance(max_retries, int) or max_retries < 0:
        raise RetryError(
            "max_retries: supply the retry limit fixed by the F-4 "
            "pre-registration as a non-negative integer; this "
            f"policy holds no limit of its own (got {max_retries!r})")
    decision = classify_run(run_dir)
    attempt = decision["attempt"]
    allowed = decision["eligible"] and attempt < max_retries
    lineage = decision.get("lineage") or {}
    root_run_id = lineage.get("root_run_id") or decision["run_id"]
    decision.update({
        "max_retries": max_retries,
        "allowed": allowed,
        "new_attempt": attempt + 1 if allowed else None,
        "new_run_id": (f"{root_run_id}-retry{attempt + 1}"
                       if allowed else None),
        "note": REGISTERED_PRIORITY_NOTE,
    })
    _validate_ids(decision)
    if not decision["eligible"]:
        decision["blocked_by"] = (
            f"state is {decision['state']}; only error and invalid "
            "runs are retried")
    elif not allowed:
        decision["blocked_by"] = (
            f"retry limit reached (attempt {attempt} of "
            f"{max_retries})")
    return decision


def build_retry_directive(raw_directive, decision):
    """The format_version 2 directive that re-runs a run.

    The original directive is copied as written (its commit refs
    resolve again at retry time, and the new manifest records the
    resolved values); only the version, the run_id and the retry
    block change. The directive's scenario must be the classified
    run's scenario: retrying a different session than the one
    classified is refused.
    """
    if not decision["allowed"]:
        raise RetryError("the decision does not allow a retry")
    _validate_ids(decision)
    scenario = decision.get("scenario")
    if scenario and raw_directive.get("scenario") != scenario:
        raise RetryError(
            f"directive scenario {raw_directive.get('scenario')!r} "
            f"does not match the classified run's scenario "
            f"{scenario!r}; refusing to retry a different session")
    lineage = decision.get("lineage") or {}
    new = copy.deepcopy(raw_directive)
    new["format_version"] = 2
    new["run_id"] = decision["new_run_id"]
    new["retry"] = {
        "of_run_id": decision["run_id"],
        "root_run_id": lineage.get("root_run_id") or decision["run_id"],
        "reason": decision["reason"],
        "attempt": decision["new_attempt"],
    }
    return new


def execute_retry(run_dir, raw_directive, max_retries, components,
                  expected_minutes=rs.DEFAULT_EXPECTED_MINUTES,
                  dry_run=False, log=None):
    """Decide and, when allowed and not a dry run, run the retry.

    Returns (exit_code, report). The retry session is an ordinary
    runner session over the retry directive; its exit code is
    propagated. A new run_id that is already taken is refused
    rather than renamed, so the lineage names stay unambiguous.
    """
    decision = decide(run_dir, max_retries)
    report = {"tool": "tools.sim_eval.retry_policy",
              "decision": decision}
    if not decision["allowed"]:
        report["result"] = "not_retried"
        return EXIT_NOT_ALLOWED, report
    new_directive = build_retry_directive(raw_directive, decision)
    report["retry_directive"] = new_directive
    if components.run_id_exists(decision["new_run_id"]):
        report["result"] = "run_id_collision"
        report["detail"] = (f"run_id {decision['new_run_id']} is "
                            "already taken; refusing to rename a "
                            "retry")
        return EXIT_NOT_ALLOWED, report
    if dry_run:
        report["result"] = "dry_run"
        return EXIT_OK, report
    exit_code, session_report = rs.run_session(
        new_directive, components,
        expected_minutes=expected_minutes, log=log)
    report["session"] = session_report
    report["result"] = "session_completed" \
        if exit_code == rs.EXIT_OK else "session_failed"
    return exit_code, report


# --- CLI ------------------------------------------------------------------


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Decide and run the retry of an error or "
                    "invalid sim run (stage-2 design 6, Issue "
                    "#266). The retry limit is the value fixed by "
                    "the F-4 pre-registration; it is required and "
                    "never defaulted.")
    parser.add_argument("run_dir",
                        help="the finished run's directory (RUN_DIR) "
                             "on the host, as for the converter")
    parser.add_argument("--max-retries", type=int, required=True,
                        help="maximum retries in one chain, as "
                             "fixed by the F-4 pre-registration")
    parser.add_argument("--directive", default=None,
                        help="the original session's execution "
                             "directive YAML; without it, only the "
                             "decision is reported")
    parser.add_argument("--dry-run", action="store_true",
                        help="report the decision and the retry "
                             "directive without running the session")
    parser.add_argument("--directive-out", default=None,
                        help="also write the retry directive YAML "
                             "to this path")
    parser.add_argument("--report", default=None,
                        help="also write the report JSON to this "
                             "path")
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
                        default=None,
                        help="occupancy record file (default: the "
                             "runner's)")
    parser.add_argument("--archive-root",
                        default=str(rs.DEFAULT_ARCHIVE_ROOT),
                        help="run archive root, for run_id "
                             "collision checks")
    parser.add_argument("--expected-minutes", type=float,
                        default=rs.DEFAULT_EXPECTED_MINUTES,
                        help="expected session duration recorded in "
                             "the occupancy")
    parser.add_argument("--settle-sec", type=float,
                        default=None,
                        help="player settle wait after launch "
                             "(default: the runner's)")
    parser.add_argument("--docker-bin", default="docker",
                        help="docker command (default docker)")
    args = parser.parse_args(argv)

    from tools.sim_eval import player_control, sim_occupancy
    components = rs.RealComponents(
        target_repo=Path(args.target_repo) if args.target_repo
        else rs.default_target_repo(),
        player_repo=Path(args.player_repo).expanduser(),
        container=args.container, docker_bin=args.docker_bin,
        occupancy_file=args.occupancy_file
        or str(sim_occupancy.DEFAULT_FILE),
        archive_root=Path(args.archive_root).expanduser(),
        settle_sec=args.settle_sec
        if args.settle_sec is not None
        else player_control.DEFAULT_SETTLE_SEC)

    run_dir = Path(args.run_dir)
    if not run_dir.is_dir():
        print(json.dumps({"tool": "tools.sim_eval.retry_policy",
                          "result": "input_error",
                          "detail": f"not a directory: {run_dir}"},
                         ensure_ascii=False, indent=2))
        return EXIT_INPUT
    try:
        if args.directive is None:
            decision = decide(run_dir, args.max_retries)
            report = {"tool": "tools.sim_eval.retry_policy",
                      "decision": decision,
                      "result": "decision_only"}
            exit_code = EXIT_OK if decision["allowed"] \
                else EXIT_NOT_ALLOWED
        else:
            raw = rs.load_directive(args.directive)
            exit_code, report = execute_retry(
                run_dir, raw, args.max_retries, components,
                expected_minutes=args.expected_minutes,
                dry_run=args.dry_run)
    except (rs.DirectiveError, RetryError) as e:
        print(json.dumps({"tool": "tools.sim_eval.retry_policy",
                          "result": "input_error", "detail": str(e)},
                         ensure_ascii=False, indent=2))
        return EXIT_INPUT
    if args.directive_out and report.get("retry_directive"):
        import yaml
        Path(args.directive_out).write_text(
            yaml.safe_dump(report["retry_directive"],
                           sort_keys=False, allow_unicode=True),
            encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if args.report:
        Path(args.report).write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
