"""Loop driver: run a suite, compare against a baseline, and
detect regressions (Issue #301).

The loop-engineering frame (docs/loop-engineering-design.md):
one round of the evaluation loop is "execute -> read the
summaries -> compare with the previous round -> detect
regressions -> report", driven as a mechanism instead of manual
work. This module is the thin driver over the existing parts:
the suite runner (run_suite.py) executes, the archived runs'
result_summary.json files (result summary format version 1) are
the read side, and retry handling stays inside the suite runner
(the stage-2 policy: only error / invalid runs are retried, a
fail is never retried, the limit comes from the F-4
pre-registration via --max-retries).

The loop directive is a YAML file (format_version 1 for an
executed round, or 2 when the directive names its mode; the
design document is the format's canonical record):

    format_version: 1
    loop_id: i301-loop-20261210        # optional
    memo: "weekly regression watch"    # optional, not judged
    suite: suites/plain3.yaml          # suite directive path
    suite_sha256: 0123abcd...          # optional, see below
    baseline: baselines/plain3.json    # baseline definition path
    regression:                        # optional metric rules
      metric_rules:
        - kind: mapping
          metric: wall_reproduction_min
          direction: higher_is_better  # or lower_is_better
          max_regression: 0.02

``suite_sha256`` (optional) records the SHA-256 of the suite
directive file, the ref+sha256 reference style agreed for loop
specs (docs/psim-lsim-stage3-design.md, the suite-reference
rules). When it is present, the driver hashes the file before
running and refuses to run on a mismatch: the round ends
invalid and the report records the declared and actual hashes.
When it is absent, no check is made and the driver behaves as
before. Either way, the report records the actual hash of the
suite directive file the round used, so a report stands as
provenance for the round's inputs. ``suite`` and ``baseline``
are read relative to the loop
directive's directory. The baseline definition is a JSON file
({"format": "loop-baseline", "version": 1, "runs": [<run_id>,
...], ...}) naming archived runs whose canonical summary entries
form the baseline side. Registering or replacing a baseline is
manual work by design: the loop never updates it, whatever the
outcome.

Format version 2 also admits a read-only replay, which is not
an executed round: no suite runs, and the current side is a
named set of archived runs compared retrospectively with the
same reading, pairing and detection code.

    format_version: 2
    mode: replay
    loop_id: i301-loop-replay-20261210
    baseline: baselines/plain3.json
    replay:
      current_runs: [i290-suite3-20261210-plain]

A replay directive carries no ``suite`` or ``suite_sha256``.
Its report carries ``mode: replay`` and a ``replay`` block
stating that nothing was executed, together with the path and
SHA-256 of the directive (when the CLI supplies it), the
baseline definition, and each side's result summary and run
manifest. The archived runs and the baseline are never changed.

Comparison follows the contract in the design document: entries
are paired by (scenario, kind); when one side holds several
canonical entries for a key, the one with the latest started_at
represents the side and the rest are recorded as superseded (the
presentation tables are Issue #291's layer; this driver keeps
only the pairing the detection needs). Regression detection is a
separate yardstick from the registered pass criteria: a finding
never changes a run's recorded verdict, and a pass under the
registered criteria can still be reported as a regression
against the baseline. Findings are:

- status_regression: a cell that was pass in the baseline is
  not pass now;
- metric_regression: a numeric metric named by a rule moved in
  the worsening direction by more than max_regression;
- missing_entry: a cell present in the baseline is absent now.

New cells and improvements are reported as notes, not findings.

The report carries its own format version
(report_format_version) and the loop directive's
format_version. Each finding also carries the provenance the
cross-track next-step proposal records draw from the report:
both sides' subjects and retry attempts (the attempt ordinal
of each run's retry lineage in its run_manifest.json; 0 for an
original run), and a cell_ref JSON Pointer to the finding's
cell in the report's comparison.

Exit codes: 0 the round completed with no findings; 1 the
round completed with findings; 2 the loop directive or the
inputs are invalid; 3 the round did not complete (the suite
aborted). The registered criteria's own verdicts are not this
driver's exit code; they live in each run's result summary.
"""

import argparse
import hashlib
import json
import re
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from tools.sim_eval import player_control
from tools.sim_eval import run_session as rs
from tools.sim_eval import run_suite
from tools.sim_eval import sim_occupancy
from tools.sim_eval.run_id import validate_run_id

FORMAT_VERSION = 1
KNOWN_FORMAT_VERSIONS = (1, 2)
MODES = ("execute", "replay")
BASELINE_FORMAT = "loop-baseline"
BASELINE_VERSION = 1
SUMMARY_FORMAT = "result-summary"
SUMMARY_NAME = "result_summary.json"
MANIFEST_NAME = "run_manifest.json"
REPORT_FORMAT_VERSION = 1

DIRECTIONS = ("higher_is_better", "lower_is_better")

_SHA256_RE = re.compile(r"[0-9a-fA-F]{64}")

EXIT_OK = 0
EXIT_REGRESSIONS = 1
EXIT_INVALID = 2
EXIT_ABORTED = 3


class LoopError(ValueError):
    """The loop directive or its inputs are invalid."""


@dataclass
class Loop:
    """A validated loop directive.

    `suite_path` and `baseline_path` are resolved against the
    loop directive's directory. `metric_rules` are validated
    rule dicts (kind / metric / direction / max_regression).
    `suite_sha256` is the declared SHA-256 of the suite
    directive file (lowercase hex), or None when the directive
    does not declare one. A replay has no suite path; its
    `replay_current_runs` names the archived current side.
    """

    format_version: int
    loop_id: str
    memo: str
    suite_path: Path
    baseline_path: Path
    metric_rules: list
    suite_sha256: str = None
    mode: str = "execute"
    replay_current_runs: list = None


def file_sha256(path):
    """The SHA-256 hex digest of a file's bytes."""
    digest = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


# --- Loading and validation --------------------------------------------


def load_loop(path):
    """Read a loop directive YAML file into a dict."""
    try:
        text = Path(path).read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as e:
        raise LoopError(f"cannot read loop directive {path}: {e}")
    return _parse_loop_yaml(text, str(path))


def _parse_loop_yaml(text, where):
    import yaml

    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as e:
        raise LoopError(f"{where}: invalid YAML: {e}")
    if not isinstance(data, dict):
        raise LoopError(f"{where}: the loop directive must be a "
                        f"mapping, got {type(data).__name__}")
    return data


def _default_loop_id(memo):
    """Name a loop the way suites are named: an issue-derived
    prefix when the memo references one, else a plain name, plus
    the date."""
    prefix = "loop"
    if isinstance(memo, str):
        import re

        m = re.search(r"#(\d+)", memo)
        if m:
            prefix = f"i{m.group(1)}"
    date = datetime.now().strftime("%Y%m%d")
    if prefix == "loop":
        return f"loop-{date}"
    return f"{prefix}-loop-{date}"


def _validate_metric_rules(raw_rules):
    if raw_rules is None:
        return []
    if not isinstance(raw_rules, list):
        raise LoopError("regression.metric_rules: a list of rules "
                        "is required")
    rules = []
    for i, rule in enumerate(raw_rules):
        where = f"regression.metric_rules[{i}]"
        if not isinstance(rule, dict):
            raise LoopError(f"{where}: a mapping is required")
        kind = rule.get("kind")
        metric = rule.get("metric")
        direction = rule.get("direction")
        max_regression = rule.get("max_regression")
        if not isinstance(kind, str) or not kind:
            raise LoopError(f"{where}.kind: a non-empty string is "
                            f"required")
        if not isinstance(metric, str) or not metric:
            raise LoopError(f"{where}.metric: a non-empty string "
                            f"is required")
        if direction not in DIRECTIONS:
            raise LoopError(f"{where}.direction: one of "
                            f"{DIRECTIONS}; got {direction!r}")
        if (isinstance(max_regression, bool)
                or not isinstance(max_regression, (int, float))
                or max_regression < 0):
            raise LoopError(f"{where}.max_regression: a "
                            f"non-negative number is required; "
                            f"got {max_regression!r}")
        rules.append({"kind": kind, "metric": metric,
                      "direction": direction,
                      "max_regression": max_regression})
    return rules


def validate_loop(raw, base_dir="."):
    """Validate a raw loop directive; return a Loop.

    Relative `suite` / `baseline` paths resolve against
    `base_dir` (the loop directive's directory)."""
    if not isinstance(raw, dict):
        raise LoopError("the loop directive must be a mapping")
    version = raw.get("format_version")
    if version not in KNOWN_FORMAT_VERSIONS:
        raise LoopError(f"format_version: {version!r} is not a "
                        f"known loop directive version "
                        f"{KNOWN_FORMAT_VERSIONS}")
    base = Path(base_dir)
    if version == 1 and ("mode" in raw or "replay" in raw):
        raise LoopError("mode/replay: format_version 2 is "
                        "required; version 1 is an executed round")
    mode = raw.get("mode", "execute")
    if mode not in MODES:
        raise LoopError(f"mode: one of {MODES}; got {mode!r}")
    replay = raw.get("replay")
    suite = raw.get("suite")
    suite_sha256 = raw.get("suite_sha256")
    suite_path = None
    replay_current_runs = None
    if mode == "replay":
        if suite is not None or suite_sha256 is not None:
            raise LoopError("replay: suite and suite_sha256 must "
                            "be absent; a replay executes nothing")
        if not isinstance(replay, dict):
            raise LoopError("replay: a mapping holding "
                            "current_runs is required")
        current_runs = replay.get("current_runs")
        if not isinstance(current_runs, list) or not current_runs \
                or not all(isinstance(r, str) and r
                           for r in current_runs):
            raise LoopError("replay.current_runs: a non-empty "
                            "list of run_id strings is required")
        # Each ID must be a single archive path component.
        for run_id in current_runs:
            validate_run_id(run_id, LoopError)
        if len(set(current_runs)) != len(current_runs):
            raise LoopError("replay.current_runs: run_id values "
                            "must not repeat")
        replay_current_runs = list(current_runs)
    else:
        if replay is not None:
            raise LoopError("replay: only mode replay may carry "
                            "a replay block")
        if not isinstance(suite, str) or not suite:
            raise LoopError("suite: the suite directive path (a "
                            "string) is required")
        if suite_sha256 is not None:
            if not isinstance(suite_sha256, str) \
                    or not _SHA256_RE.fullmatch(
                        suite_sha256.strip()):
                raise LoopError(
                    "suite_sha256: a SHA-256 hex digest "
                    "(64 hexadecimal characters) is required; "
                    f"got {suite_sha256!r}")
            suite_sha256 = suite_sha256.strip().lower()
        suite_path = base / suite
    baseline = raw.get("baseline")
    if not isinstance(baseline, str) or not baseline:
        raise LoopError("baseline: the baseline definition path "
                        "(a string) is required")
    regression = raw.get("regression") or {}
    if not isinstance(regression, dict):
        raise LoopError("regression: a mapping is required")
    rules = _validate_metric_rules(regression.get("metric_rules"))
    memo = raw.get("memo")
    loop_id = raw.get("loop_id")
    if loop_id is None:
        loop_id = _default_loop_id(memo)
    elif not isinstance(loop_id, str) or not loop_id:
        raise LoopError("loop_id: a non-empty string is required")
    return Loop(format_version=version, loop_id=loop_id,
                memo=memo, suite_path=suite_path,
                baseline_path=base / baseline, metric_rules=rules,
                suite_sha256=suite_sha256, mode=mode,
                replay_current_runs=replay_current_runs)


# --- Reading result summaries -------------------------------------------


def _entry_view(entry):
    """Normalize one canonical summary entry for comparison, or
    return None when the entry lacks the fields the contract
    needs. Values are copied, never recomputed."""
    try:
        run = entry["run"]
        view = {
            "run_id": run["run_id"],
            "scenario": run["scenario"]["name"],
            "subject": run["subject"]["git_sha"],
            "started_at": run.get("started_at"),
            "kind": entry["evaluation"]["kind"],
            "status": entry["verdict"]["status"],
            "metrics": entry.get("metrics") or {},
        }
    except (KeyError, TypeError):
        return None
    # Scenario and kind key the comparison cells; they must be
    # strings to be hashed and ordered there.
    if not isinstance(view["scenario"], str) \
            or not isinstance(view["kind"], str):
        return None
    return view


def _run_attempt(run_dir):
    """The run's retry ordinal, from its manifest's retry
    lineage.

    Mirrors retry_policy's reading of run_manifest.json: a run
    produced by a retry records a ``retry`` block holding its
    attempt ordinal, and an original run records no block.
    Uses retry lineage only when the manifest's run_id exactly
    matches the directory name. Returns the recorded ordinal
    for a retry run, or 1 if its attempt is invalid. Returns 0
    for an original run or a missing, unreadable, or nonmatching
    manifest. The attempt is report provenance only."""
    run_dir = Path(run_dir)
    try:
        data = json.loads(
            (run_dir / MANIFEST_NAME).read_text(
                encoding="utf-8"))
    except (OSError, ValueError):
        return 0
    if not isinstance(data, dict) or data.get("run_id") != run_dir.name:
        return 0
    block = data.get("retry")
    if not isinstance(block, dict) or not block.get("of_run_id"):
        return 0
    attempt = block.get("attempt")
    if isinstance(attempt, bool) or not isinstance(attempt, int) \
            or attempt < 1:
        return 1
    return attempt


def load_run_entries(run_ids, archive_root):
    """Read the canonical entries of the named archived runs.

    Returns (entries, problems): entries are normalized views of
    canonical entries whose run ID matches the requested ID.
    Problems include skipped entries and runs with no usable entries.
    A problem never aborts the round by itself; the caller
    decides what an empty side means. Each view also carries
    the run's retry attempt ordinal (see _run_attempt)."""
    entries = []
    problems = []
    for run_id in run_ids:
        try:
            validate_run_id(run_id, LoopError)
        except LoopError:
            problems.append({"run_id": run_id,
                             "problem": "invalid_run_id"})
            continue
        path = Path(archive_root) / run_id / SUMMARY_NAME
        if not path.is_file():
            problems.append({"run_id": run_id,
                             "problem": "missing_summary"})
            continue
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as e:
            problems.append({"run_id": run_id,
                             "problem": "unreadable_summary",
                             "detail": str(e)})
            continue
        if not isinstance(data, dict) \
                or data.get("format") != SUMMARY_FORMAT:
            problems.append({"run_id": run_id,
                             "problem": "unexpected_format"})
            continue
        run_entries = data.get("entries")
        if run_entries is None:
            run_entries = []
        elif not isinstance(run_entries, list):
            # As with malformed_elements, report the container error once.
            problems.append({"run_id": run_id,
                             "problem": "malformed_entries"})
            continue
        attempt = _run_attempt(Path(archive_root) / run_id)
        found = 0
        for entry in run_entries:
            if not isinstance(entry, dict) \
                    or entry.get("canonical") is not True:
                continue
            view = _entry_view(entry)
            if view is None:
                problems.append({"run_id": run_id,
                                 "problem": "malformed_entry"})
                continue
            if view["run_id"] != run_id:
                problems.append({"run_id": run_id,
                                 "problem": "run_id_mismatch"})
                continue
            view["attempt"] = attempt
            entries.append(view)
            found += 1
        if found == 0:
            problems.append({"run_id": run_id,
                             "problem": "no_canonical_entries"})
    return entries, problems


def load_baseline(path, archive_root):
    """Load a baseline definition and its entries.

    Returns {"manifest": ..., "runs": [...], "entries": [...],
    "problems": [...]}. A malformed definition file is a
    LoopError; a listed run without a readable summary is a
    recorded problem, not an error."""
    try:
        text = Path(path).read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as e:
        raise LoopError(f"cannot read baseline definition "
                        f"{path}: {e}")
    try:
        data = json.loads(text)
    except json.JSONDecodeError as e:
        raise LoopError(f"baseline definition {path}: invalid "
                        f"JSON: {e}")
    if not isinstance(data, dict) \
            or data.get("format") != BASELINE_FORMAT \
            or data.get("version") != BASELINE_VERSION:
        raise LoopError(f"baseline definition {path}: expected "
                        f"format {BASELINE_FORMAT!r} version "
                        f"{BASELINE_VERSION}")
    runs = data.get("runs")
    if not isinstance(runs, list) or not runs \
            or not all(isinstance(r, str) and r for r in runs):
        raise LoopError(f"baseline definition {path}: runs must "
                        f"be a non-empty list of run_id strings")
    # Check every ID before any run is read.
    for run_id in runs:
        validate_run_id(run_id, LoopError)
    entries, problems = load_run_entries(runs, archive_root)
    return {"manifest": data, "runs": list(runs),
            "entries": entries, "problems": problems}


# --- Comparison (the contract seam) --------------------------------------


def _representative(views):
    """The latest-started view of a group represents its side;
    the rest are superseded."""
    ordered = sorted(views,
                     key=lambda v: (v.get("started_at") or "",
                                    v["run_id"]))
    return ordered[-1], ordered[:-1]


def compare_entry_sets(baseline_entries, current_entries):
    """Pair two sides' canonical entries into cells.

    Returns (cells, superseded): cells are keyed by (scenario,
    kind), each holding the baseline and current representatives
    ({"run_id", "subject", "attempt", "status", "metrics"}) or
    None for a side that has no such cell; superseded lists the views that
    lost the representative choice, per side. This is the
    minimal pairing the regression detection consumes; the
    presentation tables over the same contract are Issue #291's
    layer."""
    def group(entries):
        grouped = {}
        for view in entries:
            grouped.setdefault((view["scenario"], view["kind"]),
                               []).append(view)
        return grouped

    baseline_groups = group(baseline_entries)
    current_groups = group(current_entries)
    cells = []
    superseded = {"baseline": [], "current": []}
    for key in sorted(set(baseline_groups) | set(current_groups)):
        cell = {"scenario": key[0], "kind": key[1],
                "baseline": None, "current": None}
        for side, groups in (("baseline", baseline_groups),
                             ("current", current_groups)):
            if key in groups:
                rep, rest = _representative(groups[key])
                cell[side] = {"run_id": rep["run_id"],
                              "subject": rep["subject"],
                              "attempt": rep.get("attempt", 0),
                              "status": rep["status"],
                              "metrics": rep["metrics"]}
                superseded[side].extend(
                    {"run_id": v["run_id"], "scenario": key[0],
                     "kind": key[1]} for v in rest)
        cells.append(cell)
    return cells, superseded


# --- Regression detection -------------------------------------------------


def _metric_value(metrics, dotted):
    """Look a dotted name up in a metrics mapping; return the
    number found, or None when absent or not numeric."""
    node = metrics
    for part in dotted.split("."):
        if not isinstance(node, dict) or part not in node:
            return None
        node = node[part]
    if isinstance(node, bool) or not isinstance(node, (int, float)):
        return None
    return node


def _finding_provenance(cell, index):
    """The provenance a finding carries: a JSON Pointer to its
    cell in the report's comparison, and each present side's
    subject and retry attempt."""
    provenance = {"cell_ref": f"/comparison/cells/{index}"}
    for side in ("baseline", "current"):
        view = cell[side]
        if view is not None:
            provenance[f"{side}_subject"] = view["subject"]
            provenance[f"{side}_attempt"] = view.get("attempt", 0)
    return provenance


def detect_regressions(cells, metric_rules):
    """Apply the loop's yardstick to the paired cells.

    Returns (findings, notes). The yardstick is the loop's own,
    separate from the registered pass criteria: findings never
    rewrite a recorded verdict. Every finding carries the
    provenance of _finding_provenance."""
    findings = []
    notes = []
    rules_by_kind = {}
    for rule in metric_rules:
        rules_by_kind.setdefault(rule["kind"], []).append(rule)
    for index, cell in enumerate(cells):
        base = {"scenario": cell["scenario"], "kind": cell["kind"]}
        baseline = cell["baseline"]
        current = cell["current"]
        if baseline is None:
            notes.append({**base, "type": "new_entry",
                          "current_status": current["status"]})
            continue
        provenance = _finding_provenance(cell, index)
        if current is None:
            findings.append({**base, **provenance,
                             "type": "missing_entry",
                             "baseline_status": baseline["status"],
                             "baseline_run_id": baseline["run_id"]})
            continue
        if baseline["status"] == "pass" \
                and current["status"] != "pass":
            findings.append({**base, **provenance,
                             "type": "status_regression",
                             "from_status": baseline["status"],
                             "to_status": current["status"],
                             "baseline_run_id": baseline["run_id"],
                             "current_run_id": current["run_id"]})
        elif baseline["status"] != "pass" \
                and current["status"] == "pass":
            notes.append({**base, "type": "improvement",
                          "from_status": baseline["status"],
                          "to_status": current["status"]})
        for rule in rules_by_kind.get(cell["kind"], []):
            before = _metric_value(baseline["metrics"],
                                   rule["metric"])
            after = _metric_value(current["metrics"],
                                  rule["metric"])
            if before is None or after is None:
                continue
            delta = after - before
            worsened = delta < 0 \
                if rule["direction"] == "higher_is_better" \
                else delta > 0
            if worsened and abs(delta) > rule["max_regression"]:
                findings.append({
                    **base, **provenance,
                    "type": "metric_regression",
                    "metric": rule["metric"],
                    "direction": rule["direction"],
                    "baseline_value": before,
                    "current_value": after,
                    "delta": delta,
                    "max_regression": rule["max_regression"],
                    "baseline_run_id": baseline["run_id"],
                    "current_run_id": current["run_id"]})
    return findings, notes


def _input_ref(role, path, run_id=None):
    """One replay input's provenance: its path and SHA-256.

    A missing file keeps its path with a null hash; the reading
    problems in the report say what its absence meant."""
    path = Path(path)
    ref = {"role": role}
    if run_id is not None:
        ref["run_id"] = run_id
    ref["path"] = str(path)
    ref["sha256"] = file_sha256(path) if path.is_file() else None
    return ref


def _replay_inputs(loop, baseline, current_ids, archive_root,
                   directive_path=None):
    """The files a replay read, in reading order."""
    inputs = []
    if directive_path is not None:
        inputs.append(_input_ref("loop_directive", directive_path))
    inputs.append(_input_ref("baseline_definition",
                             loop.baseline_path))
    for role, run_ids in (("baseline", baseline["runs"]),
                          ("current", current_ids)):
        for run_id in run_ids:
            run_dir = Path(archive_root) / run_id
            inputs.append(_input_ref(f"{role}_summary",
                                     run_dir / SUMMARY_NAME,
                                     run_id=run_id))
            inputs.append(_input_ref(f"{role}_manifest",
                                     run_dir / MANIFEST_NAME,
                                     run_id=run_id))
    return inputs


# --- The round -------------------------------------------------------------


def _default_suite_runner(raw_suite, components, base_dir,
                          max_retries, expected_minutes,
                          archive_root):
    return run_suite.run_suite(
        raw_suite, components, base_dir=base_dir,
        max_retries=max_retries, expected_minutes=expected_minutes,
        archive_root=archive_root)


def _current_run_ids(suite_report):
    """Final run IDs and suite report problems, in suite order.

    An absent or None `elements` is empty; any other non-list,
    non-tuple value is recorded as one problem."""
    if not isinstance(suite_report, dict):
        return [], [{"run_id": None, "problem": "malformed_suite_report"}]
    run_ids = []
    problems = []
    elements = suite_report.get("elements")
    if elements is None:
        elements = []
    elif not isinstance(elements, (list, tuple)):
        return run_ids, [{"run_id": None,
                          "problem": "malformed_elements"}]
    for element in elements:
        if not isinstance(element, dict):
            problems.append({"run_id": None,
                                 "problem": "malformed_element"})
            continue
        run_id = element.get("final_run_id")
        if run_id is not None and run_id not in run_ids:
            run_ids.append(run_id)
    return run_ids, problems


def run_loop(raw_loop, components, base_dir=".",
             max_retries=None,
             expected_minutes=rs.DEFAULT_EXPECTED_MINUTES,
             archive_root=None, suite_runner=None, log=None,
             directive_path=None):
    """Run one round, or one replay; return (exit_code, report).

    `suite_runner` is the connection point the unit tests
    substitute; it defaults to run_suite.run_suite over the
    suite directive the loop directive names. A replay never
    calls it: the current side comes from the archived runs the
    directive names."""
    log = log or (lambda line: print(line, file=sys.stderr))
    suite_runner = suite_runner or _default_suite_runner
    if archive_root is None:
        archive_root = getattr(components, "archive_root",
                               rs.DEFAULT_ARCHIVE_ROOT)
    report = {"tool": "tools.sim_eval.run_loop",
              "report_format_version": REPORT_FORMAT_VERSION,
              "started_at": rs.now_iso(), "result": None}
    try:
        loop = validate_loop(raw_loop, base_dir=base_dir)
    except LoopError as e:
        report["result"] = "invalid"
        report["detail"] = str(e)
        report["finished_at"] = rs.now_iso()
        return EXIT_INVALID, report
    report["loop_id"] = loop.loop_id
    report["loop_format_version"] = loop.format_version
    if loop.memo is not None:
        report["memo"] = loop.memo
    if loop.mode == "execute":
        report["max_retries"] = max_retries

    try:
        baseline = load_baseline(loop.baseline_path, archive_root)
    except LoopError as e:
        report["result"] = "invalid"
        report["detail"] = str(e)
        report["finished_at"] = rs.now_iso()
        return EXIT_INVALID, report
    report["baseline"] = {
        "definition": str(loop.baseline_path),
        "runs": baseline["runs"],
        "problems": baseline["problems"]}
    if not baseline["entries"]:
        report["result"] = "invalid"
        report["detail"] = ("the baseline holds no canonical "
                            "entries; comparison is impossible")
        report["finished_at"] = rs.now_iso()
        return EXIT_INVALID, report

    aborted = False
    element_problems = []
    if loop.mode == "replay":
        report["mode"] = "replay"
        current_ids = list(loop.replay_current_runs)
        report["replay"] = {
            "executed": False,
            "description": ("read-only retrospective comparison "
                            "of archived records; no suite was "
                            "executed"),
            "current_runs": current_ids,
            "inputs": _replay_inputs(
                loop, baseline, current_ids, archive_root,
                directive_path=directive_path)}
    else:
        suite_info = {"directive": str(loop.suite_path)}
        actual_sha256 = None
        try:
            actual_sha256 = file_sha256(loop.suite_path)
        except OSError as e:
            if loop.suite_sha256 is not None:
                report["suite"] = suite_info
                report["result"] = "invalid"
                report["detail"] = (f"suite directive: cannot read "
                                    f"{loop.suite_path} to verify "
                                    f"suite_sha256: {e}")
                report["finished_at"] = rs.now_iso()
                return EXIT_INVALID, report
        if actual_sha256 is not None:
            sha256_block = {"actual": actual_sha256}
            if loop.suite_sha256 is not None:
                sha256_block["declared"] = loop.suite_sha256
            suite_info["sha256"] = sha256_block
        if loop.suite_sha256 is not None \
                and actual_sha256 != loop.suite_sha256:
            report["suite"] = suite_info
            report["result"] = "invalid"
            report["detail"] = (
                f"suite_sha256 mismatch: the loop directive "
                f"declares {loop.suite_sha256} but the suite "
                f"directive file hashes to {actual_sha256}; "
                f"the suite was not run")
            report["finished_at"] = rs.now_iso()
            return EXIT_INVALID, report
        try:
            raw_suite = run_suite.load_suite(loop.suite_path)
        except run_suite.SuiteError as e:
            report["suite"] = suite_info
            report["result"] = "invalid"
            report["detail"] = f"suite directive: {e}"
            report["finished_at"] = rs.now_iso()
            return EXIT_INVALID, report
        suite_outcome = suite_runner(
            raw_suite, components, str(loop.suite_path.parent),
            max_retries, expected_minutes, archive_root)
        suite_exit = None
        if isinstance(suite_outcome, (list, tuple)) and len(suite_outcome) == 2:
            suite_exit = suite_outcome[0]
        if (type(suite_exit) is not int
                or suite_exit not in (
                    run_suite.EXIT_OK, run_suite.EXIT_REFUSED,
                    run_suite.EXIT_INVALID, run_suite.EXIT_INFRA_ABORT,
                    run_suite.EXIT_ELEMENT_FAILED)):
            report["suite"] = suite_info
            report["result"] = "invalid"
            report["detail"] = "the suite runner returned an invalid outcome"
            report["finished_at"] = rs.now_iso()
            return EXIT_INVALID, report
        suite_report = suite_outcome[1]
        suite_info["exit_code"] = suite_exit
        suite_info["report"] = suite_report
        report["suite"] = suite_info
        if suite_exit == run_suite.EXIT_INVALID:
            report["result"] = "invalid"
            report["detail"] = ("the suite directive was refused by "
                                "the suite runner")
            report["finished_at"] = rs.now_iso()
            return EXIT_INVALID, report
        aborted = suite_exit in (run_suite.EXIT_REFUSED,
                                 run_suite.EXIT_INFRA_ABORT)

        current_ids, element_problems = _current_run_ids(suite_report)
    current_entries, current_problems = load_run_entries(
        current_ids, archive_root)
    # Malformed elements first (suite order), then loading problems.
    report["current"] = {"runs": current_ids,
                         "problems": element_problems + current_problems}
    cells, superseded = compare_entry_sets(baseline["entries"],
                                           current_entries)
    findings, notes = detect_regressions(cells, loop.metric_rules)
    report["comparison"] = {"cells": cells,
                            "superseded": superseded}
    report["findings"] = findings
    report["notes"] = notes
    report["finished_at"] = rs.now_iso()
    log(f"run_loop: loop_id={loop.loop_id} "
        f"result_cells={len(cells)} findings={len(findings)}")
    if aborted:
        report["result"] = "aborted"
        return EXIT_ABORTED, report
    if findings:
        report["result"] = "regressions"
        return EXIT_REGRESSIONS, report
    report["result"] = "no_regressions"
    return EXIT_OK, report


# --- Human-readable summary -------------------------------------------------


def render_summary(report):
    """Render a loop report as a Markdown summary."""
    lines = [f"# ループ報告: {report.get('loop_id', '(invalid)')}",
             ""]
    lines.append(f"- 結果: {report.get('result')}")
    if report.get("detail"):
        lines.append(f"- 詳細: {report['detail']}")
    if report.get("mode") == "replay":
        lines.append("- 実行形態: replay（保管済み記録の"
                     "読み取り専用比較。スイートは実行して"
                     "いない）")
    suite = report.get("suite") or {}
    inner = suite.get("report")
    if isinstance(inner, dict) and inner.get("suite_id"):
        lines.append(f"- スイート: {inner['suite_id']}"
                     f"（終了コード {suite.get('exit_code')}）")
    baseline = report.get("baseline") or {}
    if baseline.get("runs"):
        lines.append("- ベースライン: "
                     + ", ".join(baseline["runs"]))
    current = report.get("current") or {}
    if current.get("runs"):
        # A substituted suite runner can leave non-string IDs here;
        # they are reported as problems, not transcribed.
        lines.append("- 今回の run: " + ", ".join(
            r if isinstance(r, str) else "（非文字列の run ID）"
            for r in current["runs"]))
    lines.append("")
    findings = report.get("findings") or []
    lines.append(f"## 退行（findings）: {len(findings)} 件")
    lines.append("")
    if findings:
        lines.append("| 種別 | シナリオ | 評価 | 内容 |")
        lines.append("|---|---|---|---|")
        for f in findings:
            if f["type"] == "status_regression":
                detail = f"{f['from_status']} → {f['to_status']}"
            elif f["type"] == "metric_regression":
                detail = (f"{f['metric']}: {f['baseline_value']} "
                          f"→ {f['current_value']}"
                          f"（悪化 {abs(f['delta'])}、"
                          f"許容 {f['max_regression']}）")
            else:
                detail = (f"ベースラインの "
                          f"{f['baseline_status']} が今回無い")
            lines.append(f"| {f['type']} | {f['scenario']} | "
                         f"{f['kind']} | {detail} |")
    else:
        lines.append("退行は検出されませんでした。")
    lines.append("")
    cells = (report.get("comparison") or {}).get("cells") or []
    if cells:
        lines.append("## セルごとの status")
        lines.append("")
        lines.append("| シナリオ | 評価 | ベースライン | 今回 |")
        lines.append("|---|---|---|---|")
        for cell in cells:
            before = cell["baseline"]["status"] \
                if cell["baseline"] else "（なし）"
            after = cell["current"]["status"] \
                if cell["current"] else "（なし）"
            lines.append(f"| {cell['scenario']} | {cell['kind']} "
                         f"| {before} | {after} |")
        lines.append("")
    notes = report.get("notes") or []
    if notes:
        lines.append(f"## 参考情報: {len(notes)} 件")
        lines.append("")
        for n in notes:
            lines.append(f"- {n['type']}: {n['scenario']} / "
                         f"{n['kind']}")
        lines.append("")
    return "\n".join(lines) + "\n"


# --- CLI ------------------------------------------------------------------


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Run one round of the evaluation loop: a "
                    "suite, a baseline comparison and regression "
                    "detection (Issue #301).")
    parser.add_argument("loop",
                        help="loop directive YAML (format_version 1 or 2)")
    parser.add_argument("--max-retries", type=int, default=None,
                        help="retry limit per suite element, as "
                             "fixed by the F-4 pre-registration; "
                             "without it, no element is retried")
    parser.add_argument("--container", default=rs.DEFAULT_CONTAINER,
                        help=f"container name (default "
                             f"{rs.DEFAULT_CONTAINER})")
    parser.add_argument("--target-repo", default=None,
                        help="host checkout of diff-drive-robot "
                             "(default: the checkout this tool is in)")
    parser.add_argument("--player-repo",
                        default=rs.DEFAULT_PLAYER_REPO,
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
                        help="write the loop report JSON to this "
                             "path")
    parser.add_argument("--summary", default=None,
                        help="write the Markdown summary to this "
                             "path")
    parser.add_argument("--json", action="store_true",
                        help="print the report JSON to stdout "
                             "instead of the Markdown summary")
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
        raw = load_loop(args.loop)
    except LoopError as e:
        report = {"tool": "tools.sim_eval.run_loop",
                  "report_format_version": REPORT_FORMAT_VERSION,
                  "result": "invalid", "detail": str(e)}
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return EXIT_INVALID
    exit_code, report = run_loop(
        raw, components, base_dir=str(Path(args.loop).parent),
        max_retries=args.max_retries,
        expected_minutes=args.expected_minutes,
        directive_path=Path(args.loop))
    if args.report:
        Path(args.report).write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8")
    summary = render_summary(report)
    if args.summary:
        Path(args.summary).write_text(summary, encoding="utf-8")
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(summary, end="")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
