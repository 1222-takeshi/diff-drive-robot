"""Suite aggregation table and version-comparison table (Issue #291).

Stage-3 design 1 (docs/psim-lsim-stage3-design.md): once a suite
has run, its runs' result summaries (the result summary format
version 1, robots-unity-sim ``docs/sim2real/result_summary_format.md``)
are gathered into two tables owned by the 2-wheel side:

- the aggregation table: a run x evaluation-kind matrix of
  statuses, plus the counts (runs counted, passes, ...) taken
  over the canonical entries only, following the canonical-file
  rules of the format's section 7. Non-canonical entries stay
  visible in the table but are never counted; a run/kind whose
  canonical file cannot be determined is not counted either.
- the version-comparison table: for one scenario and kind, the
  counted entries grouped by the subject version
  (``run.subject.git_sha``, the session's target.commit), with
  the status and the main metrics side by side. The table only
  juxtaposes recorded values; it never judges which version is
  better.

Neither table judges anything: statuses and metrics are copies
of what the judgement tools recorded, exactly as the converter
(``convert_result_summary.py``) mapped them into the summary.
Cross-track aggregation stays with the base side (S0 agreement);
this tool's reach is the 2-wheel side's own tables.

Inputs are run directories (their ``result_summary.json`` is
read; a directory without one is converted in memory with the
converter, without writing anything), summary files themselves,
and suite reports written by ``run_suite.py --report`` (each
element's final run is taken from the archive root). A run given
more than once is aggregated once.

The canonical flag is the converter's: it implements section 7
(manifest ``phase_results`` first, then the fixed name, then the
name established by past runs). A summary entry without the flag
(an older summary) has its canonical file re-derived here from
the run's manifest and the group's source files, with the same
rules; when that is impossible the entry is not counted.

Usage:

    python3 -m tools.sim_eval.aggregate_suite RUN_DIR... \
        [--suite-report suite-report.json] \
        [--archive-root ~/workspace/ddr-wt] \
        [--out tables.json] [--markdown]

Exit code 0 on success, 2 on usage / input errors.
"""

import argparse
import json
import sys
from pathlib import Path

from tools.sim_eval import convert_result_summary as crs
from tools.sim_eval import run_session as rs
from tools.sim_eval.run_id import validate_run_id

FORMAT_NAME = "result-summary"
FORMAT_VERSION = 1
SUMMARY_NAME = "result_summary.json"
STATUSES = ("pass", "fail", "invalid", "unjudged", "error")
# Display order for the kinds the 2-wheel side produces today;
# any other kind follows in name order.
KIND_ORDER = ("arrival", "mapping", "odometry")


class AggregateError(ValueError):
    """An input cannot be read as a version 1 result summary."""


# --- Loading ------------------------------------------------------------


def _check_summary(data, where):
    if not isinstance(data, dict) \
            or data.get("format") != FORMAT_NAME \
            or data.get("version") != FORMAT_VERSION \
            or not isinstance(data.get("entries"), list):
        raise AggregateError(
            f"{where}: not a result summary (format "
            f"{FORMAT_NAME!r}, version {FORMAT_VERSION})")
    return data


def load_summary_file(path):
    """Load and validate one result summary JSON file."""
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except OSError as e:
        raise AggregateError(f"cannot read summary {path}: {e}")
    except ValueError as e:
        raise AggregateError(f"{path}: invalid JSON: {e}")
    return _check_summary(data, str(path))


def summary_for_run_dir(run_dir):
    """The summary document of one run directory.

    Reads RUN_DIR/result_summary.json when present; otherwise
    builds the entries in memory with the converter (the records
    on disk are not modified).
    """
    run_dir = Path(run_dir)
    if not run_dir.is_dir():
        raise AggregateError(f"not a run directory: {run_dir}")
    summary_path = run_dir / SUMMARY_NAME
    if summary_path.is_file():
        return load_summary_file(summary_path)
    return crs.build_summary([str(run_dir)])


def entries_from_suite_report(path, archive_root):
    """Entries of a suite report's runs (each element's final run).

    The suite report (run_suite.py) records, per element, the
    final run a reader follows; retries along the way are the
    element's history, not separate rows of the table.
    """
    try:
        report = json.loads(Path(path).read_text(encoding="utf-8"))
    except OSError as e:
        raise AggregateError(f"cannot read suite report {path}: {e}")
    except ValueError as e:
        raise AggregateError(f"{path}: invalid JSON: {e}")
    if not isinstance(report, dict) \
            or not isinstance(report.get("elements"), list):
        raise AggregateError(f"{path}: not a suite report "
                             "(no elements list)")
    entries = []
    for element in report["elements"]:
        if not isinstance(element, dict):
            continue
        run_id = element.get("final_run_id")
        if run_id is None or run_id == "":
            continue
        # A report's final run ID must be a single archive path component.
        validate_run_id(run_id, AggregateError)
        run_dir = Path(archive_root) / run_id
        if not run_dir.is_dir():
            raise AggregateError(
                f"{path}: run {run_id} of the suite is not under "
                f"the archive root {archive_root}")
        entries.extend(summary_for_run_dir(run_dir)["entries"])
    return entries


def collect_entries(inputs, suite_reports, archive_root):
    """All summary entries from the given inputs, runs deduplicated.

    `inputs` mixes run directories and summary files. A run is
    identified by (run_id, path); the same run supplied twice is
    aggregated once.
    """
    entries = []
    for item in inputs:
        item = Path(item)
        if item.is_dir():
            entries.extend(summary_for_run_dir(item)["entries"])
        elif item.is_file():
            entries.extend(load_summary_file(item)["entries"])
        else:
            raise AggregateError(f"no such input: {item}")
    for report in suite_reports:
        entries.extend(entries_from_suite_report(report, archive_root))
    seen = set()
    unique = []
    for entry in entries:
        run = entry.get("run") or {}
        key = (run.get("run_id"), run.get("path"),
               (entry.get("evaluation") or {}).get("kind"),
               (entry.get("verdict") or {}).get("source", {}).get("file"))
        if key in seen:
            continue
        seen.add(key)
        unique.append(entry)
    return unique


# --- Canonical resolution (format section 7) ------------------------------


def _canonical_flags(run_entries):
    """{(kind, source_file): counted} for one run's entries.

    The converter's ``canonical`` flag is authoritative. Entries
    without it (older summaries) are re-derived from the run's
    manifest and the group's source files with the converter's
    own rules; when no canonical file can be determined, nothing
    in the group is counted (format section 7).
    """
    flags = {}
    by_kind = {}
    for entry in run_entries:
        kind = (entry.get("evaluation") or {}).get("kind")
        source = (entry.get("verdict") or {}).get("source") or {}
        by_kind.setdefault(kind, []).append((source.get("file"), entry))
    manifest = None
    phase_index = None
    for kind, group in by_kind.items():
        chosen = None
        needs_derivation = any(
            entry.get("canonical") is None for _name, entry in group)
        if needs_derivation:
            run_block = group[0][1].get("run") or {}
            run_path = run_block.get("path")
            if run_path and Path(run_path).is_dir():
                if phase_index is None:
                    manifest = crs.load_manifest(run_path)
                    phase_index = crs.manifest_phase_index(manifest)
                chosen = crs.choose_canonical(
                    kind, [name for name, _entry in group
                           if name is not None], phase_index)
        for name, entry in group:
            if entry.get("canonical") is not None:
                flags[(kind, name)] = bool(entry["canonical"])
            else:
                flags[(kind, name)] = chosen is not None \
                    and name == chosen
    return flags


# --- Table building ---------------------------------------------------------


def flatten_metrics(metrics, prefix=""):
    """Scalar leaves of a metrics mapping, keyed by dotted name.

    Nested mappings (mapping's ``checks``, odometry's ``errors``,
    the per-target rates) are flattened one dotted level at a
    time; lists and empty mappings carry no scalar and are left
    out. The values are the tools' recorded values, unchanged.
    """
    flat = {}
    if not isinstance(metrics, dict):
        return flat
    for key, value in metrics.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            flat.update(flatten_metrics(value, prefix=f"{name}."))
        elif isinstance(value, (int, float, bool, str)):
            flat[name] = value
    return flat


def _kind_sort_key(kind):
    if kind in KIND_ORDER:
        return (0, KIND_ORDER.index(kind), "")
    return (1, 0, str(kind))


def build_tables(entries, generated_at=None):
    """Build the aggregation and comparison tables from entries."""
    generated_at = generated_at or rs.now_iso()
    runs_by_key = {}
    for entry in entries:
        run = entry.get("run") or {}
        key = (run.get("run_id"), run.get("path"))
        runs_by_key.setdefault(key, []).append(entry)

    run_rows = []
    counts_by_kind = {}
    comparison = {}
    for (run_id, _path), run_entries in sorted(
            runs_by_key.items(),
            key=lambda item: (str(item[0][0]), str(item[0][1]))):
        first = run_entries[0].get("run") or {}
        scenario = (first.get("scenario") or {}).get("name")
        git_sha = (first.get("subject") or {}).get("git_sha")
        flags = _canonical_flags(run_entries)
        kinds = {}
        for entry in run_entries:
            kind = (entry.get("evaluation") or {}).get("kind")
            source = (entry.get("verdict") or {}).get("source") or {}
            status = (entry.get("verdict") or {}).get("status")
            counted = flags.get((kind, source.get("file")), False)
            slot = kinds.setdefault(
                kind, {"status": None, "counted": False, "entries": []})
            slot["entries"].append({
                "status": status, "counted": counted,
                "source_file": source.get("file")})
            if counted:
                slot["status"] = status
                slot["counted"] = True
                counts = counts_by_kind.setdefault(
                    kind, {"runs": 0, **{s: 0 for s in STATUSES}})
                counts["runs"] += 1
                if status in STATUSES:
                    counts[status] += 1
                group = comparison.setdefault((scenario, kind), {})
                group.setdefault(git_sha, []).append({
                    "run_id": run_id, "status": status,
                    "metrics": flatten_metrics(entry.get("metrics"))})
        for kind in kinds:
            kinds[kind]["entries"].sort(
                key=lambda e: (not e["counted"], str(e["source_file"])))
        run_rows.append({
            "run_id": run_id, "scenario": scenario,
            "subject_git_sha": git_sha,
            "started_at": first.get("started_at"),
            "path": first.get("path"),
            "kinds": {kind: kinds[kind]
                      for kind in sorted(kinds, key=_kind_sort_key)}})

    total = {"runs": sum(1 for row in run_rows
                         if any(slot["counted"]
                                for slot in row["kinds"].values())),
             **{s: 0 for s in STATUSES}}
    for counts in counts_by_kind.values():
        for status in STATUSES:
            total[status] += counts[status]

    comparison_rows = []
    for (scenario, kind), versions in sorted(
            comparison.items(),
            key=lambda item: (str(item[0][0]), _kind_sort_key(item[0][1]))):
        version_rows = []
        for git_sha, runs in sorted(
                versions.items(), key=lambda item: str(item[0])):
            version_rows.append({
                "git_sha": git_sha,
                "runs": sorted(runs, key=lambda r: str(r["run_id"]))})
        comparison_rows.append({"scenario": scenario, "kind": kind,
                                "versions": version_rows})

    return {
        "tool": "tools.sim_eval.aggregate_suite",
        "generated_at": generated_at,
        "runs": run_rows,
        "counts": {
            "by_kind": {kind: counts_by_kind[kind]
                        for kind in sorted(counts_by_kind,
                                           key=_kind_sort_key)},
            "total": total},
        "comparison": comparison_rows,
    }


# --- Markdown rendering -----------------------------------------------------


def _cell_status(slot):
    if slot is None:
        return "—"
    if slot["counted"]:
        return str(slot["status"])
    parts = [str(e["status"]) for e in slot["entries"]]
    return ", ".join(parts) + " (not counted)"


def render_markdown(tables):
    """Render the tables document as Markdown tables."""
    lines = []
    kinds = [kind for kind in tables["counts"]["by_kind"]]
    for row in tables["runs"]:
        for kind in row["kinds"]:
            if kind not in kinds:
                kinds.append(kind)
    kinds.sort(key=_kind_sort_key)

    lines.append("## Suite aggregation")
    lines.append("")
    header = ["run_id", "scenario", "version"] + kinds
    lines.append("| " + " | ".join(header) + " |")
    lines.append("|" + "---|" * len(header))
    for row in tables["runs"]:
        sha = row["subject_git_sha"]
        cells = [str(row["run_id"]), str(row["scenario"] or "—"),
                 (sha[:8] if isinstance(sha, str) else "—")]
        cells += [_cell_status(row["kinds"].get(kind)) for kind in kinds]
        lines.append("| " + " | ".join(cells) + " |")
    lines.append("")
    lines.append("Counts (canonical entries only):")
    lines.append("")
    count_header = ["kind", "runs"] + list(STATUSES)
    lines.append("| " + " | ".join(count_header) + " |")
    lines.append("|" + "---|" * len(count_header))
    for kind, counts in tables["counts"]["by_kind"].items():
        lines.append("| " + " | ".join(
            [kind, str(counts["runs"])]
            + [str(counts[s]) for s in STATUSES]) + " |")
    total = tables["counts"]["total"]
    lines.append("| " + " | ".join(
        ["total", str(total["runs"])]
        + [str(total[s]) for s in STATUSES]) + " |")
    lines.append("")

    lines.append("## Version comparison")
    for group in tables["comparison"]:
        lines.append("")
        lines.append(f"### {group['scenario'] or '—'} / {group['kind']}")
        metric_keys = []
        for version in group["versions"]:
            for run in version["runs"]:
                for key in run["metrics"]:
                    if key not in metric_keys:
                        metric_keys.append(key)
        metric_keys.sort()
        header = ["version", "run_id", "status"] + metric_keys
        lines.append("")
        lines.append("| " + " | ".join(header) + " |")
        lines.append("|" + "---|" * len(header))
        for version in group["versions"]:
            sha = version["git_sha"]
            sha_cell = sha[:8] if isinstance(sha, str) else "—"
            for run in version["runs"]:
                cells = [sha_cell, str(run["run_id"]), str(run["status"])]
                for key in metric_keys:
                    value = run["metrics"].get(key)
                    cells.append("—" if value is None else str(value))
                lines.append("| " + " | ".join(cells) + " |")
    lines.append("")
    return "\n".join(lines)


# --- CLI --------------------------------------------------------------------


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Aggregate suite runs' result summaries into "
                    "the suite aggregation table and the version-"
                    "comparison table (stage-3 design 1, Issue "
                    "#291).")
    parser.add_argument("inputs", nargs="*",
                        help="run directories and/or result "
                             "summary JSON files")
    parser.add_argument("--suite-report", action="append", default=[],
                        help="a suite report JSON written by "
                             "run_suite.py --report; its elements' "
                             "final runs are taken from the "
                             "archive root (repeatable)")
    parser.add_argument("--archive-root",
                        default=str(rs.DEFAULT_ARCHIVE_ROOT),
                        help="run archive root for --suite-report "
                             f"(default {rs.DEFAULT_ARCHIVE_ROOT})")
    parser.add_argument("--out", default=None,
                        help="write the tables JSON to this path "
                             "(default: print to stdout)")
    parser.add_argument("--markdown", action="store_true",
                        help="print the tables as Markdown "
                             "instead of JSON")
    args = parser.parse_args(argv)
    if not args.inputs and not args.suite_report:
        parser.error("give at least one run directory / summary "
                     "file, or --suite-report")
    try:
        entries = collect_entries(args.inputs, args.suite_report,
                                  Path(args.archive_root).expanduser())
    except AggregateError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    tables = build_tables(entries)
    text = json.dumps(tables, ensure_ascii=False, indent=2) + "\n"
    if args.out:
        Path(args.out).write_text(text, encoding="utf-8")
        print(f"wrote {args.out} ({len(tables['runs'])} runs, "
              f"{len(tables['comparison'])} comparison groups)")
    if args.markdown:
        print(render_markdown(tables))
    elif not args.out:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
