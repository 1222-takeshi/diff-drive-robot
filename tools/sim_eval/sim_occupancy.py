"""Declare, inspect, update and release the sim container occupancy
record (Issue #263).

The shared container rus-ros-jazzy can run only one sim session at a
time, across tracks. Stage-2 design 5 (docs/psim-lsim-stage2-design.md)
starts exclusion with a light "declare and check" mechanism instead of
a queue: before starting a session, the runner (Issue #264) -- or an
operator about to run the run scripts by hand -- declares the occupancy
in a single file on the Mac host, and releases it when the session's
cleanup and archiving are done. This module is that mechanism.

The record lives at ~/workspace/ddr-wt/sim-occupancy.json on the Mac
host (override with --file). The host is where the runner and the
player run and where the container's Docker runs, so both tracks can
check the same file as a Mac-side step; container-side scripts never
read it -- the runner checks occupancy before starting anything inside
the container.

Format (version 1):

    {"format_version": 1,
     "holder": "diff-drive-robot runner",
     "scenario": "plain",
     "run_id": "i145-run-20261206",
     "started_at": "2026-12-06T13:00:00+09:00",
     "expected_end_at": "2026-12-06T13:40:00+09:00",
     "state": "occupied",
     "released_at": null,
     "note": null,
     "history": [<past records, oldest first>]}

holder / scenario / run_id / started_at / expected_end_at / state are
the skeleton agreed with the sim-base side (their F-1; the common part
of the format). released_at and note are 2-wheel-side additions:
released_at stamps the release, and note carries an operator remark
(for example why a release was forced). history keeps the released
records: releasing does not delete the record, it flips state to
"released" and stamps released_at; the next acquire moves that
released record into history before writing its own. Nothing is ever
overwritten silently -- a file that does not parse, or whose
format_version is unknown, is an error (exit code 2), never a fresh
start.

An occupancy whose expected_end_at has passed is a stale candidate,
not a free slot: it is never taken over automatically, because the
session may still be running. status reports the derived "stale"
flag; the holder is expected to extend expected_end_at with update
as soon as an overrun is foreseen, and a new session may only take
over after checking with the holder (release --note records that the
takeover was confirmed). How long an occupancy may last is a
measurement criterion, not a constant of this tool: no limit value
lives here (it is fixed by pre-registration before use, with the
sim-base side's F-4).

The format's canonical description is this docstring plus the README
section for this module; changes follow the same change-notification
operation as the execution instruction format (design, undecided
item (i)): the change is made in the design/format documents, and
the other side is notified so its F-1 record can follow.

Exit codes: 0 on success, 1 when the requested operation is refused
by the current occupancy state (already occupied, nothing to update
or release), 2 on usage or file errors. status prints the record
plus the derived "occupied" and "stale" flags as JSON.
"""

import argparse
import json
import os
import sys
from datetime import datetime, timedelta
from pathlib import Path

FORMAT_VERSION = 1
DEFAULT_FILE = Path.home() / "workspace" / "ddr-wt" / "sim-occupancy.json"
STATE_OCCUPIED = "occupied"
STATE_RELEASED = "released"


def now_iso():
    """Current wall-clock time, ISO 8601 with timezone."""
    return datetime.now().astimezone().isoformat(timespec="seconds")


def _parse_time(value, field):
    """Parse an ISO 8601 timestamp; naive values are read as local."""
    try:
        parsed = datetime.fromisoformat(value)
    except (TypeError, ValueError):
        raise ValueError(f"{field}: not an ISO 8601 timestamp: {value!r}")
    if parsed.tzinfo is None:
        parsed = parsed.astimezone()
    return parsed


def normalize_time(value, field):
    """Validate value as a timestamp; return it in canonical form."""
    return _parse_time(value, field).isoformat(timespec="seconds")


def expected_end_at(started_at, minutes):
    """started_at + minutes, in canonical form."""
    start = _parse_time(started_at, "started_at")
    return (start + timedelta(minutes=minutes)).isoformat(timespec="seconds")


def build_record(holder, scenario, run_id, started_at, expected_end):
    """A fresh occupied record (history is carried separately)."""
    return {
        "holder": holder,
        "scenario": scenario,
        "run_id": run_id,
        "started_at": started_at,
        "expected_end_at": expected_end,
        "state": STATE_OCCUPIED,
        "released_at": None,
        "note": None,
    }


def load_record(path):
    """The occupancy document at path (None when the file is absent).

    Raises ValueError when the file exists but is not a document of
    a known format version: an unreadable record must stop the
    caller, never read as "free".
    """
    path = Path(path)
    if not path.exists():
        return None
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a JSON object")
    if data.get("format_version") != FORMAT_VERSION:
        raise ValueError(
            f"{path}: unknown format_version "
            f"{data.get('format_version')!r} (expected {FORMAT_VERSION})")
    return data


def save_record(path, document):
    """Write the document atomically (same-directory replace)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(
        json.dumps(document, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8")
    os.replace(tmp, path)


def is_stale(document, at=None):
    """True when occupied and expected_end_at has passed by `at`."""
    if document is None or document.get("state") != STATE_OCCUPIED:
        return False
    at = _parse_time(at, "at") if at else datetime.now().astimezone()
    return _parse_time(document["expected_end_at"], "expected_end_at") < at


def acquire(path, holder, scenario, run_id, expected_end, started_at=None):
    """Declare occupancy; return the new document.

    Raises ValueError when an occupancy is already in force -- stale
    candidates included: they are never taken over automatically.
    A previously released record moves into history.
    """
    document = load_record(path)
    if document is not None and document.get("state") == STATE_OCCUPIED:
        raise OccupiedError(document)
    history = []
    if document is not None:
        history = document.get("history", [])
        history.append({k: v for k, v in document.items()
                        if k not in ("format_version", "history")})
    record = {"format_version": FORMAT_VERSION,
              **build_record(holder, scenario, run_id,
                             started_at or now_iso(), expected_end),
              "history": history}
    save_record(path, record)
    return record


class RefusedError(ValueError):
    """The operation is refused by the current occupancy state."""


def update_expected_end(path, expected_end):
    """Move expected_end_at of the current occupancy; return it."""
    document = load_record(path)
    if document is None or document.get("state") != STATE_OCCUPIED:
        raise RefusedError("no occupancy in force to update")
    document["expected_end_at"] = expected_end
    save_record(path, document)
    return document


def release(path, released_at=None, note=None, run_id=None):
    """Release the current occupancy; return the released document.

    The record stays in the file with state "released" (and moves
    into history at the next acquire). When run_id is given it must
    match the occupancy's run, so a caller cannot release another
    run's occupancy by mistake; note records why a release outside
    the normal flow was made (for example after confirming with the
    holder of a stale occupancy).
    """
    document = load_record(path)
    if document is None or document.get("state") != STATE_OCCUPIED:
        raise RefusedError("no occupancy in force to release")
    if run_id is not None and document.get("run_id") != run_id:
        raise RefusedError(
            f"run_id mismatch: occupancy is for "
            f"{document.get('run_id')!r}, not {run_id!r}")
    document["state"] = STATE_RELEASED
    document["released_at"] = released_at or now_iso()
    if note is not None:
        document["note"] = note
    save_record(path, document)
    return document


class OccupiedError(ValueError):
    """Raised by acquire when an occupancy is already in force."""

    def __init__(self, document):
        super().__init__("container already occupied")
        self.document = document


def describe(document):
    """The document plus the derived flags, for status output."""
    if document is None:
        return {"occupied": False, "stale": False, "record": None}
    shown = dict(document)
    return {
        "occupied": document.get("state") == STATE_OCCUPIED,
        "stale": is_stale(document),
        "record": shown,
    }


def _print_record(document):
    print(json.dumps(describe(document), indent=2, ensure_ascii=False))


def _resolve_expected_end(args, started_at):
    """--expected-end verbatim, or --expected-minutes from a start."""
    if args.expected_end:
        return normalize_time(args.expected_end, "expected_end_at")
    if args.expected_minutes is not None:
        return expected_end_at(started_at, args.expected_minutes)
    raise ValueError("one of --expected-end / --expected-minutes is required")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Declare, inspect, update and release the sim "
                    "container occupancy record.")
    parser.add_argument("--file", default=str(DEFAULT_FILE),
                        help=f"occupancy record file "
                             f"(default {DEFAULT_FILE})")
    sub = parser.add_subparsers(dest="operation", required=True)

    p_acquire = sub.add_parser(
        "acquire", help="declare occupancy (fails while occupied)")
    p_acquire.add_argument("--holder", required=True,
                           help="who occupies, e.g. 'diff-drive-robot "
                                "runner'")
    p_acquire.add_argument("--scenario", required=True,
                           help="scenario the session runs")
    p_acquire.add_argument("--run-id",
                           help="run being executed, if already known")
    p_acquire.add_argument("--expected-end",
                           help="expected end, ISO 8601 with timezone")
    p_acquire.add_argument("--expected-minutes", type=float,
                           help="expected duration in minutes from now")

    sub.add_parser("status", help="print the record and derived flags")

    p_update = sub.add_parser(
        "update", help="extend expected_end_at of the occupancy")
    p_update.add_argument("--expected-end",
                          help="new expected end, ISO 8601 with timezone")
    p_update.add_argument("--expected-minutes", type=float,
                          help="new expected end, minutes from now")

    p_release = sub.add_parser("release", help="release the occupancy")
    p_release.add_argument("--run-id",
                           help="must match the occupancy's run when "
                                "given")
    p_release.add_argument("--note",
                           help="remark recorded with the release, "
                                "e.g. a confirmed takeover")

    args = parser.parse_args(argv)
    try:
        if args.operation == "acquire":
            started = now_iso()
            end = _resolve_expected_end(args, started)
            document = acquire(args.file, args.holder, args.scenario,
                               args.run_id, end, started_at=started)
            _print_record(document)
            return 0
        if args.operation == "status":
            _print_record(load_record(args.file))
            return 0
        if args.operation == "update":
            end = _resolve_expected_end(args, now_iso())
            _print_record(update_expected_end(args.file, end))
            return 0
        if args.operation == "release":
            _print_record(release(args.file, note=args.note,
                                  run_id=args.run_id))
            return 0
    except OccupiedError as e:
        print("sim_occupancy: container already occupied; "
              "not starting a new session", file=sys.stderr)
        _print_record(e.document)
        return 1
    except RefusedError as e:
        print(f"sim_occupancy: {e}", file=sys.stderr)
        return 1
    except (OSError, ValueError) as e:
        print(f"sim_occupancy: {e}", file=sys.stderr)
        return 2
    return 2


if __name__ == "__main__":
    sys.exit(main())
