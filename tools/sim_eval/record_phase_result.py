"""Record per-phase exit codes for a verification run (Issue #249).

The run scripts (run_mapping.sh / run_arrival.sh) call this module
after each foreground phase tool finishes, appending one record to
phase_results.json in the run directory:

    {"phase": "drive", "tool": "tools.sim_eval.drive_mapping",
     "command": "python3 -m tools.sim_eval.drive_mapping ...",
     "exit_code": 0, "result_file": "phases.json"}

Exit codes are auxiliary information only: the authoritative state
of a phase is its result JSON, and an exit code never overrides it
(the 1-P1a alignment decision, item 3 -- e.g. verify_arrival's exit
code 2 means both a usage/environment error and an invalid
measurement). Nothing here interprets the code. The record shape
matches the phase_results entries planned for the run manifest
(Issue #250), so the manifest can adopt these records unchanged;
the phase state is deliberately not recorded here, because the
converter derives it from the result JSON.

Runs of the past have no phase_results.json; nothing reads the
file back in this package, so their handling is unchanged.
"""

import argparse
import json
import sys
from pathlib import Path


def build_record(phase, tool, command, exit_code, result_file=None):
    """One phase record, in the phase_results shape."""
    return {
        "phase": phase,
        "tool": tool,
        "command": command,
        "exit_code": int(exit_code),
        "result_file": result_file,
    }


def load_records(path):
    """Existing records in the file at path ([] when absent)."""
    path = Path(path)
    if not path.exists():
        return []
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, list):
        raise ValueError(f"{path}: expected a JSON list of phase records")
    return data


def append_record(path, record):
    """Append record to the JSON list in path; return all records."""
    records = load_records(path)
    records.append(record)
    Path(path).write_text(
        json.dumps(records, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8")
    return records


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Append one phase exit-code record to a "
                    "phase_results.json file.")
    parser.add_argument("path", help="phase_results.json to append to")
    parser.add_argument("--phase", required=True,
                        help="phase name, e.g. drive or arrival")
    parser.add_argument("--tool", required=True,
                        help="tool that ran, e.g. tools.sim_eval.drive_mapping")
    parser.add_argument("--command", required=True,
                        help="command line as executed")
    parser.add_argument("--exit-code", type=int, required=True,
                        help="the tool's exit code, recorded verbatim")
    parser.add_argument("--result-file",
                        help="result file the tool produced, if any "
                             "(name relative to the run directory)")
    args = parser.parse_args(argv)
    record = build_record(args.phase, args.tool, args.command,
                          args.exit_code, args.result_file)
    try:
        append_record(args.path, record)
    except (OSError, ValueError) as e:
        print(f"record_phase_result: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
