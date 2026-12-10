"""Archive a run's records and generate its result summary (Issue #267).

Split item I of the stage-2 design (docs/psim-lsim-stage2-design.md,
design 1, step (f)): after a session, the run's records are copied
from the container's /tmp/<run_id> to the archive on the Mac host
(~/workspace/ddr-wt/<run_id>) and the result converter
(convert_result_summary.py, Issue #251) is run over the archived
copy, so the archive holds the records and their result summary
(result_summary.json, format version 1) side by side. Recording the
run in an Issue and writing the result document stay manual: they
are the steps where a person reads and judges.

This module is the runner's archive phase (run_session.py calls it
through its archive hook) and a standalone tool, for archiving a run
the runner did not produce (e.g. a manual run) the same way.

The archive is all-or-nothing and never overwrites:

- When the destination ~/workspace/ddr-wt/<run_id> already exists,
  the run is already archived and the call fails; nothing is
  touched. (run_id uniqueness is the session's contract; the runner
  checks the same root when it assigns a run_id.)
- The copy and the summary generation happen in a staging
  directory next to the destination, which is renamed into place
  only when both have succeeded. A failure removes the staging
  directory, so a failed archive leaves no partial archive behind
  and can simply be retried once the cause is fixed.

An archive failure is not a run failure: the runner records it as
the archive phase's own outcome, separate from the session's
verdict (design 6). The container is only read (docker cp out of
it); it is never created, restarted or stopped here, and nothing
in it is modified.
"""

import argparse
import json
import shutil
import subprocess
import sys
from datetime import datetime
from pathlib import Path

from tools.sim_eval import convert_result_summary
from tools.sim_eval.run_id import validate_run_id

DEFAULT_CONTAINER = "rus-ros-jazzy"
DEFAULT_ARCHIVE_ROOT = Path.home() / "workspace" / "ddr-wt"
CONTAINER_RUN_ROOT = "/tmp"
STAGING_SUFFIX = ".archive-partial"


class ArchiveError(Exception):
    """The run could not be archived; nothing was archived."""


class SubprocessRunner:
    """Runs commands on the host; tests substitute a fake."""

    def run(self, argv):
        return subprocess.run(argv, capture_output=True, text=True)


def now_iso():
    """Current wall-clock time, ISO 8601 with timezone."""
    return datetime.now().astimezone().isoformat(timespec="seconds")


def _tail(text, lines=20):
    if not text:
        return ""
    return "\n".join(text.strip().splitlines()[-lines:])


def _remove(path):
    """Remove a staging directory tree, best effort."""
    shutil.rmtree(path, ignore_errors=True)


def generate_summary(run_dir, recorded_path=None):
    """Write result_summary.json into run_dir; return the entry count.

    Uses the converter's builder in process (the converter itself is
    unchanged). The summary is generated on the staging copy before
    the rename, so the entries' run blocks would record the staging
    path, which no longer exists once the archive is in place (and,
    for a run without a manifest, a staging-derived run_id).
    `recorded_path` names the final archive destination the summary
    belongs to: the run blocks record its path, and their run_id is
    its name.
    """
    summary = convert_result_summary.build_summary([str(run_dir)])
    if recorded_path is not None:
        recorded_path = Path(recorded_path)
        for entry in summary["entries"]:
            run_block = entry.get("run")
            if isinstance(run_block, dict):
                run_block["path"] = str(recorded_path)
                run_block["run_id"] = recorded_path.name
    out = Path(run_dir) / convert_result_summary.SUMMARY_NAME
    out.write_text(json.dumps(summary, indent=2, ensure_ascii=False)
                   + "\n", encoding="utf-8")
    return len(summary["entries"])


def archive_run(run_id, container=DEFAULT_CONTAINER,
                archive_root=DEFAULT_ARCHIVE_ROOT, docker_bin="docker",
                runner=None, container_run_dir=None):
    """Archive one run; return the archive record.

    Copies the container's run directory (default /tmp/<run_id>)
    into archive_root/<run_id> and generates the result summary in
    the archived copy. Raises ArchiveError for an invalid run ID,
    an existing destination, a failed copy, or a failed summary.
    A failed archive leaves no new files at the destination.
    """
    validate_run_id(run_id, ArchiveError)
    runner = runner or SubprocessRunner()
    archive_root = Path(archive_root).expanduser()
    dest = archive_root / run_id
    if dest.exists():
        raise ArchiveError(
            f"already archived: {dest} exists; not overwriting")
    source = container_run_dir or f"{CONTAINER_RUN_ROOT}/{run_id}"
    staging = archive_root / f".{run_id}{STAGING_SUFFIX}"
    _remove(staging)
    staging.mkdir(parents=True)
    try:
        result = runner.run([docker_bin, "cp",
                             f"{container}:{source}/.", str(staging)])
        if result.returncode != 0:
            detail = _tail(result.stderr) or _tail(result.stdout)
            raise ArchiveError(
                f"docker cp from {container}:{source} failed "
                f"(exit {result.returncode})"
                + (f": {detail}" if detail else ""))
        if not any(staging.iterdir()):
            raise ArchiveError(
                f"nothing copied from {container}:{source}; "
                "the run directory is missing or empty")
        entries = generate_summary(staging, recorded_path=dest)
        files = sum(1 for path in staging.rglob("*") if path.is_file())
        staging.rename(dest)
    except ArchiveError:
        _remove(staging)
        raise
    except Exception as e:
        _remove(staging)
        raise ArchiveError(f"archiving {run_id} failed: {e}") from e
    return {"run_id": run_id, "container": container, "source": source,
            "destination": str(dest), "files": files,
            "summary": convert_result_summary.SUMMARY_NAME,
            "summary_entries": entries, "archived_at": now_iso()}


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Archive a run's records from the container "
                    "and generate its result summary (stage-2 "
                    "design 1, step (f)).")
    parser.add_argument("run_id", help="run to archive (its records "
                                       "are the container's "
                                       "/tmp/<run_id>)")
    parser.add_argument("--container", default=DEFAULT_CONTAINER,
                        help=f"container name (default "
                             f"{DEFAULT_CONTAINER})")
    parser.add_argument("--archive-root", default=str(
                            DEFAULT_ARCHIVE_ROOT),
                        help="archive root on the host (default "
                             f"{DEFAULT_ARCHIVE_ROOT})")
    parser.add_argument("--docker-bin", default="docker",
                        help="docker command (default docker)")
    parser.add_argument("--container-run-dir", default=None,
                        help="run directory inside the container "
                             "(default /tmp/<run_id>)")
    args = parser.parse_args(argv)
    try:
        record = archive_run(
            args.run_id, container=args.container,
            archive_root=Path(args.archive_root),
            docker_bin=args.docker_bin,
            container_run_dir=args.container_run_dir)
    except ArchiveError as e:
        print(f"archive_run: {e}", file=sys.stderr)
        return 2
    print(json.dumps(record, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
